/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : 轮腿机器人 FreeRTOS 任务与核心控制实现
  *
  * 核心架构（单任务 500 Hz 确定性闭环，零跨任务相位延迟）：
  *   - StartMotorTask (500 Hz, 2 ms)：主控闭环任务
  *       1. StepIMU500()           : 读取 BMI088 陀螺仪/加速度计并更新姿态
  *       2. StepPolicy100Inline()  : 每 5 拍 (100 Hz) 执行一次四模式神经网络推理
  *                                   (NORMAL 平地平衡 / RECOVER 跌倒自恢复) + 外环定点/航向保持
  *       3. ReadPolicyTargetLatch(): 读取最新推理目标并检查时效性
  *       4. StepPowerOnAutoStart() : 上电自动归零 -> 自动起立/恢复状态机
  *       5. StepPolicySix500()     : 6 电机联合执行（双轮 MIT 速度控制 + 跌倒/离地保护）
  *       6. StepPolicyZero500()    : 4 髋关节归零、渐变插值、力矩/跟踪保护与 MIT 下发
  *       7. CaptureFallTrace()     : 1024 帧黑匣子循环录波（异常时自动冻结并刷 D-Cache）
  *       8. CapturePolicyShadow()  : 按需通过 SWD 抓取完整观测/动作快照
  *   - StartCommTask (10 Hz)       : 串口输出 IMU 姿态 CSV 遥测
  *   - StartDefaultTask / StartMotorStateTask / StartSafetyTask / Policy_Task:
  *       保留 CubeMX 线程入口（核心高频逻辑已内联至 StartMotorTask 以消除相位滞后）
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "dm_motor.h"
#include "fdcan.h"
#include "usart.h"
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "fourmoder.h"
#include "fourmoder_data.h"
#include "bmi088_gyro.h"
#include "imu_frame.h"
#include "imu_attitude.h"
#include "policy_observation.h"
#include "policy_execution.h"
#include "stair_launch.h"
#include "crsf.h"
#include "wlr_jump_head.h"
#include "wlr_stairs_tall_head.h"
#include "wlr_stair_up_head.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/** 100 Hz 策略推理向 500 Hz 电机控制传递目标的原子锁存结构 */
typedef struct {
  PolicyMotorTarget target;
  uint32_t publish_ms;
  uint32_t generation;
  uint32_t valid;
} PolicyTargetLatch;

/** 4 髋关节 500 Hz 归零与保持状态机内部上下文 */
typedef struct {
  uint32_t phase;        /* 0=空闲, 1=FK路径校验, 2=使能确认, 3=归零/保持/策略执行, 4=失能清理 */
  uint32_t since_ms;
  uint32_t run_ms;
  uint32_t hold_ms;
  uint32_t cleanup_ms;
  uint32_t path_n;
  uint32_t enable_rx[4];
  float start[4];        /* 归零起始原始电机角 [rad] */
  float target[4];       /* 策略零位对应原始电机角 [rad] */
  float kp;
  float kd;
  float offset[4];       /* 当前实际下发的策略坐标系髋角偏移 [rad] */
  PolicyHipFeedback initial;
} Zero500Context;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define POLICY_TASK_FREQ_HZ 100U

/* 编译期维度与节拍静态断言 */
typedef char PolicyTaskTickFrequencyCheck[
  (configTICK_RATE_HZ >= POLICY_TASK_FREQ_HZ &&
   configTICK_RATE_HZ % POLICY_TASK_FREQ_HZ == 0U) ? 1 : -1];
typedef char PolicyObsSizeCheck[(AI_FOURMODER_IN_1_SIZE == POLICY_OBS_DIM) ? 1 : -1];
typedef char PolicyShadowInputSizeCheck[(sizeof(PolicyFrameInput) == 124U) ? 1 : -1];
typedef char PolicyShadowTargetSizeCheck[(sizeof(PolicyMotorTarget) == 48U) ? 1 : -1];
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* ======================== 1. 神经网络与观测流状态 ======================== */
float obs[AI_FOURMODER_IN_1_SIZE] = {0};      /* 186 维网络输入（5 帧历史×35 + 11 维模式条件） */
float action[AI_FOURMODER_OUT_1_SIZE] = {0};  /* 6 维网络输出（L1,L2,LW,R1,R2,RW） */
PolicyFrameInput policy_frame_input;
float policy_frame35[POLICY_FRAME_DIM];
PolicyMotorTarget policy_motor_target;

static PolicyFrameState policy_frame_state;
static float policy_previous_action[POLICY_ACTION_COUNT];
static uint8_t policy_history_initialized;

static ai_handle policy_network = AI_HANDLE_NULL;
static ai_buffer *policy_ai_input = NULL;
static ai_buffer *policy_ai_output = NULL;
static uint32_t policy_inline_subcycle = 0U;
static uint8_t policy_inline_ran_this_cycle = 0U;
AI_ALIGNED(4)
static ai_u8 policy_activations[AI_FOURMODER_DATA_ACTIVATIONS_SIZE];

volatile uint32_t policy_ready = 0U;
volatile uint32_t policy_inference_enabled = 0U;
volatile uint32_t policy_observation_valid;
volatile uint32_t policy_action_valid = 0U;
volatile uint32_t policy_target_valid;
volatile uint32_t policy_imu_valid;
volatile uint32_t policy_motors_valid;
volatile uint32_t policy_hips_valid;
volatile uint32_t policy_wheels_valid;
volatile uint32_t policy_fk_valid;
volatile uint32_t policy_command_valid;

volatile uint32_t policy_run_count = 0U;
volatile uint32_t policy_error_count = 0U;
volatile uint32_t policy_overrun_count = 0U;
volatile uint32_t policy_imu_update_count;
volatile uint32_t policy_imu_error_count;
volatile uint32_t policy_motor_update_count;
volatile uint32_t policy_motor_error_count;
volatile uint32_t policy_fk_error_count;
volatile uint32_t policy_frame_update_count;
volatile uint32_t policy_frame_error_count;
volatile uint32_t policy_observation_pending_count;
volatile ai_error policy_error = {0};

/* ======================== 2. 500 Hz 目标锁存与环路统计 ======================== */
static volatile PolicyTargetLatch policy_target_latch;
volatile uint32_t control500_cycles, control500_overruns;
volatile uint32_t control500_valid_cycles, control500_invalid_cycles;
volatile uint32_t control500_new_targets, control500_reused_targets;
volatile uint32_t control500_last_generation, control500_latched_valid, control500_target_age_ms;
volatile uint32_t motor_state_cycles;
volatile uint32_t motor_feedback_request_count, motor_feedback_request_error_count;
volatile float control500_shadow_target[12];
volatile uint32_t imu_uart_tx_count, imu_uart_error_count;

/* ======================== 3. 运动指令、ELRS 遥控与平地定点外环 (SWD 可调) ======================== */
volatile float policy_cmd_vx_m_s = 0.0f;
volatile float policy_cmd_wz_rad_s = 0.0f;
volatile float policy_cmd_height_m = POLICY_DEFAULT_HEIGHT_M;

/* ELRS CRSF 遥控接管配置（1=开启遥控接管与 CH6 急停联锁，0=仅监听通道） */
volatile uint32_t crsf_control_enable = 1U;
volatile float crsf_max_vx_m_s = 0.75f;           /* 策略 +vx（遥控前进）标称高度上限（MuJoCo 实测 0.75->0.71 m/s 满速急刹稳停） */
volatile float crsf_max_vx_back_m_s = 0.70f;      /* 策略 -vx（遥控后退）标称高度上限（原生 +28mm 高速零抖动，高腿自动平滑限速） */
volatile float crsf_max_wz_rad_s = 2.40f;         /* CH3 满油门最大原地转向角速度 [rad/s]（约 137 deg/s，MuJoCo 2.5 rad/s 稳） */
volatile uint32_t crsf_height_mode_active = 0U;   /* CH10 点按翻转腿长调节模式标志（不改油门/速度档位） */
volatile float crsf_height_min_m = 0.110f;        /* CH10+CH3 最低腿高 [m] */
volatile float crsf_height_max_m = 0.245f;        /* CH10+CH3 最高腿高 [m] (已放开至 0.245 m，>0.195 m 自动无缝切全行程双教师网络) */
volatile float crsf_height_slew_m_s = 0.05f;      /* 腿高平滑斜坡速率 [m/s] */
volatile float policy_vx_accel_m_s2 = 1.30f;      /* 加速斜坡上限 [m/s^2] */
volatile float policy_vx_brake_m_s2 = 1.50f;      /* 急停减速斜坡上限 [m/s^2]（柔和防后仰） */
volatile float policy_wz_slew_rad_s2 = 6.50f;     /* 转向角加速度斜坡上限 [rad/s^2] */
static float policy_vx_cmd_slewed = 0.0f;
static float policy_wz_cmd_slewed = 0.0f;
volatile float crsf_deadzone = 0.06f;
volatile float crsf_speed_scale = 0.20f;          /* 由 CH3 油门实时调节的速度比例 [0.20 ~ 1.00] */
volatile uint32_t rc_mode_select = 0U;            /* CH7 三档选择: 0=NORMAL(下), 1=JUMP预备(中), 2=STAIRS(上) */
volatile uint32_t rc_arm_latched = 0U;            /* 1=已通过遥控器 CH6 非上档->上档 安全解锁允许启动 */
volatile uint32_t policy_jump_request = 0U;       /* CH7=JUMP档 + CH8按下 上升沿触发标志 */
volatile uint32_t policy_jump_trigger_count = 0U; /* CH7+CH8 触发 JUMP 累计次数 */
volatile uint32_t policy_jump_phase = 0U;         /* JUMP 阶段: 1=蹬伸, 2=腾空收腿, 3=预着陆 */
volatile uint32_t policy_jump_crouch_ticks = 0U;  /* 跳跃前 0.45 s 预蹲计数 (100 Hz) */
volatile uint32_t policy_jump_land_ticks = 0U;    /* 落地后 0.35 s 缓冲/轮力矩窗口 (100 Hz) */
volatile float    imu_accel_norm_m_s2 = 9.81f;    /* 1000 Hz 机体合加速度模长 [m/s^2]（站立~9.81，自由落体<4.5，触地>15） */
volatile float    imu_accel_norm_lpf = 9.81f;     /* ~10 ms 一阶低通合加速度模长 [m/s^2]，滤除高频电机抖动毛刺 */
volatile float    imu_lin_ax_m_s2 = 0.0f;         /* 500 Hz 去重力机体 X 轴前向线加速度 [m/s^2] */
volatile float    imu_lin_ax_lpf = 0.0f;          /* ~5 ms 低通去重力 X 轴线加速度 [m/s^2] */
volatile float    imu_lin_ax_win_peak = 0.0f;     /* 10 ms 窗口内 |imu_lin_ax_lpf| 峰值 [m/s^2] */
volatile uint32_t policy_stairs_phase = 0U;       /* STAIRS 子状态: 0=自动升腿高姿推进, 1=纯IMU自由落体空中稳姿 */
volatile uint32_t policy_stairs_done = 0U;        /* 本次 CH7 上拨已完成下台阶交接，需回拨再复位 */
volatile uint32_t policy_stairs_ff_ticks = 0U;    /* 连续失重帧计数 (100 Hz) */
volatile uint32_t policy_stairs_air_ticks = 0U;   /* 空中帧计数 (100 Hz) */
volatile uint32_t policy_stairs_land_ticks = 0U;  /* STAIRS 落地软收腿缓冲窗口 (100 Hz, 45 ticks = 0.45 s) */
volatile float    policy_stairs_air_wheel_rad_s = 14.0f; /* 离台瞬间锁存轮速 [rad/s]（限幅 8..16） */
volatile float    policy_stairs_trim_int_deg = 2.0f; /* STAIRS 自适应四髋零漂移积分配平角 [deg] */
volatile float    policy_stairs_trim_deg = 2.0f;     /* STAIRS 当前下发四髋对称配平角 [deg] */
volatile float    policy_stairs_com_trim_deg = 0.0f; /* 高腿髋角零点微调 [deg]（保持 0.0° 对称，避免撞 -38° 限位） */
volatile float    policy_stairs_hover_vx = 0.0f;      /* 高腿悬停零点微调 [m/s]（先归零，防止正负号反向偏置导致原地漂移） */
volatile uint32_t policy_climb_phase = 0U;           /* CLIMB_UP (mode=4) 阶段: 1=纯前馈后摆FF=2.2Nm+轮16(0.28s), 2=后提-110°+轮18(0.16+0.18s), 3=零轮速收腿(-19/+20, 0.14s) */
volatile uint32_t policy_climb_ticks = 0U;           /* CLIMB_UP 当前阶段 100 Hz 计数 */
volatile uint32_t policy_climb_stand_ticks = 0U;     /* CLIMB_UP Phase 3 结束后 1.5 s 起立窗口: 强制走 StairsTallHead + 0.35 s 高度斜坡(0.130->0.1613 m) */
volatile uint8_t  policy_climb_auto_approach = 0U;   /* CH9+CH5 一键升腿至 24.2 cm 标志（不抢占油门，由用户手动推杆冲台） */
volatile uint8_t  policy_climb_manual_armed = 0U;    /* CH9=2000 站立态撞台自动翻腿武装标志 */
volatile uint32_t policy_climb_auto_ticks = 0U;      /* 一键自动冲台阶段 100 Hz 计数 */
volatile float    policy_climb_cruise_vx = 0.55f;    /* 一键自动冲台闭环指令速度 [m/s] (实机 24.2 cm 高腿木地板稳健不倒上限) */
volatile float    policy_climb_contact_tau_nm = 11.5f;/* 碰墙兜底四髋力矩和阈值 [Nm] (24.2 cm 静态已达 7.5~8.4 Nm，11.5 Nm 杜绝起步误触发) */
volatile float    policy_climb_limp_s = 0.25f;       /* CLIMB_UP Phase 1 零刚度轻前馈自由滑上时长 [s] */
volatile float    policy_climb_ff_nm = 0.35f;        /* CLIMB_UP Phase 1 四髋轻前馈后摆力矩 [Nm] (仅抵消摩擦，不产生抬头力矩，保留前倾扑上台面) */
volatile float    policy_climb_wheel_limp = 0.0f;    /* CLIMB_UP Phase 1 轮速设为 0（防止轮子在地面正转把机身往前踢仰翻，让机身顺势前倾趴实台面） */
volatile float    policy_climb_fold_deg = -110.0f;   /* CLIMB_UP Phase 2 后提目标角 [deg] (确保轮子彻底越过 14~15 cm 台面棱角) */
volatile float    policy_climb_fold_s = 0.16f;       /* CLIMB_UP Phase 2 后提插值时长 [s] */
volatile float    policy_climb_hold_s = 0.18f;       /* CLIMB_UP Phase 2 保持滚轮拉上台面时长 [s] */
volatile float    policy_climb_tuck_s = 0.14f;       /* CLIMB_UP Phase 3 零轮速轻放回 (-19°/+20°) 时长 [s] */
volatile float    policy_climb_wheel_entry = 18.0f;  /* CLIMB_UP Phase 2 后提滚轮速 [rad/s] */
volatile float    policy_climb_wheel_tuck = 0.0f;    /* CLIMB_UP Phase 3 收腿轮速 [rad/s] (必须为 0 防前栽!) */
volatile uint32_t policy_climb_trigger_count = 0U;   /* CH9+CH5 触发上台阶累计次数 */
volatile uint8_t  policy_climb_stop_at_limp = 0U;    /* 1=排查模式：碰台阶后直接硬件失能6电机停止；0=完整 Phase 1~4 上台阶 */
volatile uint8_t  policy_belly_push_active = 0U;     /* CH9=2000 + CH6上档: 趴台推车进台第一步激活标志 */
volatile uint8_t  policy_belly_push_phase = 0U;      /* 0=空闲, 1=使能锁当前髋角, 2=双轮正转推车进台, 3=停轮失能, 4=完成待机 */
volatile uint32_t policy_belly_push_ms_len = 450U;   /* 第 1 步推车进台时长 [ms] (0.45 s @ 10 rad/s ≈ 推进 12 cm) */
volatile float    policy_belly_push_wheel = 10.0f;   /* 第 1 步双轮正转推车速度 [rad/s] */
static uint32_t   belly_push_t0_ms = 0U;
static float      belly_push_hip_hold[4] = {0.0f};
volatile float    policy_climb_dbg_w_now = 0.0f;     /* 调试：冲台实时轮速幅值 [rad/s] */
volatile float    policy_climb_dbg_w_peak = 0.0f;    /* 调试：冲台峰值轮速幅值 [rad/s] */
volatile float    policy_climb_dbg_htau = 0.0f;      /* 调试：冲台实时四髋力矩和 [Nm] */
volatile float    policy_climb_dbg_ax_peak = 0.0f;   /* 调试：冲台期间 IMU 去重力 X 轴冲击峰值 [m/s^2] */
volatile float    policy_climb_ax_thresh = 5.0f;     /* IMU 去重力前向冲击 lin_ax_lpf 触发阈值 [m/s^2]（3分钟 CSV 实测 15/15 前撞 +6~+26，平地 <3，倒车为负） */
volatile uint32_t policy_calib_cmd = 0U;             /* SWD 标定邮箱命令: 0=空闲, 1=一键失能6电机, 2=标定零点并保存(0xFE), 3=恢复待机 */
volatile uint32_t policy_calib_status = 0U;          /* SWD 标定邮箱状态: 0=空闲, 1=执行中, 2=成功, 3=部分或全部失败 */
volatile uint32_t policy_calib_mask = 0x6CU;         /* 标定电机位掩码: bit2,3,5,6 -> 四髋(ID 2,3,5,6) */
volatile uint32_t policy_calib_ok_mask = 0U;         /* 本次标定成功位掩码 */
volatile float    policy_cmd_roll_rad = 0.0f;        /* CH7 上档交叉侧身模式：CH4 控侧身目标角 [rad] (加宽至 ±14° = ±0.244 rad) */
volatile float    policy_cmd_stagger_rad = 0.0f;     /* CH7 上档交叉侧身模式：CH3 控交叉步目标角 [rad] (加宽至 ±22° = ±0.384 rad) */
static float      policy_roll_slewed = 0.0f;         /* 100 Hz 侧身斜坡滤波值 [rad] */
static float      policy_stagger_slewed = 0.0f;      /* 100 Hz 交叉步斜坡滤波值 [rad] */
static float      policy_climb_h_start[4] = {0.0f};  /* CLIMB_UP 各阶段起始四髋策略角 [rad] */
volatile uint8_t  policy_jump_air_seen = 0U;      /* 是否已检测到离地 */
volatile float    policy_jump_elapsed_s = 0.0f;   /* 本次 JUMP 持续时间 [s] */
volatile float    policy_jump_crouch_h_m = 0.1613f; /* 预蹲斜坡腿高 */
volatile float    policy_jump_burst_nm = 6.8f;    /* 蹬伸/收腿/落地 DM-J4310 峰值爆发力矩软限幅 [Nm]（兼顾最大跳高与 7 Nm 峰值安全） */
volatile float    policy_jump_pitch_trim_deg = -1.0f; /* 原地跳 Phase 1 蹬伸俯仰配平 [deg]（对齐 4.20kg +18..+26mm MuJoCo 5/5 稳站，SWD 可调） */
volatile uint8_t  policy_stair_jump_stage = 0U;      /* CH9=2000+CH7中+CH8 自动定距跳台: 0=空闲, 1=轻触寻边, 2=退距55cm, 3=刹稳, 4=助跑预蹲, 5=腾空上台 */
volatile uint8_t  policy_jump_stair_active = 0U;     /* 1=本次 JUMP 为行进间满收腿跳台阶模式（CH9=1000 原地跳时为 0） */
volatile uint32_t policy_stair_jump_ticks = 0U;      /* 自动跳台当前子阶段 100 Hz 计数 */
volatile float    policy_stair_jump_odom_m = 0.0f;   /* 相对台阶前壁的实时轮式里程计 [m]（碰台瞬间归零 0.00，退后为负） */
volatile float    policy_stair_jump_backup_m = -0.58f;  /* 退后助跑起点距离 [m]（-58 cm 触发刹停，滑行后稳在约 -66 cm） */
volatile float    policy_stair_jump_takeoff_m = -0.10f; /* 鼻轮距台前壁 10 cm（轮心距台约 18 cm）起跳 */
volatile float    policy_stair_launch_w = 0.0f;
/* Peak measured left/right mismatch by hip, thrust and entire jump, in degrees. */
__align(32) volatile float flat_hip_gap_deg[4];
volatile uint32_t policy_stair_abort = 0U; /* 1=sensor, 2=backup, 3=settle, 4=launch window */
volatile float    policy_stair_jump_run_vx = -0.80f;    /* 助跑前进策略速度指令 [m/s]（实测负 vx 为朝前鼻轮前进） */

/* 外环定点 PID + 8.8 Hz 陷波（抑制 8~9 Hz 推后共振，实测 60 s 脱手静止 ±1 cm） */
volatile uint32_t policy_pos_hold_enable = 1U;
volatile float policy_pos_hold_kp = 0.50f;
volatile float policy_pos_hold_ki = 0.22f;
volatile float policy_pos_hold_kd = 0.30f;
volatile float policy_pos_hold_max_vx = 0.25f;
volatile float policy_pos_hold_x_m = 0.0f;
volatile float policy_pos_hold_int_ms = 0.0f;
volatile float policy_pos_hold_v_lpf = 0.0f;
volatile float policy_pos_hold_vx_out = 0.0f;
static float policy_pos_hold_nx1 = 0.0f, policy_pos_hold_nx2 = 0.0f;
static float policy_pos_hold_ny1 = 0.0f, policy_pos_hold_ny2 = 0.0f;

/* 航向保持外环（零转向指令时积分 IMU wz 消除左右轮慢漂） */
volatile float policy_pos_hold_yaw_kp = 1.80f;
volatile float policy_pos_hold_yaw_rad = 0.0f;
volatile float policy_pos_hold_wz_out = 0.0f;

/* 内环轮子与质心微调参数 (SWD 可调) */
volatile float policy_normal_wheel_kd = 0.24f;        /* NORMAL 轮子 MIT Kd */
volatile float policy_wheel_cmd_smooth_alpha = 0.35f; /* 500 Hz 轮速一阶平滑系数 (~4.6 ms) */
volatile float policy_wheel_wy_damp_gain = 3.00f;     /* 500 Hz 零滞后俯仰角速度阻尼增益（压平 8.33 Hz 振铃） */
volatile float policy_wheel_coulomb_ff_nm = 0.0f;     /* 库仑摩擦前馈 (默认关闭) */
volatile float policy_hip_com_trim_deg = 0.00f;       /* 四髋对称质心配平偏置 [deg]（v4_com28 已原生对齐 6S 锂电 +28mm 重心，归零不打架） */
volatile float policy_wheel_bias_rad_s = 0.0f;        /* 轮速静态偏置微调 [rad/s] */

/* ======================== 4. 跌倒自恢复 (RECOVER) 与离地保护 ======================== */
volatile uint32_t policy_active_mode = 0U;            /* 0=NORMAL 平地平衡, 1=RECOVER 跌倒恢复 */
volatile uint32_t policy_recover_enable = 1U;         /* 1=跌倒 (>=25 deg) 自动切入 RECOVER */
volatile uint32_t policy_recover_autostart_fallen = 1U;/* 1=允许倒地姿态上电直接自起立 */
volatile uint32_t policy_recover_request = 0U;        /* SWD 写 1 手动触发 RECOVER */
volatile uint32_t policy_recover_phase = 0U;          /* 恢复阶段: 2=摆起, 3=接近直立 */
volatile uint32_t policy_recover_count = 0U;          /* 累计触发恢复次数 */
volatile uint32_t policy_recover_success_count = 0U;  /* 成功起身交接 NORMAL 次数 */
volatile uint32_t policy_recover_stable_ticks = 0U;   /* 起身直立稳定计数 (100 Hz) */
volatile float policy_recover_elapsed_s = 0.0f;
volatile float policy_recover_tilt_deg = 0.0f;
volatile float policy_recover_timeout_s = 6.0f;       /* 恢复超时保护 [s] */
volatile float policy_recover_wheel_effort_nm = 2.0f; /* RECOVER 轮子爆发力矩上限 [Nm]（DM-H6215 峰值，加快翻身起立） */
volatile float policy_recover_wheel_speed_limit = 18.5f; /* -X 后倒轮速包络 [rad/s]（放宽至 18.5 确保一次冲过 -22° 死点） */
volatile uint32_t policy_recover_brake_ticks = 0U;    /* 起身交接后 600 ms 主动仰刹增强窗口 */

/* 离地/拎起自动断电保护（站立 ~4.5-6.4 Nm，真正离地骤降至 ~1.0-1.15 Nm，阈值 1.45 Nm 兼顾灵敏与不误触） */
volatile uint32_t policy_air_detect_enable = 1U;
volatile float policy_air_htau_thresh_nm = 1.45f;
volatile float policy_air_htau_sum_nm = 0.0f;
volatile uint32_t policy_air_detect_ticks = 0U;

/* ======================== 5. 上电自启 / 归零 / 交接 / 六电机执行状态机 ======================== */
volatile uint32_t policy_autostart_enable = 1U;
volatile uint32_t policy_autostart_state = 0U; /* 0=等待就绪, 1=归零中, 2=等直立/倒地确认, 3=已启动, 99=失败 */

static Zero500Context zero500;
volatile uint32_t zero500_cycles, zero500_commands, zero500_errors;

volatile uint32_t policy_zero_pose_request, policy_zero_pose_state, policy_zero_pose_error;
volatile uint32_t policy_zero_pose_disabled_mask, policy_zero_pose_sent_count, policy_zero_pose_abort;
volatile float policy_zero_pose_before[4], policy_zero_pose_target[4], policy_zero_pose_held[4], policy_zero_pose_peak_torque[4];

volatile uint32_t policy_zero_guard_joint, policy_zero_guard_bits, policy_zero_guard_tick;
volatile float policy_zero_guard_values[5];
volatile float policy_zero_guard_tracking_limit;

volatile uint32_t policy_zero_hold_enable, policy_zero_hold_seq, policy_zero_hold_elapsed_ms;
volatile float policy_zero_hold_snapshot[28];
volatile float policy_zero_hold_gains_request[2] = {30.0f, 1.5f};
volatile float policy_zero_hold_offset_request[4];
volatile uint32_t policy_zero_torque_limit_count;
volatile float policy_zero_peak_estimate[4];

volatile uint32_t policy_trial_ground;
volatile uint32_t policy_execution_normal;
volatile uint32_t policy_normal_reset_request, policy_normal_ready_generation, policy_normal_reset_count;
static uint32_t policy_normal_reset_pending;
volatile float policy_normal_applied_hip[4];

volatile const uint32_t policy_normal_trial_duration_ms = 0U; /* 0 = 取消 60s 限时，持续运行直至 CH6 急停或安全保护 */
volatile const uint32_t policy_normal_trace_interval_ms = 10U;
volatile const float policy_normal_wheel_limit = POLICY_WHEEL_EXECUTION_SPEED_RAD_S;
volatile const float policy_ground_wheel_limit = 12.0f;
volatile const float policy_ground_pitch_rate_limit = 6.0f;
volatile const float policy_normal_hip_speed_limit = 20.94f;

volatile float policy_ground_guard[8]; /* [0..2]重力, [3..5]角速度, [6]耗时, [7]倾角余弦阈值 */

volatile uint32_t policy_handoff_request, policy_handoff_state, policy_handoff_error;
volatile uint32_t policy_handoff_since_ms, policy_handoff_elapsed_ms;
volatile uint32_t policy_handoff_dispatch_count, policy_handoff_limit_count, policy_handoff_return_reason;
volatile float policy_handoff_values[12]; /* [0..3]原始请求, [4..7]限幅请求, [8..11]实际参考 */

volatile uint32_t policy_six_request, policy_six_state, policy_six_error;
volatile uint32_t policy_six_since_ms, policy_six_elapsed_ms, policy_six_reason;
volatile uint32_t policy_six_wheel_frames, policy_six_disabled_mask;
volatile float policy_six_values[12]; /* [0..1]策略轮速, [2..3]原始目标, [4..5]实发轮速, [6..7]实测轮速, [8..9]力矩, [10..11]Kd */
static uint32_t six_enable_rx[2], six_phase_ms, six_disable_ms;
static float six_velocity[2];

/* ======================== 6. SWD 黑匣子录波与快照遥测 ======================== */
volatile uint32_t policy_fall_head, policy_fall_count, policy_fall_frozen;
volatile uint32_t policy_fall_since_ms, policy_fall_armed;
static uint32_t policy_fall_last_sample_ms;
__align(32) volatile float policy_fall_trace[1024][48]; /* 192 KB，NORMAL 模式下 100 Hz 记录 10.24 s */
__align(32) volatile float policy_accel_trace[1024][4];             /* 16 KB，同步 100 Hz 记录 [t_ms, lin_ax, lin_ax_lpf, ax_10ms_peak] */
volatile const uint32_t policy_fall_capacity = 1024U;

volatile uint32_t policy_shadow_request, policy_shadow_done;
volatile uint32_t policy_shadow_meta[32], policy_shadow_motor[6][4];
volatile float policy_shadow_obs[186], policy_shadow_action[6], policy_shadow_target[12];
volatile float policy_shadow_frame[35], policy_shadow_input[31];
volatile float policy_shadow_control_target[12], policy_shadow_hold[28];
volatile uint32_t policy_shadow_zero500[8];
volatile uint32_t policy_shadow_handoff_meta[8];
volatile float policy_shadow_handoff_values[12];
volatile uint32_t policy_shadow_six_meta[8];
volatile float policy_shadow_six_values[12];
volatile float policy_shadow_ground_guard[8];

/* Policy_Task 线程句柄（保留兼容） */
osThreadId_t Policy_TaskHandle;
static const osThreadAttr_t Policy_Task_attributes = {
  .name = "Policy_Task",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for MotorTask */
osThreadId_t MotorTaskHandle;
const osThreadAttr_t MotorTask_attributes = {
  .name = "MotorTask",
  .stack_size = 768 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* Definitions for MotorStateTask */
osThreadId_t MotorStateTaskHandle;
const osThreadAttr_t MotorStateTask_attributes = {
  .name = "MotorStateTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for SafetyTask */
osThreadId_t SafetyTaskHandle;
const osThreadAttr_t SafetyTask_attributes = {
  .name = "SafetyTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};
/* Definitions for CommTask */
osThreadId_t CommTaskHandle;
const osThreadAttr_t CommTask_attributes = {
  .name = "CommTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityBelowNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
void Policy_Task(void *argument);

/* 策略初始化与 100 Hz 推理 */
static void InitPolicyInline(void);
static void ResetPolicyObservationStream(void);
static void HandleNormalActivationReset(void);
static void AcknowledgeNormalFirstTarget(void);
static void StepPolicy100Inline(void);

/* 500 Hz 传感、遥控、状态机与电机控制 */
static void StepIMU500(void);
static void StepRC500(void);
static void StepPowerOnAutoStart(void);
static void StepCalibMailbox500(void);
static void StepBellyPush500(void);
static void StepPolicyHandoff(float requested[4], const float actual_offset[4]);
static void StepPolicySix500(void);
static void StepPolicyZero500(void);
static uint8_t PolicySixOwnsWheels(void);
static uint8_t Zero500OwnsHips(void);

/* 目标锁存与 SWD 遥测 */
static void PublishPolicyTargetLatch(void);
static void ReadPolicyTargetLatch(void);
static void ResetFallTrace(uint32_t now);
static void CaptureFallTrace(void);
static void CapturePolicyShadow(void);
/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);
void StartMotorTask(void *argument);
void StartMotorStateTask(void *argument);
void StartSafetyTask(void *argument);
void StartCommTask(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS 内核对象与线程初始化
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of MotorTask */
  MotorTaskHandle = osThreadNew(StartMotorTask, NULL, &MotorTask_attributes);

  /* creation of MotorStateTask */
  MotorStateTaskHandle = osThreadNew(StartMotorStateTask, NULL, &MotorStateTask_attributes);

  /* creation of SafetyTask */
  SafetyTaskHandle = osThreadNew(StartSafetyTask, NULL, &SafetyTask_attributes);

  /* creation of CommTask */
  CommTaskHandle = osThreadNew(StartCommTask, NULL, &CommTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  Policy_TaskHandle = osThreadNew(Policy_Task, NULL, &Policy_Task_attributes);
  if (Policy_TaskHandle == NULL) {
    Error_Handler();
  }
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */
}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  defaultTask 占位线程
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN StartDefaultTask */
  (void)argument;
  for (;;) {
    osDelay(1000U);
  }
  /* USER CODE END StartDefaultTask */
}

/* USER CODE BEGIN Header_StartMotorTask */
/**
  * @brief  主控 500 Hz 闭环任务：IMU 采样 -> 100 Hz 策略推理 -> 6 电机控制 -> 黑匣子录波
  */
/* USER CODE END Header_StartMotorTask */
void StartMotorTask(void *argument)
{
  /* USER CODE BEGIN StartMotorTask */
  const uint32_t period_ticks = osKernelGetTickFreq() / 500U;
  uint32_t next_wake;
  uint8_t i;
  (void)argument;

  /* 1. 初始化姿态解算器、X-CUBE-AI 神经网络实例及 USART1 ELRS CRSF DMA 接收 */
  IMUAttitude_Init();
  InitPolicyInline();
  (void)CRSF_Init(&huart1);

  /* 2. 调度器启动后统一失能 6 个电机，确保安全起始状态并刷新状态回执 */
  for (i = 1U; i <= DM_MOTOR_COUNT; i++) {
    (void)DM_MotorDisable(i);
  }

  next_wake = osKernelGetTickCount();
  for (;;) {
    /* (1) 500 Hz 读取 BMI088 更新机身姿态，并处理 ELRS 遥控指令 */
    StepIMU500();
    StepRC500();
    control500_cycles++;

    /* (2) 每 5 拍 (100 Hz) 在同一拍内执行一次策略推理，消除跨任务相位延迟 */
    if (policy_normal_reset_request) {
      policy_inline_subcycle = 0U;
    }
    policy_inline_ran_this_cycle = (policy_inline_subcycle == 0U) ? 1U : 0U;
    if (policy_inline_ran_this_cycle) {
      StepPolicy100Inline();
    }
    policy_inline_subcycle = (policy_inline_subcycle + 1U) % 5U;

    /* (3) 锁存最新目标并推进 SWD 标定邮箱 / 上电自启 / 双轮执行 / 四髋归零状态机 */
    StepCalibMailbox500();
    if (policy_belly_push_active) {
      StepBellyPush500();
    } else {
      ReadPolicyTargetLatch();
      StepPowerOnAutoStart();
      StepPolicySix500();
      StepPolicyZero500();
    }

    /* (4) 黑匣子录波与按需 SWD 快照 */
    CaptureFallTrace();
    CapturePolicyShadow();

    /* (5) 仅对当前未被控制循环占用的电机轮询状态反馈（避免对使能电机重复发帧） */
    for (i = 1U; i <= DM_MOTOR_COUNT; ++i) {
      if (Zero500OwnsHips() && i != MOTOR_LEFT_WHEEL && i != MOTOR_RIGHT_WHEEL) {
        continue;
      }
      if (PolicySixOwnsWheels() && (i == MOTOR_LEFT_WHEEL || i == MOTOR_RIGHT_WHEEL)) {
        continue;
      }
      if (DM_MotorRequestFeedback(i) == HAL_OK) {
        motor_feedback_request_count++;
      } else {
        motor_feedback_request_error_count++;
      }
    }

    /* (6) 固定 2 ms (500 Hz) 绝对节拍休眠 */
    next_wake += period_ticks;
    if ((int32_t)(next_wake - osKernelGetTickCount()) <= 0) {
      control500_overruns++;
      next_wake = osKernelGetTickCount() + period_ticks;
    }
    osDelayUntil(next_wake);
  }
  /* USER CODE END StartMotorTask */
}

/* USER CODE BEGIN Header_StartMotorStateTask */
/**
  * @brief  MotorStateTask 占位线程（IMU 读取已内联到 500 Hz StartMotorTask）
  */
/* USER CODE END Header_StartMotorStateTask */
void StartMotorStateTask(void *argument)
{
  /* USER CODE BEGIN StartMotorStateTask */
  (void)argument;
  for (;;) {
    osDelay(1000U);
  }
  /* USER CODE END StartMotorStateTask */
}

/* USER CODE BEGIN Header_StartSafetyTask */
/**
  * @brief  SafetyTask 占位线程（所有实时安全保护在 500 Hz 主控循环中同步执行）
  */
/* USER CODE END Header_StartSafetyTask */
void StartSafetyTask(void *argument)
{
  /* USER CODE BEGIN StartSafetyTask */
  (void)argument;
  for (;;) {
    osDelay(1000U);
  }
  /* USER CODE END StartSafetyTask */
}

/* USER CODE BEGIN Header_StartCommTask */
/**
  * @brief  串口遥测任务 (10 Hz)：通过 UART1 输出机身角速度、加速度、四元数与重力向量 CSV
  */
/* USER CODE END Header_StartCommTask */
void StartCommTask(void *argument)
{
  /* USER CODE BEGIN StartCommTask */
  /* USART1 已切换为 420000 波特率专供 ELRS CRSF DMA 接收，关闭原 115200 CSV 串口打印 */
  (void)argument;
  for (;;) {
    osDelay(1000U);
  }
  /* USER CODE END StartCommTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* ============================================================================
 * 模块 A：500 Hz IMU 采样与姿态更新
 * ============================================================================ */

/**
  * @brief  读取 BMI088 陀螺仪和加速度计原始值，转换至机体系并更新姿态解算器
  */
static void StepIMU500(void)
{
  static uint32_t previous_sample_ms = 0U;
  static uint8_t have_previous_sample = 0U;
  BMI088_GyroSample sample;
  BMI088_AccelSample accel_sample;
  HAL_StatusTypeDef gyro_status = HAL_ERROR;
  HAL_StatusTypeDef accel_status = HAL_ERROR;
  float body_gyro[3], body_accel[3];

  motor_state_cycles++;
  if (bmi088_gyro_init_status == HAL_OK) {
    gyro_status = BMI088_Gyro_Read(&sample);
  }
  if (bmi088_accel_init_status == HAL_OK) {
    accel_status = BMI088_Accel_Read(&accel_sample);
  }

  if (gyro_status == HAL_OK && accel_status == HAL_OK) {
    uint32_t sample_ms = HAL_GetTick();
    float dt_s = have_previous_sample ?
                 (float)(sample_ms - previous_sample_ms) * 0.001f : 0.002f;
    (void)IMUFrame_SensorToBody(sample.rad_s, body_gyro);
    (void)IMUFrame_SensorToBody(accel_sample.m_s2, body_accel);
    imu_accel_norm_m_s2 = sqrtf(body_accel[0] * body_accel[0]
                              + body_accel[1] * body_accel[1]
                              + body_accel[2] * body_accel[2]);
    imu_accel_norm_lpf += 0.15f * (imu_accel_norm_m_s2 - imu_accel_norm_lpf);
    (void)IMUAttitude_Update(body_gyro, body_accel, dt_s);
    {
      IMUAttitudeSample att;
      if (IMUAttitude_GetState(&att) == HAL_OK) {
        float ax_lin = body_accel[0] + 9.80665f * att.gravity[0];
        imu_lin_ax_m_s2 = ax_lin;
        imu_lin_ax_lpf += 0.35f * (ax_lin - imu_lin_ax_lpf);
        /* 只锁存正向冲击峰值（真机 CSV 实测前撞盒为正 +6~+26 m/s^2，后撞墙为负 -9~-13 m/s^2） */
        if (imu_lin_ax_lpf > imu_lin_ax_win_peak) {
          imu_lin_ax_win_peak = imu_lin_ax_lpf;
        }
      }
    }
    previous_sample_ms = sample_ms;
    have_previous_sample = 1U;
  } else {
    IMUAttitude_Invalidate();
    have_previous_sample = 0U;
  }
}

/**
  * @brief  500 Hz ELRS CRSF 遥控指令映射与失控保护
  *         - CH2 (idx 1): 前进/后退 vx
  *         - CH4 (idx 3): 转向 wz
  *         - CH6 (idx 5): 总使能/急停开关（上档 2000 us / norm > +0.5 使能运行，中/下档立刻急停失能；
  *                        从非上档拨至上档上升沿自动清故障重新归零起立）
  *         - CH7 (idx 6): 三档模式切换（下档 1000 us=NORMAL，中档 1500 us=JUMP 预备，上档 2000 us=STAIRS）
  *         - CH8 (idx 7): 两档按键（仅在 CH7 处于 JUMP 档时，按下上升沿触发 JUMP）
  *         - CH9 (idx 8) + CH5 (idx 4): 恢复模式双重确认（CH9 高位且按下 CH5 1000 us 上升沿触发 RECOVER；
  *                        若 CH6 已在上档但处于停机态，也可直接重新使能起立）
  *         - crsf_control_enable==0 时仅更新在线状态与开关监测，不干预电机控制
  */
static void StepRC500(void)
{
  static uint8_t prev_ch6_arm = 0U;
  static uint8_t prev_ch8_btn = 0U;
  static uint8_t prev_climb_combo = 0U;
  static uint8_t ch6_seen_disarmed = 0U; /* 上电必须先看到 CH6 处于中/下档，再拨到上档才允许解锁起立 */
  uint32_t now = HAL_GetTick();
  uint8_t online = CRSF_IsOnline(now, 250U);
  uint8_t ch5_btn, ch6_arm, ch8_btn, ch9_recover_en;

  if (!online) {
    if (policy_stair_jump_stage > 0U && policy_stair_jump_stage < 5U) {
      policy_stair_jump_stage = 0U;
      policy_stair_abort = 5U;
      policy_vx_cmd_slewed = 0.0f;
      policy_cmd_height_m = POLICY_DEFAULT_HEIGHT_M;
    }
    prev_ch6_arm = 0U;
    prev_ch8_btn = 1U; /* Require a release after link loss. */
    prev_climb_combo = 0U;
    if (crsf_control_enable) {
      /* 遥控断联：立即归零速度指令让机器人原地站稳，未启动时禁止自动起立 */
      policy_cmd_vx_m_s = 0.0f;
      policy_cmd_wz_rad_s = 0.0f;
      if (zero500.phase == 0U && !PolicySixOwnsWheels()) {
        rc_arm_latched = 0U;
      }
    }
    return;
  }

  /* 1. 解析 CH7 三档开关（随时更新，方便监听模式核对档位） */
  if (crsf_state.norm[6] < -0.5f) {
    rc_mode_select = 0U; /* 下档 1000 us: NORMAL */
  } else if (crsf_state.norm[6] <= 0.5f) {
    rc_mode_select = 1U; /* 中档 1500 us: JUMP 预备 */
  } else {
    rc_mode_select = 2U; /* 上档 2000 us: STAIRS */
  }

  ch5_btn        = (crsf_state.norm[4] < -0.5f) ? 1U : 0U; /* CH5 按下=1000 us */
  ch6_arm        = (crsf_state.norm[5] >  0.5f) ? 1U : 0U; /* CH6 上档=2000 us 使能 */
  ch8_btn        = (crsf_state.norm[7] >  0.5f) ? 1U : 0U;
  ch9_recover_en = (crsf_state.norm[8] >  0.5f) ? 1U : 0U;

  if (!ch6_arm) {
    ch6_seen_disarmed = 1U;
  }

  if (!crsf_control_enable) {
    prev_ch6_arm = ch6_arm;
    prev_ch8_btn = ch8_btn;
    prev_climb_combo = (uint8_t)(ch9_recover_en && ch5_btn);
    return;
  }

  /* 2. CH6 (idx 5) 非上档 (<= 0.5f，即中档/下档)：急停断电保护 */
  if (!ch6_arm) {
    rc_arm_latched = 0U;
    policy_cmd_vx_m_s = 0.0f;
    policy_cmd_wz_rad_s = 0.0f;
    if (policy_six_state == 1U || policy_six_state == 2U ||
        zero500.phase == 1U || zero500.phase == 2U || zero500.phase == 3U) {
      policy_zero_pose_abort = 1U;
    }
    if (policy_belly_push_active) {
      policy_belly_push_phase = 5U; /* 立即安全停轮并失能 6 电机 */
    }
    crsf_height_mode_active = 0U;
    policy_active_mode = 0U;
    policy_cmd_height_m = POLICY_DEFAULT_HEIGHT_M;
    policy_climb_auto_approach = 0U;
    policy_climb_manual_armed = 0U;
    policy_climb_auto_ticks = 0U;
    policy_climb_phase = 0U;
    policy_climb_ticks = 0U;
    policy_climb_stand_ticks = 0U;
    policy_stairs_phase = 0U;
    policy_stairs_done = 0U;
    policy_stairs_land_ticks = 0U;
    policy_jump_request = 0U;
    policy_jump_crouch_ticks = 0U;
    policy_jump_phase = 0U;
    policy_jump_land_ticks = 0U;
    policy_stair_jump_stage = 0U;
    policy_jump_stair_active = 0U;
    policy_stair_jump_ticks = 0U;
    policy_cmd_roll_rad = 0.0f;
    policy_cmd_stagger_rad = 0.0f;
    policy_roll_slewed = 0.0f;
    policy_stagger_slewed = 0.0f;
    prev_ch6_arm = 0U;
    prev_ch8_btn = ch8_btn;
    prev_climb_combo = (uint8_t)(ch9_recover_en && ch5_btn);
    return;
  }

  /* 2b. CH6 拨至上档上升沿（且上电后曾处于中/下档）：CH9=2000 时触发趴台推车进台第 1 步，否则正常起立 */
  if (!prev_ch6_arm && ch6_seen_disarmed) {
    if (ch9_recover_en && zero500.phase == 0U && !PolicySixOwnsWheels()) {
      rc_arm_latched = 0U;
      policy_belly_push_active = 1U;
      policy_belly_push_phase = 1U;
      belly_push_t0_ms = HAL_GetTick();
    } else {
      rc_arm_latched = 1U;
      if (zero500.phase == 0U && !PolicySixOwnsWheels() && policy_autostart_state != 0U) {
        policy_zero_pose_abort = 0U;
        policy_zero_pose_error = 0U;
        policy_zero_pose_state = 0U;
        policy_six_error = 0U;
        policy_six_state = 0U;
        policy_handoff_error = 0U;
        policy_handoff_state = 0U;
        policy_autostart_state = 0U;
      }
    }
  }

  /* 3. CH10 (idx 9) 点按翻转切换腿长模式：按一次进入（锁油门不变，仅 CH3 平滑调腿长），再按一次退出（锁腿长，CH3 恢复调速） */
  {
    static uint8_t prev_ch10_btn = 0U;
    uint8_t ch10_btn = (crsf_state.norm[9] > 0.5f) ? 1U : 0U;
    float thr = PolicyExecution_Clamp(0.5f * (crsf_state.norm[2] + 1.0f), 0.0f, 1.0f);
    float vx_scale = PolicyExecution_Clamp(crsf_speed_scale, 0.20f, 1.00f);
    float wz_scale;
    float vx_stick = -CRSF_ApplyDeadzone(crsf_state.norm[1], crsf_deadzone); /* 前后方向已互换 */
    float wz_stick = -CRSF_ApplyDeadzone(crsf_state.norm[3], crsf_deadzone);
    float vx_lim = (vx_stick >= 0.0f) ? crsf_max_vx_m_s : crsf_max_vx_back_m_s;
    /* 高腿安全限速：h > 0.175 m 时后退与转向平滑缩减，前进保留 0.38 m/s */
    float wz_lim = crsf_max_wz_rad_s;
    if (policy_cmd_height_m > 0.175f) {
      float t_h = PolicyExecution_Clamp((policy_cmd_height_m - 0.175f) / 0.045f, 0.0f, 1.0f);
      float tall_floor = (vx_stick < 0.0f) ? 0.55f : 0.35f;
      float tall_lim = vx_lim - t_h * (vx_lim - tall_floor);
      if (tall_lim < vx_lim) vx_lim = tall_lim;
      if (ch9_recover_en && vx_stick < 0.0f) {
        /* CH9=2000 高腿冲台模式：前进 (vx_stick < 0) 直接给足 1.05 m/s，不受 CH3 油门衰减 */
        vx_lim = 1.05f;
        vx_scale = 1.0f;
      }
      float tall_wz = wz_lim - t_h * (wz_lim - 1.15f);
      if (tall_wz < wz_lim) wz_lim = tall_wz;
    } else if (fabsf(wz_stick) > 0.10f && vx_stick > 0.0f) {
      /* 0.75 m/s 高速边走边转防单轮饱和保护：打方向时前进上限平滑降至 0.55 m/s、转向同步限 1.50 rad/s */
      float t_turn = PolicyExecution_Clamp((fabsf(wz_stick) - 0.10f) / 0.35f, 0.0f, 1.0f);
      float turn_vx_cap = vx_lim - t_turn * (vx_lim - 0.55f);
      if (turn_vx_cap < vx_lim) vx_lim = turn_vx_cap;
      if (vx_stick * vx_scale > 0.55f && wz_lim > 1.50f) wz_lim = 1.50f;
    }

    if (ch10_btn && !prev_ch10_btn) {
      crsf_height_mode_active = crsf_height_mode_active ? 0U : 1U;
    }
    prev_ch10_btn = ch10_btn;

    if (crsf_height_mode_active) {
      float h_min = PolicyExecution_Clamp(crsf_height_min_m, POLICY_HEIGHT_MIN_M, 0.170f);
      float h_max = PolicyExecution_Clamp(crsf_height_max_m, 0.160f, 0.245f);
      if (h_max < h_min) h_max = h_min;
      float h_target = h_min + thr * (h_max - h_min);
      float max_step = PolicyExecution_Clamp(crsf_height_slew_m_s, 0.02f, 0.15f) * 0.002f; /* 500 Hz */
      float dh = PolicyExecution_Clamp(h_target - policy_cmd_height_m, -max_step, max_step);
      policy_cmd_height_m = PolicyExecution_Clamp(policy_cmd_height_m + dh, h_min, h_max);
      /* 速度比例保持进入腿长模式前的值不变 */
      wz_scale = 0.50f + 0.50f * ((vx_scale - 0.20f) / 0.80f);
    } else {
      vx_scale = 0.20f + 0.80f * thr;
      wz_scale = 0.50f + 0.50f * thr;
      crsf_speed_scale = vx_scale;
    }
    policy_cmd_vx_m_s   = vx_stick * (vx_lim * vx_scale);
    policy_cmd_wz_rad_s = wz_stick * (wz_lim * wz_scale);

    /* 3b. CH7 上档 (rc_mode_select==2) -> 专职交叉步模式：停在 17.0 cm 最佳对称行程，CH4（自动回中）柔和控前后交叉步 (±18°)，绝不撞机械限位 */
    if (rc_mode_select == 2U && policy_six_state == 2U && !policy_climb_auto_approach) {
      float h_step_st = 0.05f * 0.002f; /* 500 Hz -> 平滑到 17.0 cm（hip1≈+6°, hip2≈-2°，双向 ±18° 均严格在 [-19..+48]/[-38..+20] 内） */
      float dh_st = PolicyExecution_Clamp(0.170f - policy_cmd_height_m, -h_step_st, h_step_st);
      policy_cmd_height_m = PolicyExecution_Clamp(policy_cmd_height_m + dh_st, 0.140f, 0.192f);
      if (policy_active_mode == 3U) {
        policy_active_mode = 0U;
      }
      policy_cmd_roll_rad    = 0.0f;
      policy_cmd_stagger_rad = CRSF_ApplyDeadzone(crsf_state.norm[3], crsf_deadzone) * 0.314f; /* CH4 左右（自动回中）: ±18° 交叉步 */
      policy_cmd_vx_m_s      = vx_stick * 0.28f;
      policy_cmd_wz_rad_s    = 0.0f;
    } else {
      policy_cmd_roll_rad    = 0.0f;
      policy_cmd_stagger_rad = 0.0f;
      policy_stairs_done     = 0U;
      if (policy_active_mode == 3U && policy_stairs_phase == 0U) {
        policy_active_mode = 0U;
        policy_cmd_height_m = POLICY_DEFAULT_HEIGHT_M;
      }
    }
  }

  /* 4. CH7=NORMAL(下档) 且 CH9 (=2000) 时锁存武装 IMU 撞台爬（与 CH7=JUMP 中档自动定距跳台阶互不干扰） */
  if (rc_mode_select == 0U && ch9_recover_en && policy_six_state == 2U && policy_active_mode == 0U) {
    policy_climb_manual_armed = 1U;
  } else if (rc_mode_select != 0U) {
    policy_climb_manual_armed = 0U;
  }
  {
    uint8_t climb_combo = (uint8_t)(ch9_recover_en && ch5_btn);
    if (climb_combo && !prev_climb_combo) {
      if (policy_six_state == 2U && (policy_active_mode == 0U || (policy_active_mode == 3U && policy_stairs_phase == 0U))) {
        policy_active_mode = 0U;
        crsf_height_mode_active = 0U;
        policy_climb_auto_approach = 1U;
        policy_climb_manual_armed = 1U;
        policy_climb_auto_ticks = 0U;
      } else if (zero500.phase == 0U && !PolicySixOwnsWheels() && policy_autostart_state != 0U) {
        policy_zero_pose_abort = 0U;
        policy_zero_pose_error = 0U;
        policy_zero_pose_state = 0U;
        policy_six_error = 0U;
        policy_six_state = 0U;
        policy_handoff_error = 0U;
        policy_handoff_state = 0U;
        policy_autostart_state = 0U;
      }
    }
    prev_climb_combo = climb_combo;
  }
  /* 4b. CH9+CH5 一键升腿执行 (500 Hz)：仅平滑升至 24.2 cm，不覆盖 CH2/CH4 摇杆指令 */
  if (policy_climb_auto_approach) {
    if (policy_six_state != 2U || policy_active_mode != 0U) {
      policy_climb_auto_approach = 0U;
      policy_climb_auto_ticks = 0U;
    } else {
      float h_step_c = 0.08f * 0.002f; /* 500 Hz -> 0.08 m/s 丝滑升至 22.2 cm（实测 22.1 cm 前后最稳可控） */
      float dh_c = PolicyExecution_Clamp(0.222f - policy_cmd_height_m, -h_step_c, h_step_c);
      policy_cmd_height_m = PolicyExecution_Clamp(policy_cmd_height_m + dh_c, POLICY_HEIGHT_MIN_M, 0.245f);
      if (policy_cmd_height_m >= 0.221f) {
        policy_climb_auto_approach = 0U;
      }
    }
  }

  /* 5. CH7 切到 JUMP 档 (rc_mode_select==1) + CH8 上升沿：
   *    - CH9=1000: 原生原地跳 (100% 保持不动)
   *    - CH9=2000: FLAT_RUN_TEST skips contact and reverse. Stair mode: 「轻触台阶定距 -> 退后 55 cm -> 助跑预蹲 -> 台前 22 cm 自动起跳上台」 */
  if (policy_stair_jump_stage > 0U && policy_stair_jump_stage < 5U) {
    float vx_chk = -CRSF_ApplyDeadzone(crsf_state.norm[1], crsf_deadzone);
    if (!ch9_recover_en || rc_mode_select != 1U || vx_chk > 0.35f) {
      /* 拨回 CH9=1000、切走 CH7 或向后拉 CH2 摇杆：随时安全中止自动跳台 */
      policy_stair_jump_stage = 0U;
      policy_jump_stair_active = 0U;
      policy_stair_jump_ticks = 0U;
      policy_cmd_vx_m_s = 0.0f;
      policy_cmd_height_m = POLICY_DEFAULT_HEIGHT_M;
    }
  }
  if (rc_mode_select == 1U && ch8_btn && !prev_ch8_btn &&
      policy_six_state == 2U && policy_active_mode == 0U) {
    if (ch9_recover_en) {
      if (policy_stair_jump_stage || policy_jump_crouch_ticks || policy_jump_land_ticks ||
          policy_jump_request || fabsf(crsf_state.norm[1]) > 0.10f ||
          fabsf(crsf_state.norm[3]) > 0.10f) {
        prev_ch8_btn = ch8_btn;
        return;
      }
      policy_stair_abort = 0U;
      policy_stair_jump_stage = FLAT_RUN_TEST ? 3U : 1U;
      policy_jump_crouch_h_m = policy_cmd_height_m;
      policy_stair_jump_ticks = 0U;
      policy_stair_jump_odom_m = 0.0f;
      policy_jump_stair_active = 0U;
      policy_jump_trigger_count++;
    } else {
      policy_stair_jump_stage = 0U;
      policy_jump_stair_active = 0U;
      policy_jump_request = 1U;
      policy_jump_trigger_count++;
    }
  }

  prev_ch6_arm = ch6_arm;
  prev_ch8_btn = ch8_btn;
}

/* ============================================================================
 * 模块 B：四髋策略交接 (StepPolicyHandoff)
 * ============================================================================ */

/**
  * @brief  管理四髋从零位保持平滑交接给神经网络策略（支持超时/异常安全回零）
  *         state: 0=空闲, 1=渐变混入, 2=策略运行, 3=回零, 100=回零完成, 255=拒绝/失败
  */
static void StepPolicyHandoff(float requested[4], const float actual_offset[4])
{
  uint32_t j, now = HAL_GetTick();
  float blend = 0.0f;
  uint8_t active = (policy_handoff_state == 1U || policy_handoff_state == 2U);

  /* 处理取消请求 */
  if (policy_handoff_request == 2U) {
    policy_handoff_request = 0U;
    if (active) {
      policy_handoff_state = 3U;
      policy_handoff_return_reason = 1U;
    }
  }

  /* 处理启动请求：检查推理就绪、刚度达标、当前位置与目标偏置一致 */
  if (policy_handoff_request == 1U) {
    policy_handoff_request = 0U;
    if (active || policy_handoff_state == 3U) {
      return;
    }
    if (!control500_latched_valid || !policy_inference_enabled ||
        zero500.kp < 49.9f || zero500.kd < 1.99f) {
      policy_handoff_state = 255U;
      policy_handoff_error = 1U;
      return;
    }
    for (j = 0U; j < 4U; j++) {
      float diff = actual_offset[j] - policy_zero_hold_offset_request[j];
      if (!(actual_offset[j] < 0.30f && actual_offset[j] > -0.30f &&
            policy_zero_hold_offset_request[j] < 0.30f && policy_zero_hold_offset_request[j] > -0.30f &&
            diff < 0.005f && diff > -0.005f)) {
        policy_handoff_state = 255U;
        policy_handoff_error = 2U;
        return;
      }
    }
    policy_handoff_state = 1U;
    policy_handoff_error = 0U;
    policy_handoff_return_reason = 0U;
    policy_handoff_since_ms = now;
    policy_handoff_elapsed_ms = 0U;
    policy_handoff_limit_count = 0U;
    policy_handoff_dispatch_count = 0U;
  }

  /* 运行期检查超时、目标有效性以及数值安全范围（同时拦截 NaN/Inf） */
  active = (policy_handoff_state == 1U || policy_handoff_state == 2U);
  if (active) {
    uint32_t max_ms = policy_trial_ground
                      ? (policy_execution_normal ? policy_normal_trial_duration_ms : 2000U)
                      : 15000U;
    policy_handoff_elapsed_ms = now - policy_handoff_since_ms;
    if (max_ms > 0U && policy_handoff_elapsed_ms >= max_ms) {
      policy_handoff_state = 3U;
      policy_handoff_return_reason = 2U;
    } else if (!control500_latched_valid || !policy_inference_enabled) {
      policy_handoff_state = 3U;
      policy_handoff_return_reason = 3U;
    } else {
      {
        uint8_t in_jump_lim = (policy_active_mode != 0U || policy_jump_land_ticks > 0U || policy_cmd_height_m > 0.185f ||
                               rc_mode_select == 2U || fabsf(policy_roll_slewed) > 0.01f || fabsf(policy_stagger_slewed) > 0.01f) ? 1U : 0U;
        float q_lo = (policy_active_mode == 4U) ? -2.05f : ((policy_active_mode == 2U && policy_jump_stair_active) ? -1.02f : (in_jump_lim ? -0.72f : -0.55f));
        float q_hi = (policy_active_mode == 4U) ?  2.05f : (in_jump_lim ?  1.00f :  0.62f);
        for (j = 0U; j < 4U; j++) {
          float q = control500_shadow_target[j];
          if (!(q >= q_lo && q <= q_hi)) {
            policy_handoff_state = 3U;
            policy_handoff_return_reason = 4U;
            break;
          }
        }
      }
    }
  }

  /* 输出混入后的髋角目标或执行平滑回零 */
  active = (policy_handoff_state == 1U || policy_handoff_state == 2U);
  if (active) {
    if (policy_execution_normal) {
      blend = 1.0f;
    } else {
      uint32_t ramp_ms = policy_trial_ground ? 500U : 5000U;
      blend = (policy_handoff_elapsed_ms < ramp_ms)
              ? ((float)policy_handoff_elapsed_ms / (float)ramp_ms)
              : 1.0f;
    }
    policy_handoff_state = (blend < 1.0f) ? 1U : 2U;
    for (j = 0U; j < 4U; j++) {
      float q = control500_shadow_target[j];
      float bounded = q;
      if (!policy_trial_ground) {
        if (bounded > 0.17453293f) { bounded = 0.17453293f; policy_handoff_limit_count++; }
        if (bounded < -0.17453293f) { bounded = -0.17453293f; policy_handoff_limit_count++; }
      }
      requested[j] = blend * bounded;
      policy_handoff_values[j] = q;
      policy_handoff_values[4U + j] = requested[j];
    }
  } else if (policy_handoff_state == 3U) {
    uint8_t zero_reached = 1U;
    for (j = 0U; j < 4U; j++) {
      requested[j] = 0.0f;
      policy_handoff_values[4U + j] = 0.0f;
      if (!(actual_offset[j] < 0.00001f && actual_offset[j] > -0.00001f)) {
        zero_reached = 0U;
      }
    }
    if (zero_reached) {
      policy_handoff_state = 100U;
    }
  }
}

/* ============================================================================
 * 模块 C：六电机联合执行与双轮 500 Hz 控制 (StepPolicySix500)
 *   - 负责双轮使能、MIT 速度闭环、500 Hz 俯仰角速度阻尼、跌倒自动切 RECOVER、
 *     离地/拎起支撑力矩断电保护，以及异常时立即双轮+四髋急停失能。
 *   - policy_six_state: 0=空闲, 1=轮子使能, 2=策略运行, 3=减速制动, 4=失能清理,
 *                       100=正常结束, 255=故障停机
 *   - policy_six_error: 1..11=使能/通信/超限, 12=姿态/角速度/恢复超时,
 *                       13=MIT限幅异常, 14=离地/拎起保护触发
 * ============================================================================ */

static uint8_t PolicySixOwnsWheels(void)
{
  return (policy_six_state >= 1U && policy_six_state <= 4U) ? 1U : 0U;
}

/**
  * @brief  触发六电机急停保护：记录故障码、立即失能双轮并置位四髋中止标志
  */
static void FailPolicySix(uint32_t error, uint32_t now)
{
  policy_six_error = error;
  policy_six_reason = 100U + error;
  policy_six_state = 4U;
  six_phase_ms = now;
  six_disable_ms = now - 20U;
  policy_six_disabled_mask = 0U;
  policy_zero_pose_abort = 1U;
  policy_inference_enabled = 0U;
  (void)DM_MotorDisable(MOTOR_LEFT_WHEEL);
  (void)DM_MotorDisable(MOTOR_RIGHT_WHEEL);
}

static void StepPolicySix500(void)
{
  static const uint8_t ids[2] = {MOTOR_LEFT_WHEEL, MOTOR_RIGHT_WHEEL};
  static PolicyFrameInput ground_imu;
  PolicyExecutionMIT normal_wheel;
  DM_MotorState s[2];
  uint32_t j, now = HAL_GetTick();

  /* 1. 处理手动取消请求 */
  if (policy_six_request == 2U) {
    policy_six_request = 0U;
    if (policy_six_state == 1U || policy_six_state == 2U) {
      policy_six_state = (policy_six_state == 1U) ? 4U : 3U;
      six_phase_ms = now;
      six_disable_ms = now - 20U;
      policy_six_reason = 1U;
      policy_handoff_request = 2U;
    }
  }

  /* 2. 处理启动请求 (request=5: 正式 1 Nm 额定 / RECOVER 1.8 Nm 爆发; 4: 峰值; 1/3: 调试模式) */
  if (policy_six_request == 1U || policy_six_request == 3U ||
      policy_six_request == 4U || policy_six_request == 5U) {
    uint32_t rated  = (policy_six_request == 5U);
    uint32_t normal = (policy_six_request == 4U || rated);
    uint32_t ground = (policy_six_request == 3U || normal);
    policy_six_request = 0U;
    if (PolicySixOwnsWheels()) {
      return;
    }
    /* 前置检查：四髋必须已完成归零保持且刚度达标 */
    if (zero500.phase != 3U || policy_zero_pose_state != 5U || !policy_zero_hold_enable ||
        !control500_latched_valid || !policy_inference_enabled ||
        zero500.kp < 49.9f || zero500.kd < 1.99f) {
      policy_six_state = 255U;
      policy_six_error = 1U;
      return;
    }
    for (j = 0U; j < 4U; j++) {
      float diff = zero500.offset[j] - policy_zero_hold_offset_request[j];
      if (!(zero500.offset[j] < 0.30f && zero500.offset[j] > -0.30f &&
            policy_zero_hold_offset_request[j] < 0.30f && policy_zero_hold_offset_request[j] > -0.30f &&
            diff < 0.005f && diff > -0.005f)) {
        policy_six_state = 255U;
        policy_six_error = 2U;
        return;
      }
    }
    /* 检查双轮处于失能且静止状态 */
    for (j = 0U; j < 2U; j++) {
      if (DM_MotorGetState(ids[j], &s[j]) != HAL_OK || !s[j].valid || s[j].error != 0U ||
          now - s[j].last_rx_ms > 30U ||
          !(s[j].velocity_rad_s < 0.15f && s[j].velocity_rad_s > -0.15f)) {
        policy_six_state = 255U;
        policy_six_error = 3U;
        return;
      }
      six_enable_rx[j] = s[j].rx_count;
      six_velocity[j] = 0.0f;
    }
    /* NORMAL 地面起立要求初始直立 (倾角 <= 10 deg)；RECOVER 允许倒地启动 */
    if (ground && (PolicyObservation_ReadIMU(&ground_imu) != HAL_OK ||
        (policy_active_mode == 0U && !(ground_imu.gravity[2] < -0.98480775f)))) {
      policy_six_state = 255U;
      policy_six_error = 12U;
      return;
    }

    policy_trial_ground = ground;
    policy_execution_normal = normal ? (rated ? 2U : 1U) : 0U;
    if (normal) {
      policy_normal_ready_generation = 0U;
      policy_normal_reset_request = 1U;
    }
    if (ground) {
      ResetFallTrace(now);
    }
    policy_six_error = 0U;
    policy_six_reason = 0U;
    policy_six_disabled_mask = 0U;
    policy_six_wheel_frames = 0U;
    policy_six_elapsed_ms = 0U;
    memset((void *)policy_six_values, 0, sizeof(policy_six_values));
    policy_six_state = 1U;
    six_phase_ms = now;
    for (j = 0U; j < 2U; j++) {
      if (DM_MotorEnable(ids[j]) != HAL_OK) {
        FailPolicySix(4U, now);
        return;
      }
    }
  }

  if (!PolicySixOwnsWheels()) {
    return;
  }

  /* 3. 姿态与跌倒监控（含自动切入 RECOVER 逻辑） */
  if (policy_trial_ground && !policy_six_error) {
    uint8_t valid = (PolicyObservation_ReadIMU(&ground_imu) == HAL_OK);
    for (j = 0U; j < 3U; j++) {
      policy_ground_guard[j] = ground_imu.gravity[j];
      policy_ground_guard[3U + j] = ground_imu.angular_rad_s[j];
    }
    policy_ground_guard[6] = (float)policy_six_elapsed_ms;
    policy_ground_guard[7] = 0.90630779f; /* cos(25 deg) */
    if (!valid) {
      FailPolicySix(12U, now);
      return;
    }
    if (policy_active_mode == 1U || policy_active_mode == 2U || policy_active_mode == 4U) {
      /* RECOVER / JUMP / CLIMB_UP 模式：放宽倾角与俯仰角速度，仅保留极端翻滚/超时硬保护 */
      float mode_timeout = (policy_active_mode == 2U) ? 1.5f
                         : ((policy_active_mode == 4U) ? 3.5f
                            : PolicyExecution_Clamp(policy_recover_timeout_s, 2.0f, 15.0f));
      float mode_elapsed = (policy_active_mode == 2U) ? policy_jump_elapsed_s
                         : ((policy_active_mode == 4U) ? ((float)policy_climb_ticks * 0.01f)
                            : policy_recover_elapsed_s);
      float wx_lim = (policy_active_mode == 2U) ? 22.0f : 15.0f;
      if (!(ground_imu.angular_rad_s[0] < wx_lim && ground_imu.angular_rad_s[0] > -wx_lim &&
            ground_imu.angular_rad_s[1] < 20.0f && ground_imu.angular_rad_s[1] > -20.0f) ||
          (policy_six_state == 2U && mode_elapsed >= mode_timeout)) {
        if ((policy_active_mode == 2U || policy_active_mode == 4U) &&
            policy_six_state == 2U && mode_elapsed >= mode_timeout) {
          policy_active_mode = 0U;
          policy_jump_phase = 0U;
          policy_climb_phase = 0U;
          policy_stairs_done = 1U;
          policy_jump_land_ticks = 35U;
          policy_stairs_land_ticks = 45U;
          policy_cmd_height_m = POLICY_DEFAULT_HEIGHT_M;
        } else {
          FailPolicySix(12U, now);
          return;
        }
      }
    } else if (policy_recover_enable && policy_six_state == 2U) {
      /* NORMAL 模式且开启自动恢复：倾角 >= 25 deg 时自动无缝切换至 RECOVER（跳/下台阶空中与落地 0.35s 冲击窗口放宽瞬时 wx/wy 门限防误杀） */
      {
        uint8_t in_land_guard = (policy_jump_land_ticks > 0U || policy_stairs_land_ticks > 0U ||
            (policy_active_mode == 3U && policy_stairs_phase == 1U)) ? 1U : 0U;
        float wx_lim = in_land_guard ? 28.0f : 10.0f;
        float wy_lim = in_land_guard ? 25.0f : 15.0f;
        if (!(ground_imu.angular_rad_s[0] < wx_lim && ground_imu.angular_rad_s[0] > -wx_lim &&
              ground_imu.angular_rad_s[1] < wy_lim && ground_imu.angular_rad_s[1] > -wy_lim)) {
          FailPolicySix(12U, now);
          return;
        }
      }
      float gz_lim = (rc_mode_select == 2U || fabsf(policy_roll_slewed) > 0.05f) ? -0.82903757f : -0.90630779f; /* 侧身模式放宽至 34 deg，其余保持 25 deg */
      if (!(policy_active_mode == 3U && policy_stairs_phase == 1U) &&
          !(ground_imu.gravity[2] < gz_lim)) {
        policy_active_mode = 1U;
        policy_recover_elapsed_s = 0.0f;
        policy_recover_phase = 2U;
        policy_recover_count++;
      }
    } else {
      /* 未开启自动恢复时的传统倾角保护 */
      float gz_lim = (rc_mode_select == 2U || fabsf(policy_roll_slewed) > 0.05f) ? -0.82903757f : -0.90630779f;
      if (!(ground_imu.gravity[2] < gz_lim &&
            ground_imu.angular_rad_s[0] < 3.0f && ground_imu.angular_rad_s[0] > -3.0f &&
            ground_imu.angular_rad_s[1] < policy_ground_pitch_rate_limit &&
            ground_imu.angular_rad_s[1] > -policy_ground_pitch_rate_limit)) {
        FailPolicySix(12U, now);
        return;
      }
    }
  }

  /* 4. 联动检查四髋状态 */
  if (policy_six_state != 4U &&
      (policy_zero_pose_abort || zero500.phase != 3U ||
       policy_zero_pose_state != 5U || policy_zero_pose_error)) {
    FailPolicySix(5U, now);
    return;
  }

  /* 5. 双轮通信、实测力矩与轮速安全包络检查 */
  for (j = 0U; j < 2U; j++) {
    float w_torque_guard = (policy_active_mode == 1U || policy_active_mode == 2U ||
        policy_active_mode == 3U || policy_active_mode == 4U || policy_jump_land_ticks > 0U ||
        policy_stairs_land_ticks > 0U || policy_cmd_height_m > 0.195f) ? 2.2f :
        (policy_execution_normal == 1U ? POLICY_NORMAL_WHEEL_EFFORT_NM : 1.0f);
    float w_speed_guard = (policy_active_mode == 1U || policy_execution_normal) ? 30.0f :
        (policy_trial_ground ? (policy_ground_wheel_limit + 1.0f) : 3.0f);
    if (DM_MotorGetState(ids[j], &s[j]) != HAL_OK || !s[j].valid ||
        now - s[j].last_rx_ms > 30U || s[j].error > 1U ||
        !(s[j].torque_nm < w_torque_guard && s[j].torque_nm > -w_torque_guard &&
          s[j].velocity_rad_s < w_speed_guard && s[j].velocity_rad_s > -w_speed_guard)) {
      if (policy_six_state != 4U) {
        FailPolicySix(6U, now);
      }
      break;
    }
    policy_six_values[6U + j] = s[j].velocity_rad_s;
    policy_six_values[8U + j] = s[j].torque_nm;
  }

  /* 6. 离地/拎起支撑力矩保护：JUMP/STAIRS/CLIMB_UP 及落地窗口内屏蔽离地保护 */
  if (policy_trial_ground && policy_six_state == 2U && policy_air_detect_enable &&
      policy_active_mode != 2U && policy_active_mode != 3U && policy_active_mode != 4U &&
      policy_jump_land_ticks == 0U && policy_stairs_land_ticks == 0U) {
    static const uint8_t h_ids[4] = {
      MOTOR_LEFT_HIP_1, MOTOR_LEFT_HIP_2, MOTOR_RIGHT_HIP_1, MOTOR_RIGHT_HIP_2
    };
    DM_MotorState hs;
    float hsum = 0.0f;
    uint8_t h_ok = 1U;
    for (j = 0U; j < 4U; j++) {
      if (DM_MotorGetState(h_ids[j], &hs) == HAL_OK && hs.valid) {
        float tq = hs.torque_nm;
        hsum += (tq < 0.0f) ? -tq : tq;
      } else {
        h_ok = 0U;
      }
    }
    policy_air_htau_sum_nm = hsum;
    if (h_ok) {
      float thr = PolicyExecution_Clamp(policy_air_htau_thresh_nm, 0.5f, 3.5f);
      float w_avg = 0.5f * (fabsf(s[0].velocity_rad_s) + fabsf(s[1].velocity_rad_s));
      float w_cmd_est = fabsf(policy_vx_cmd_slewed) * 25.0f + fabsf(policy_wz_cmd_slewed) * 3.5f;
      if (w_cmd_est > 18.0f) w_cmd_est = 18.0f;
      /* 悬空保护：必须同时满足四髋失载 (hsum < thr) 且双轮相对遥控指令明显空转超速，杜绝地面直立/高速高腿巡航误触发 err=14 */
      uint8_t unloaded = (policy_active_mode == 0U)
          ? (hsum < thr && w_avg > (w_cmd_est + 6.0f))
          : (hsum < thr && w_avg > 10.0f);
      if (unloaded) {
        policy_air_detect_ticks++;
        if (policy_air_detect_ticks >= (policy_active_mode == 0U ? 150U : 200U)) {
          FailPolicySix(14U, now);
          return;
        }
      } else {
        policy_air_detect_ticks = 0U;
      }
    }
  } else {
    policy_air_detect_ticks = 0U;
  }

  /* 7. 状态 4：失能清理（每 20 ms 重发失能帧并发送零力矩刷新状态，直至双轮确认失能） */
  if (policy_six_state == 4U) {
    if (policy_six_disabled_mask != 3U && now - six_disable_ms >= 20U) {
      six_disable_ms = now;
      for (j = 0U; j < 2U; j++) {
        (void)DM_MotorDisable(ids[j]);
      }
    }
    policy_six_disabled_mask = 0U;
    for (j = 0U; j < 2U; j++) {
      if (DM_MotorGetState(ids[j], &s[j]) == HAL_OK && s[j].valid && s[j].error == 0U &&
          now - s[j].last_rx_ms <= 30U && (int32_t)(s[j].last_rx_ms - six_phase_ms) >= 0) {
        policy_six_disabled_mask |= (1UL << j);
      }
      (void)DM_MotorSendMIT(ids[j], 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
      policy_six_wheel_frames++;
      six_velocity[j] = 0.0f;
      policy_six_values[4U + j] = 0.0f;
      policy_six_values[10U + j] = 0.0f;
    }
    if (policy_six_disabled_mask != 3U && now - six_phase_ms >= 1000U) {
      policy_six_error = 10U;
      policy_zero_pose_abort = 1U;
    }
    if (policy_six_disabled_mask == 3U &&
        (policy_handoff_state == 0U || policy_handoff_state == 100U ||
         policy_zero_pose_state == 100U || policy_zero_pose_state == 255U)) {
      policy_six_state = policy_six_error ? 255U : 100U;
    }
    return;
  }

  /* 8. 状态 1：等待双轮使能回执及首帧新鲜策略目标就绪 */
  if (policy_six_state == 1U) {
    uint8_t enabled = 0U;
    for (j = 0U; j < 2U; j++) {
      if (s[j].error == 1U && s[j].rx_count != six_enable_rx[j]) {
        enabled++;
      }
      if (DM_MotorSendMIT(ids[j], 0.0f, 0.0f, 0.0f, 0.0f, 0.0f) != HAL_OK) {
        FailPolicySix(7U, now);
        return;
      }
      policy_six_wheel_frames++;
    }
    if (enabled == 2U && (!policy_execution_normal ||
        (!policy_normal_reset_request && policy_normal_ready_generation != 0U &&
         control500_latched_valid && control500_last_generation == policy_normal_ready_generation))) {
      policy_six_state = 2U;
      policy_six_since_ms = now;
      policy_handoff_request = 1U;
    } else if (now - six_phase_ms >= 500U) {
      FailPolicySix(4U, now);
    }
    return;
  }

  /* 9. 状态 2：运行期时长与交接状态检查 */
  if (policy_six_state == 2U) {
    uint32_t max_ms = policy_trial_ground
                      ? (policy_execution_normal ? policy_normal_trial_duration_ms : 2000U)
                      : 15000U;
    if (policy_handoff_state == 255U) {
      FailPolicySix(11U, now);
      return;
    }
    policy_six_elapsed_ms = now - policy_six_since_ms;
    {
      uint8_t timed_out = (max_ms > 0U && policy_six_elapsed_ms >= max_ms) ? 1U : 0U;
      if (timed_out || !control500_latched_valid || !policy_inference_enabled ||
          policy_handoff_state == 3U || policy_handoff_state == 255U) {
        policy_six_reason = timed_out ? 2U : 3U;
        policy_six_state = 3U;
        six_phase_ms = now;
        policy_handoff_request = 2U;
      }
    }
  }

  /* 10. 计算并下发双轮 MIT 速度控制指令（含 500 Hz 平滑滤波 + 零滞后 wy 阻尼 + Kd 力矩限幅） */
  for (j = 0U; j < 2U; j++) {
    float desired = 0.0f, kd = 0.2f, predicted, w_cmd_out, tff = 0.0f;
    if (s[j].error != 1U) {
      FailPolicySix(8U, now);
      return;
    }
    if (policy_six_state == 2U) {
      float v = control500_shadow_target[10U + j];
      if (!(v >= -34.0f && v <= 34.0f)) {
        policy_six_state = 3U;
        six_phase_ms = now;
        policy_six_reason = 4U;
        policy_handoff_request = 2U;
      } else {
        float bias = PolicyExecution_Clamp(policy_wheel_bias_rad_s, -3.0f, 3.0f);
        desired = v + (j == 0U ? bias : -bias);
        if (policy_execution_normal) {
          desired = PolicyExecution_Clamp(desired, -POLICY_WHEEL_EXECUTION_SPEED_RAD_S,
                                          POLICY_WHEEL_EXECUTION_SPEED_RAD_S);
        } else if (policy_trial_ground) {
          float blend = (policy_six_elapsed_ms < 500U) ? ((float)policy_six_elapsed_ms / 500.0f) : 1.0f;
          desired = PolicyExecution_Clamp(desired, -policy_ground_wheel_limit, policy_ground_wheel_limit) * blend;
        } else {
          desired = PolicyExecution_Clamp(desired, -2.0f, 2.0f);
        }
        policy_six_values[j] = control500_shadow_target[8U + j];
        policy_six_values[2U + j] = v;
      }
    }

    /* 500 Hz 轮速指令平滑（RECOVER 与 V7.0 跳台阶用 alpha=1.0 零额外滞后，NORMAL 模式平滑消除 100 Hz 阶梯） */
    if (policy_trial_ground && policy_six_state == 2U) {
      float alpha = (policy_active_mode == 1U || (policy_active_mode == 2U && policy_jump_stair_active)) ? 1.0f :
                    PolicyExecution_Clamp(policy_wheel_cmd_smooth_alpha, 0.05f, 1.0f);
      six_velocity[j] += alpha * (desired - six_velocity[j]);
    } else {
      float step = policy_trial_ground ? 0.04f : 0.002f;
      if (six_velocity[j] < desired) {
        six_velocity[j] += step;
        if (six_velocity[j] > desired) six_velocity[j] = desired;
      } else if (six_velocity[j] > desired) {
        six_velocity[j] -= step;
        if (six_velocity[j] < desired) six_velocity[j] = desired;
      }
    }

    w_cmd_out = six_velocity[j];
    /* NORMAL / STAIRS_TALL 模式下叠加 500 Hz 零滞后机身俯仰角速度 wy 阻尼（空中屏蔽） */
    if (policy_trial_ground && policy_six_state == 2U &&
        (policy_active_mode == 0U || (policy_active_mode == 3U && policy_stairs_phase == 0U)) &&
        policy_wheel_wy_damp_gain > 0.0f) {
      float gyro_now[3];
      if (IMUFrame_GetBodyGyro(gyro_now) == HAL_OK) {
        /* 低腿长时倒立摆固有频率 sqrt(g/h) 更高、50ms 延迟更易激起 8.3 Hz 抖动：按 0.1613/h 增强零滞后 wy 阻尼（高腿微降、低腿增强至 ~3.3） */
        float h_inv = PolicyExecution_Clamp(POLICY_DEFAULT_HEIGHT_M / PolicyExecution_Clamp(policy_cmd_height_m, 0.110f, 0.210f), 0.85f, 1.45f);
        float rev_boost = (policy_active_mode == 0U && policy_vx_cmd_slewed > 0.05f) ? 1.40f : 1.0f;
        float gd = (policy_active_mode == 3U || policy_cmd_height_m > 0.195f)
            ? 3.0f
            : (PolicyExecution_Clamp(policy_wheel_wy_damp_gain, 0.0f, 8.0f) * h_inv * rev_boost);
        float wy_add = gd * gyro_now[1];
        if (policy_jump_land_ticks > 0U) {
          wy_add = PolicyExecution_Clamp(wy_add, -6.0f, 6.0f);
        }
        w_cmd_out += (j == 0U ? wy_add : -wy_add);
        w_cmd_out = PolicyExecution_Clamp(w_cmd_out, -POLICY_WHEEL_EXECUTION_SPEED_RAD_S,
                                          POLICY_WHEEL_EXECUTION_SPEED_RAD_S);
        /* 落地缓冲期按仿真 2.0 Nm 轮毂饱和特性软限幅在 +-1.80 Nm 内，既 100% 对齐训练又绝不撞 2.2 Nm 急停门限 */
        if (policy_jump_land_ticks > 0U && kd > 0.01f) {
          float w_max_err = 1.80f / kd;
          float w_err_now = w_cmd_out - s[j].velocity_rad_s;
          if (w_err_now > w_max_err) w_cmd_out = s[j].velocity_rad_s + w_max_err;
          else if (w_err_now < -w_max_err) w_cmd_out = s[j].velocity_rad_s - w_max_err;
        }
      }
    }

    /* 预测力矩限幅（CLIMB_UP Phase 1 双轮纯零力矩自由滑行，不刹车抬头也不正转踢翻；助跑跳 Phase 1 柔和防跷头 0.08/0.15 Nm） */
    if (policy_active_mode == 4U && policy_climb_phase == 1U) {
      w_cmd_out = 0.0f;
      kd = 0.0f;
      tff = 0.0f;
      predicted = 0.0f;
    } else {
      predicted = fabsf(kd * (w_cmd_out - s[j].velocity_rad_s));
      if (policy_execution_normal) {
        uint8_t is_stair_jump = (policy_active_mode == 2U && policy_jump_stair_active) ? 1U : 0U;
        float wkd = is_stair_jump
            ? 0.24f
            : PolicyExecution_Clamp(policy_normal_wheel_kd, 0.10f, 1.00f);
        float w_effort = is_stair_jump
            ? 1.80f
            : ((policy_active_mode == 2U || policy_active_mode == 4U || policy_jump_land_ticks > 0U)
                ? 1.70f
                : ((policy_active_mode == 3U || policy_cmd_height_m > 0.195f || policy_climb_stand_ticks > 0U)
                    ? 1.60f
                    : ((policy_active_mode == 1U)
                        ? PolicyExecution_Clamp(policy_recover_wheel_effort_nm, 0.8f, POLICY_WHEEL_PEAK_EFFORT_NM)
                        : (policy_execution_normal == 2U ? POLICY_WHEEL_RATED_EFFORT_NM : POLICY_NORMAL_WHEEL_EFFORT_NM))));
        if (!PolicyExecution_WheelMITLimitedKd(w_cmd_out, s[j].velocity_rad_s, wkd, w_effort, &normal_wheel)) {
          FailPolicySix(13U, now);
          return;
        }
        w_cmd_out = normal_wheel.velocity;
        kd = normal_wheel.kd;
      } else if (predicted > 0.9f) {
        kd *= 0.9f / predicted;
      }
    }

    /* 可选库仑摩擦前馈（零力矩卸力滑行期间严格禁止） */
    if (policy_execution_normal && policy_six_state == 2U && policy_wheel_coulomb_ff_nm > 0.0f &&
        kd > 0.0f && !(policy_active_mode == 4U && policy_climb_phase == 1U)) {
      float w_err = w_cmd_out - s[j].velocity_rad_s;
      float ff_amp = PolicyExecution_Clamp(policy_wheel_coulomb_ff_nm, 0.0f, 0.08f);
      tff = ff_amp * (w_err / (fabsf(w_err) + 0.50f));
    }

    if (DM_MotorSendMIT(ids[j], 0.0f, w_cmd_out, 0.0f, kd, tff) != HAL_OK) {
      FailPolicySix(7U, now);
      return;
    }
    policy_six_wheel_frames++;
    policy_six_values[4U + j] = w_cmd_out;
    policy_six_values[10U + j] = kd;
  }

  /* 11. 状态 3：等待减速归零后进入失能清理 */
  if (policy_six_state == 3U && now - six_phase_ms >= 6000U) {
    FailPolicySix(9U, now);
    return;
  }
  if (policy_six_state == 3U && six_velocity[0] == 0.0f && six_velocity[1] == 0.0f &&
      fabsf(s[0].velocity_rad_s) < 0.15f && fabsf(s[1].velocity_rad_s) < 0.15f) {
    policy_six_state = 4U;
    six_phase_ms = now;
    six_disable_ms = now - 20U;
    policy_six_disabled_mask = 0U;
  }
}

/* ============================================================================
 * 模块 D：上电全自动起立/自恢复状态机 (StepPowerOnAutoStart)
 *   - 阶段 0：上电 3 s 后检测 IMU 与 6 电机就绪 -> 启动四髋归零至站立配平角
 *   - 阶段 1：等待四髋归零收敛且刚度达 Kp=50, Kd=2 -> 开启神经网络推理
 *   - 阶段 2：检测到直立 (NORMAL) 或倒地 (RECOVER) -> 自动启动六电机闭环
 * ============================================================================ */

static void StepCalibMailbox500(void)
{
  static uint32_t disable_hold_ticks = 0U;
  uint32_t cmd = policy_calib_cmd;
  uint8_t i;

  if (disable_hold_ticks > 0U) {
    for (i = 1U; i <= DM_MOTOR_COUNT; ++i) {
      (void)DM_MotorDisable(i);
    }
    disable_hold_ticks--;
    if (disable_hold_ticks == 0U && policy_calib_status == 1U) {
      policy_calib_status = 2U;
    }
    return;
  }

  if (cmd == 0U) {
    return;
  }

  if (cmd == 1U) {
    /* 一键失能全部 6 颗电机并锁停自启，方便手动摆正腿部到标定姿态 */
    policy_calib_status = 1U;
    policy_calib_ok_mask = 0U;
    policy_autostart_enable = 0U;
    rc_arm_latched = 0U;
    policy_zero_pose_abort = 1U;
    policy_six_request = 0U;
    policy_inference_enabled = 0U;
    policy_climb_auto_approach = 0U;
    policy_climb_manual_armed = 0U;
    policy_climb_auto_ticks = 0U;
    for (i = 1U; i <= DM_MOTOR_COUNT; ++i) {
      (void)DM_MotorDisable(i);
    }
    policy_calib_ok_mask = 0x7EU;
    disable_hold_ticks = 25U; /* 连续 50 ms 发失能确保 6 颗电机全部切回 error=0 */
    policy_calib_cmd = 0U;
  } else if (cmd == 2U) {
    /* 标定零点并保存到电机 Flash (0xFE)：仅对掩码中且已失能的 4310 髋电机执行 */
    uint32_t mask = policy_calib_mask & 0x6CU;
    uint32_t ok_mask = 0U;
    policy_calib_status = 1U;
    policy_autostart_enable = 0U;
    rc_arm_latched = 0U;
    policy_zero_pose_abort = 1U;
    policy_six_request = 0U;
    policy_inference_enabled = 0U;
    for (i = 1U; i <= DM_MOTOR_COUNT; ++i) {
      if ((mask & (1U << i)) != 0U) {
        if (DM_MotorSaveZero(i) == HAL_OK) {
          ok_mask |= (1U << i);
        }
      }
    }
    policy_calib_ok_mask = ok_mask;
    policy_calib_status = (mask != 0U && ok_mask == mask) ? 2U : 3U;
    policy_calib_cmd = 0U;
  } else if (cmd == 3U) {
    /* 解除标定锁停并清除旧故障码，恢复正常待机（仍需遥控 CH6 解锁起立） */
    policy_zero_pose_abort = 0U;
    policy_zero_pose_error = 0U;
    policy_zero_pose_state = 0U;
    policy_six_error = 0U;
    policy_six_state = 0U;
    policy_handoff_error = 0U;
    policy_handoff_state = 0U;
    policy_autostart_state = 0U;
    policy_autostart_enable = 1U;
    policy_calib_ok_mask = 0x7EU;
    policy_calib_status = 2U;
    policy_calib_cmd = 0U;
  } else {
    policy_calib_status = 3U;
    policy_calib_cmd = 0U;
  }
}

static void StepBellyPush500(void)
{
  static const uint8_t hip_ids[4] = {
    MOTOR_LEFT_HIP_1, MOTOR_LEFT_HIP_2, MOTOR_RIGHT_HIP_1, MOTOR_RIGHT_HIP_2
  };
  static const uint8_t wheel_ids[2] = { MOTOR_LEFT_WHEEL, MOTOR_RIGHT_WHEEL };
  uint32_t now = HAL_GetTick();
  uint32_t dt = now - belly_push_t0_ms;
  uint32_t j;
  DM_MotorState s;

  if (policy_belly_push_phase == 1U) {
    /* 阶段 1 (0..80 ms): 使能全部 6 颗电机 */
    for (j = 1U; j <= DM_MOTOR_COUNT; ++j) {
      (void)DM_MotorEnable((uint8_t)j);
    }
    if (dt >= 80U) {
      policy_belly_push_phase = 2U;
      belly_push_t0_ms = now;
    }
  } else if (policy_belly_push_phase == 2U) {
    /* 阶段 2 (0..350 ms): 四髋零力矩完全自由 (kp=0, kd=0)，仅双轮正转 (+12 rad/s) 把机身尽量往盒子深处送 */
    float u = (dt < 80U) ? ((float)dt / 80.0f) : 1.0f;
    float wc = 12.0f * u;
    float w_cmd[2];
    w_cmd[0] = -(float)MotorDirection_GetSign(MOTOR_LEFT_WHEEL)  * wc; /* 左轮 -wc 真前进 */
    w_cmd[1] = -(float)MotorDirection_GetSign(MOTOR_RIGHT_WHEEL) * wc; /* 右轮 +wc 真前进 */

    for (j = 0U; j < 4U; ++j) {
      (void)DM_MotorSendMIT(hip_ids[j], 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    }
    for (j = 0U; j < 2U; ++j) {
      float kd_w = 0.40f;
      if (DM_MotorGetState(wheel_ids[j], &s) == HAL_OK && s.valid) {
        float tau_w = fabsf(kd_w * (w_cmd[j] - s.velocity_rad_s));
        if (tau_w > 1.8f) {
          kd_w *= (1.8f / tau_w);
        }
      }
      (void)DM_MotorSendMIT(wheel_ids[j], 0.0f, w_cmd[j], 0.0f, kd_w, 0.0f);
    }
    if (dt >= 1200U) {
      /* 纯测阶段 1+2 (1.2 s 髋零力矩 + 轮正转推进)，结束后直接停轮失能 */
      policy_belly_push_phase = 5U;
      belly_push_t0_ms = now;
    }
  } else if (policy_belly_push_phase == 3U) {
    /* 阶段 3 (200 ms 快速干脆提腿): 迅速把双轮抬到盒子顶面高度，双轮零阻尼 */
    static const float m_up[4] = { +0.99f, +1.05f, -0.99f, -1.05f };
    float u = (dt < 200U) ? ((float)dt / 200.0f) : 1.0f;
    float max_err = 0.0f;

    for (j = 0U; j < 4U; ++j) {
      float ref_m = belly_push_hip_hold[j] + u * (m_up[j] - belly_push_hip_hold[j]);
      float kp = 45.0f, kd = 1.8f;
      if (DM_MotorGetState(hip_ids[j], &s) == HAL_OK && s.valid) {
        float err = fabsf(ref_m - s.position_rad);
        float tau = fabsf(kp * (ref_m - s.position_rad) - kd * s.velocity_rad_s);
        if (err > max_err) max_err = err;
        if (tau > 5.5f) {
          float sc = 5.5f / tau;
          kp *= sc;
          kd *= sc;
        }
      }
      (void)DM_MotorSendMIT(hip_ids[j], ref_m, 0.0f, kp, kd, 0.0f);
    }
    for (j = 0U; j < 2U; ++j) {
      (void)DM_MotorSendMIT(wheel_ids[j], 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    }
    if ((dt >= 200U && max_err < 0.10f) || dt >= 600U) {
      policy_belly_push_phase = 4U;
      belly_push_t0_ms = now;
    }
  } else if (policy_belly_push_phase == 4U) {
    /* 阶段 4 (已抬到位):
     *   0..100 ms:   四髋迅速压实至 (+0.82,+0.88,-0.82,-0.88 rad)，双轮起速至 +16 rad/s
     *   100..650 ms: 保持压实 + 双轮正转 +16 rad/s 把整车拉上台面 */
    static const float m_up[4]   = { +0.99f, +1.05f, -0.99f, -1.05f };
    static const float m_down[4] = { +0.82f, +0.88f, -0.82f, -0.88f };
    float u = (dt < 100U) ? ((float)dt / 100.0f) : 1.0f;
    float wc = 16.0f * u;
    float w_cmd[2];
    w_cmd[0] = -(float)MotorDirection_GetSign(MOTOR_LEFT_WHEEL)  * wc; /* 左轮 -wc 真前进 */
    w_cmd[1] = -(float)MotorDirection_GetSign(MOTOR_RIGHT_WHEEL) * wc; /* 右轮 +wc 真前进 */

    for (j = 0U; j < 4U; ++j) {
      float ref_m = m_up[j] + u * (m_down[j] - m_up[j]);
      float kp = 35.0f, kd = 1.5f;
      if (DM_MotorGetState(hip_ids[j], &s) == HAL_OK && s.valid) {
        float tau = fabsf(kp * (ref_m - s.position_rad) - kd * s.velocity_rad_s);
        if (tau > 4.5f) {
          float sc = 4.5f / tau;
          kp *= sc;
          kd *= sc;
        }
      }
      (void)DM_MotorSendMIT(hip_ids[j], ref_m, 0.0f, kp, kd, 0.0f);
    }
    for (j = 0U; j < 2U; ++j) {
      float kd_w = 0.40f;
      if (DM_MotorGetState(wheel_ids[j], &s) == HAL_OK && s.valid) {
        float tau_w = fabsf(kd_w * (w_cmd[j] - s.velocity_rad_s));
        if (tau_w > 2.0f) {
          kd_w *= (2.0f / tau_w);
        }
      }
      (void)DM_MotorSendMIT(wheel_ids[j], 0.0f, w_cmd[j], 0.0f, kd_w, 0.0f);
    }
    if (dt >= 650U) {
      policy_belly_push_phase = 5U;
      belly_push_t0_ms = now;
    }
  } else if (policy_belly_push_phase == 5U) {
    /* 阶段 5: 停轮失能 6 电机并退出 */
    for (j = 1U; j <= DM_MOTOR_COUNT; ++j) {
      (void)DM_MotorDisable((uint8_t)j);
    }
    if (dt >= 40U) {
      policy_belly_push_active = 0U;
      policy_belly_push_phase = 0U;
    }
  } else {
    policy_belly_push_active = 0U;
    policy_belly_push_phase = 0U;
  }
}

static void StepPowerOnAutoStart(void)
{
  /* 与黄金 Stage-D8 + hip_com_trim=-2.35 deg 对齐的站立预偏置，实现无冲击交接 */
  static const float stand_off[4] = {0.00401f, 0.01466f, 0.00401f, 0.01466f};
  uint32_t now = HAL_GetTick(), j;

  if (!policy_autostart_enable) {
    return;
  }
  /* 遥控启动模式：必须遥控在线且经过 CH6 非上档->上档 安全解锁后才允许启动，上电绝不自动起立 */
  if (crsf_control_enable && !rc_arm_latched) {
    return;
  }

  if (policy_autostart_state == 0U) {
    PolicyFrameInput imu_chk;
    DM_MotorState s;
    if (now < 3000U) return;
    if (PolicyObservation_ReadIMU(&imu_chk) != HAL_OK) return;
    for (j = 1U; j <= DM_MOTOR_COUNT; ++j) {
      if (DM_MotorGetState((uint8_t)j, &s) != HAL_OK || !s.valid || s.error != 0U ||
          now - s.last_rx_ms > 30U || fabsf(s.velocity_rad_s) >= 0.1f) {
        return;
      }
    }
    policy_wheel_bias_rad_s = 0.0f;
    policy_zero_hold_gains_request[0] = 50.0f;
    policy_zero_hold_gains_request[1] = 2.0f;
    for (j = 0U; j < 4U; ++j) {
      policy_zero_hold_offset_request[j] = stand_off[j];
    }
    policy_zero_hold_enable = 1U;
    policy_zero_pose_request = 1U;
    policy_autostart_state = 1U;
    return;
  }

  if (policy_autostart_state == 1U) {
    uint8_t ready = 1U;
    if (policy_zero_pose_state == 255U) {
      policy_autostart_state = 99U;
      return;
    }
    if (policy_zero_pose_state != 5U || zero500.kp < 49.9f || zero500.kd < 1.99f) {
      return;
    }
    for (j = 0U; j < 4U; ++j) {
      if (fabsf(zero500.offset[j] - stand_off[j]) > 0.004f) {
        ready = 0U;
        break;
      }
    }
    if (!ready) return;
    policy_inference_enabled = 1U;
    policy_autostart_state = 2U;
    return;
  }

  if (policy_autostart_state == 2U) {
    PolicyFrameInput imu_chk;
    DM_MotorState sw[2];
    uint8_t upright_ok, fallen_ok;
    if (policy_zero_pose_state == 255U) {
      policy_autostart_state = 99U;
      return;
    }
    if (!control500_latched_valid) return;
    if (PolicyObservation_ReadIMU(&imu_chk) != HAL_OK) return;

    upright_ok = (imu_chk.gravity[2] <= -0.97f);
    fallen_ok  = (policy_recover_enable && policy_recover_autostart_fallen &&
                  imu_chk.gravity[2] > -0.90630779f);
    if (!upright_ok && !fallen_ok) return;

    if (DM_MotorGetState(MOTOR_LEFT_WHEEL, &sw[0]) != HAL_OK || !sw[0].valid ||
        sw[0].error != 0U || fabsf(sw[0].velocity_rad_s) >= 0.15f) return;
    if (DM_MotorGetState(MOTOR_RIGHT_WHEEL, &sw[1]) != HAL_OK || !sw[1].valid ||
        sw[1].error != 0U || fabsf(sw[1].velocity_rad_s) >= 0.15f) return;

    if (fallen_ok) {
      policy_active_mode = 1U;
      policy_recover_elapsed_s = 0.0f;
      policy_recover_phase = 2U;
      policy_recover_count++;
    } else {
      policy_active_mode = 0U;
    }
    policy_six_request = 5U; /* 启动 60 s 连续控制（NORMAL 1.0 Nm 额定 / RECOVER 1.8 Nm 爆发） */
    policy_autostart_state = 3U;
  }
}

/* ============================================================================
 * 模块 E：四髋 500 Hz 归零、保持与 MIT 执行 (StepPolicyZero500)
 *   - phase 1: 离线正运动学 (FK) 校验 1001 点插值路径
 *   - phase 2: 使能 4 髋电机并等待回执
 *   - phase 3: 0.4 s 刚度缓升 -> 4.0 s 平滑插值至零位 -> 保持并接收策略目标
 *   - phase 4: 故障/结束时循环失能 4 髋直至全部确认失能
 * ============================================================================ */

static uint8_t Zero500OwnsHips(void)
{
  return (zero500.phase == 2U || zero500.phase == 3U) ? 1U : 0U;
}

static void Zero500Fail(uint32_t error, uint32_t now)
{
  policy_handoff_request = 0U;
  if (policy_handoff_state == 1U || policy_handoff_state == 2U || policy_handoff_state == 3U) {
    policy_handoff_state = 255U;
    policy_handoff_error = 100U + error;
  }
  policy_zero_pose_error = error;
  zero500.phase = 4U;
  zero500.since_ms = now;
  zero500.cleanup_ms = now - 20U;
  policy_zero_pose_state = 6U;
  policy_inference_enabled = 0U;
  policy_zero_pose_disabled_mask = 0U;
  zero500_errors++;
}

/** 校验 NORMAL 模式下实际髋关节角度是否位于机械安全限位内 */
static uint8_t ActualNormalJointValid(uint32_t j, float raw, float zero)
{
  float q  = (j < 2U ? -1.0f : 1.0f) * (raw - zero);
  float lo = (j % 2U ? -28.0f : -19.0f) * 0.01745329252f - 0.1f;
  float hi = (j % 2U ?  20.0f :  33.0f) * 0.01745329252f + 0.1f;
  return (q >= lo && q <= hi) ? 1U : 0U;
}

static void StepPolicyZero500(void)
{
  static const uint8_t ids[4] = {
    MOTOR_LEFT_HIP_1, MOTOR_LEFT_HIP_2, MOTOR_RIGHT_HIP_1, MOTOR_RIGHT_HIP_2
  };
  static PolicyFrameInput check;
  static float holdbuf[28];
  PolicyExecutionMIT normal_hip;
  DM_MotorState s[4], wheel;
  uint32_t now = HAL_GetTick(), j, n;

  if (policy_handoff_request && !(zero500.phase == 3U && policy_zero_pose_state == 5U)) {
    policy_handoff_request = 0U;
    policy_handoff_state = 255U;
    policy_handoff_error = 3U;
  }

  /* 1. 空闲态接收归零启动请求（支持 ±95 deg / ±1.66 rad 自然蹲姿上电） */
  if (!zero500.phase) {
    if (policy_zero_pose_request != 1U) {
      return;
    }
    policy_execution_normal = 0U;
    policy_normal_reset_request = 0U;
    policy_normal_reset_pending = 0U;
    policy_normal_ready_generation = 0U;
    policy_zero_pose_request = 0U;
    policy_zero_pose_abort = 0U;
    policy_inference_enabled = 0U;
    policy_zero_pose_error = 0U;
    policy_zero_pose_state = 1U;
    policy_zero_pose_disabled_mask = 0U;
    policy_zero_pose_sent_count = 0U;
    policy_zero_hold_seq = 0U;
    policy_zero_hold_elapsed_ms = 0U;
    policy_zero_torque_limit_count = 0U;
    policy_zero_guard_joint = 0U;
    policy_zero_guard_bits = 0U;
    memset((void *)policy_zero_guard_values, 0, sizeof(policy_zero_guard_values));
    memset((void *)policy_zero_peak_estimate, 0, sizeof(policy_zero_peak_estimate));
    memset((void *)policy_zero_pose_peak_torque, 0, sizeof(policy_zero_pose_peak_torque));
    memset(&zero500, 0, sizeof(zero500));
    memset(&check, 0, sizeof(check));

    zero500.phase = 1U;
    zero500.since_ms = now;
    zero500.kp = 30.0f;
    zero500.kd = 1.5f;

    for (j = 0U; j < 4U; j++) {
      if (DM_MotorGetState(ids[j], &s[j]) != HAL_OK || !s[j].valid || s[j].error != 0U ||
          now - s[j].last_rx_ms > 30U || fabsf(s[j].velocity_rad_s) >= 0.1f) {
        Zero500Fail(4U, now);
        return;
      }
      zero500.start[j] = s[j].position_rad;
      policy_zero_pose_before[j] = s[j].position_rad;
      if (PolicyObservation_HipTargetToMotor((PolicyHipIndex)j, 0.0f, &zero500.target[j]) != HAL_OK ||
          fabsf(zero500.target[j] - zero500.start[j]) >= 1.66f) {
        Zero500Fail(5U, now);
        return;
      }
      policy_zero_pose_target[j] = zero500.target[j];
    }
    if (PolicyObservation_ReadHips(&zero500.initial) != HAL_OK) {
      Zero500Fail(6U, now);
      return;
    }
  }

  zero500_cycles++;
  if (zero500.phase != 4U && policy_zero_pose_abort) {
    Zero500Fail(9U, now);
  }

  /* 2. 阶段 4：循环失能 4 髋并确认状态回执 */
  if (zero500.phase == 4U) {
    if (now - zero500.cleanup_ms >= 20U) {
      zero500.cleanup_ms = now;
      for (j = 0U; j < 4U; j++) {
        (void)DM_MotorDisable(ids[j]);
      }
    }
    policy_zero_pose_disabled_mask = 0U;
    for (j = 0U; j < 4U; j++) {
      if (DM_MotorGetState(ids[j], &s[j]) == HAL_OK && s[j].valid && s[j].error == 0U &&
          now - s[j].last_rx_ms <= 30U && (int32_t)(s[j].last_rx_ms - zero500.since_ms) >= 0) {
        policy_zero_pose_disabled_mask |= (1UL << j);
      }
    }
    if (policy_zero_pose_disabled_mask == 15U || now - zero500.since_ms >= 1000U) {
      if (policy_zero_pose_disabled_mask != 15U) {
        policy_zero_pose_error = 16U;
      }
      policy_zero_hold_enable = 0U;
      policy_zero_pose_state = policy_zero_pose_error ? 255U : 100U;
      zero500.phase = 0U;
    }
    return;
  }

  /* 3. 校验双轮通信与状态合法（归零阶段双轮必须保持失能） */
  for (j = 0U; j < 2U; j++) {
    uint8_t id = j ? MOTOR_RIGHT_WHEEL : MOTOR_LEFT_WHEEL;
    if (DM_MotorGetState(id, &wheel) != HAL_OK || !wheel.valid ||
        (PolicySixOwnsWheels() ? (wheel.error > 1U) : (wheel.error != 0U)) ||
        now - wheel.last_rx_ms > 30U) {
      (void)DM_MotorDisable(MOTOR_LEFT_WHEEL);
      (void)DM_MotorDisable(MOTOR_RIGHT_WHEEL);
      Zero500Fail(19U, now);
      return;
    }
  }

  /* 4. 阶段 1：分拍完成 1001 点 FK 路径可行性校验（每 2 ms 校验 20 点防止阻塞） */
  if (zero500.phase == 1U) {
    for (n = 0U; n < 20U && zero500.path_n <= 1000U; n++, zero500.path_n++) {
      float u = (float)zero500.path_n / 1000.0f;
      for (j = 0U; j < 4U; j++) {
        check.hips.position_rad[j] = zero500.initial.position_rad[j] * (1.0f - u);
      }
      if (PolicyObservation_ComputeWheelCenters(&check) != HAL_OK) {
        Zero500Fail(7U, now);
        return;
      }
    }
    if (zero500.path_n <= 1000U) return;

    for (j = 0U; j < 4U; j++) {
      if (DM_MotorGetState(ids[j], &s[j]) != HAL_OK || !s[j].valid || s[j].error != 0U ||
          now - s[j].last_rx_ms > 30U ||
          fabsf(s[j].position_rad - zero500.start[j]) >= 0.01f ||
          fabsf(s[j].velocity_rad_s) >= 0.1f) {
        Zero500Fail(4U, now);
        return;
      }
      zero500.enable_rx[j] = s[j].rx_count;
    }
    zero500.phase = 2U;
    zero500.since_ms = now;
    for (j = 0U; j < 4U; j++) {
      if (DM_MotorEnable(ids[j]) != HAL_OK) {
        Zero500Fail(8U, now);
        return;
      }
    }
    return;
  }

  /* 5. 阶段 2：等待四髋全部使能回执 */
  if (zero500.phase == 2U) {
    uint32_t enabled = 0U;
    for (j = 0U; j < 4U; j++) {
      if (DM_MotorGetState(ids[j], &s[j]) != HAL_OK || !s[j].valid ||
          now - s[j].last_rx_ms > 30U || s[j].error > 1U) {
        Zero500Fail(8U, now);
        return;
      }
      if (s[j].error == 1U && s[j].rx_count != zero500.enable_rx[j]) {
        enabled++;
      }
      if (DM_MotorSendMIT(ids[j], zero500.start[j], 0.0f, 0.0f, 0.0f, 0.0f) != HAL_OK) {
        Zero500Fail(8U, now);
        return;
      }
    }
    if (enabled == 4U) {
      zero500.phase = 3U;
      zero500.run_ms = now;
      policy_zero_pose_state = 2U;
    } else if (now - zero500.since_ms >= 500U) {
      Zero500Fail(8U, now);
    }
    return;
  }

  /* 6. 阶段 3：归零插值 -> 零位保持 -> 接收策略目标并执行 MIT 闭环 */
  if (zero500.phase == 3U) {
    const uint32_t t_ramp_ms   = 200U;
    const uint32_t t_move_s_ms = 250U;
    const uint32_t t_move_e_ms = 1450U;
    const uint32_t t_hold_ms   = 1650U;
    uint32_t elapsed = now - zero500.run_ms;
    float u = (elapsed < t_move_s_ms) ? 0.0f :
              ((elapsed < t_move_e_ms) ? (float)(elapsed - t_move_s_ms) / (float)(t_move_e_ms - t_move_s_ms) : 1.0f);
    float ramp = (elapsed < t_ramp_ms) ? (float)(elapsed + 2U) / (float)t_ramp_ms : 1.0f;
    float kp = 30.0f * ramp;
    float kd = 1.5f * ramp;
    float ref[4], command_kp[4], command_kd[4], command_tff[4];

    if (elapsed >= t_hold_ms) {
      float kr = policy_zero_hold_gains_request[0];
      float dr = policy_zero_hold_gains_request[1];
      float requested[4];
      if (!policy_zero_hold_enable) { Zero500Fail(0U, now); return; }
      if (!(kr >= 10.0f && kr <= 50.0f && dr >= 0.5f && dr <= 2.0f)) { Zero500Fail(17U, now); return; }

      /* 刚度斜坡逼近目标 Kp/Kd（0.40 s 完成 30->50） */
      if (zero500.kp < kr) { zero500.kp += 0.10f; if (zero500.kp > kr) zero500.kp = kr; }
      else if (zero500.kp > kr) { zero500.kp -= 0.10f; if (zero500.kp < kr) zero500.kp = kr; }
      if (zero500.kd < dr) { zero500.kd += 0.0025f; if (zero500.kd > dr) zero500.kd = dr; }
      else if (zero500.kd > dr) { zero500.kd -= 0.0025f; if (zero500.kd < dr) zero500.kd = dr; }
      kp = zero500.kp;
      kd = zero500.kd;

      for (j = 0U; j < 4U; j++) {
        requested[j] = policy_zero_hold_offset_request[j];
      }
      StepPolicyHandoff(requested, zero500.offset);

      for (j = 0U; j < 4U; j++) {
        float r = requested[j];
        uint8_t in_jump_lim = (policy_active_mode != 0U || policy_jump_land_ticks > 0U || policy_cmd_height_m > 0.185f ||
                               rc_mode_select == 2U || fabsf(policy_roll_slewed) > 0.01f || fabsf(policy_stagger_slewed) > 0.01f) ? 1U : 0U;
        float lim_lo = (policy_active_mode == 4U) ? -2.05f : ((policy_active_mode == 2U && policy_jump_stair_active) ? -1.02f : (in_jump_lim ? -0.72f : (policy_trial_ground ? -0.55f : -0.30f)));
        float lim_hi = (policy_active_mode == 4U) ?  2.05f : (in_jump_lim ?  1.00f : (policy_trial_ground ?  0.62f :  0.30f));
        if (!(r >= lim_lo && r <= lim_hi)) { Zero500Fail(17U, now); return; }

        if (policy_trial_ground && (policy_handoff_state == 1U || policy_handoff_state == 2U)) {
          zero500.offset[j] = r;
        } else {
          float step = 0.003f;
          if (zero500.offset[j] < r) { zero500.offset[j] += step; if (zero500.offset[j] > r) zero500.offset[j] = r; }
          else if (zero500.offset[j] > r) { zero500.offset[j] -= step; if (zero500.offset[j] < r) zero500.offset[j] = r; }
        }
        check.hips.position_rad[j] = zero500.offset[j];
        policy_handoff_values[8U + j] = zero500.offset[j];
      }
      if (policy_active_mode != 4U && PolicyObservation_ComputeWheelCenters(&check) != HAL_OK) { Zero500Fail(18U, now); return; }
    }

    policy_zero_pose_state = (elapsed < t_move_s_ms) ? 2U : ((elapsed < t_move_e_ms) ? 3U : ((elapsed < t_hold_ms) ? 4U : 5U));
    if (PolicyObservation_ReadHips(&check.hips) != HAL_OK ||
        (policy_active_mode != 4U && PolicyObservation_ComputeWheelCenters(&check) != HAL_OK)) {
      Zero500Fail(11U, now);
      return;
    }

    /* 下发前逐关节执行安全校核（力矩、跟踪误差、行程、转速） */
    for (j = 0U; j < 4U; j++) {
      float effort, tracking, excursion, travel, predicted, tracking_limit = 0.25f;
      uint8_t in_jump_window = (elapsed < t_hold_ms || policy_active_mode != 0U || policy_jump_land_ticks > 0U || policy_climb_stand_ticks > 70U ||
                                policy_cmd_height_m > 0.185f ||
                                rc_mode_select == 2U || fabsf(policy_roll_slewed) > 0.01f || fabsf(policy_stagger_slewed) > 0.01f) ? 1U : 0U;
      float effort_guard = in_jump_window ? 8.2f : ((policy_active_mode == 1U) ? 4.5f : 3.8f);
      float speed_limit = in_jump_window ? 25.0f : ((policy_trial_ground && policy_execution_normal)
                          ? policy_normal_hip_speed_limit : 3.0f);
      float extra_travel = (policy_active_mode == 4U) ? 2.5f : (in_jump_window ? 1.2f : ((elapsed >= t_hold_ms) ? (policy_trial_ground ? 0.6f : 0.30f) : 0.0f));

      ref[j] = zero500.start[j] + u * (zero500.target[j] - zero500.start[j]);
      if (elapsed >= t_hold_ms &&
          PolicyObservation_HipTargetToMotor((PolicyHipIndex)j, zero500.offset[j], &ref[j]) != HAL_OK) {
        Zero500Fail(18U, now);
        return;
      }
      if (DM_MotorGetState(ids[j], &s[j]) != HAL_OK || !s[j].valid ||
          s[j].error != 1U || now - s[j].last_rx_ms > 30U) {
        Zero500Fail(12U, now);
        return;
      }

      effort = fabsf(s[j].torque_nm);
      if (policy_execution_normal && !in_jump_window) {
        if (!PolicyExecution_HipMIT(ref[j], s[j].position_rad, s[j].velocity_rad_s, &normal_hip)) {
          Zero500Fail(20U, now);
          return;
        }
        ref[j] = normal_hip.position;
        tracking_limit = PolicyExecution_HipTrackingLimit(s[j].velocity_rad_s);
      }

      tracking  = fabsf(s[j].position_rad - ref[j]);
      excursion = fabsf(s[j].position_rad - zero500.start[j]);
      travel    = fabsf(zero500.target[j] - zero500.start[j]);
      if (effort > policy_zero_pose_peak_torque[j]) {
        policy_zero_pose_peak_torque[j] = effort;
      }

      {
        static uint8_t effort_over_ticks[4] = {0U, 0U, 0U, 0U};
        uint8_t ok_effort;
        if (in_jump_window) {
          if (effort >= 10.0f) {
            ok_effort = 0U; /* >=10 Nm 极端异常依然单帧瞬断 */
          } else if (effort >= effort_guard) {
            if (effort_over_ticks[j] < 255U) effort_over_ticks[j]++;
            ok_effort = (effort_over_ticks[j] < 5U) ? 1U : 0U; /* 容忍 <=8ms (4帧) 换向电流过冲，持续 >=10ms 立刻保护 */
          } else {
            effort_over_ticks[j] = 0U;
            ok_effort = 1U;
          }
        } else {
          effort_over_ticks[j] = 0U;
          ok_effort = (effort < effort_guard);
        }
        uint8_t ok_track  = in_jump_window ? 1U : ((tracking < tracking_limit) &&
                            (!policy_execution_normal || ActualNormalJointValid(j, s[j].position_rad, zero500.target[j])));
        uint8_t ok_excur  = (excursion < travel + extra_travel + 0.1f);
        uint8_t ok_speed  = (fabsf(s[j].velocity_rad_s) < speed_limit);
        if (!(ok_effort && ok_track && ok_excur && ok_speed)) {
          policy_zero_guard_joint = j + 1U;
          policy_zero_guard_tick = elapsed;
          policy_zero_guard_tracking_limit = tracking_limit;
          policy_zero_guard_bits = (!ok_effort ? 1U : 0U) | (!ok_track ? 2U : 0U) |
                                   (!ok_excur ? 4U : 0U) | (!ok_speed ? 8U : 0U);
          policy_zero_guard_values[0] = ref[j];
          policy_zero_guard_values[1] = s[j].position_rad;
          policy_zero_guard_values[2] = s[j].torque_nm;
          policy_zero_guard_values[3] = tracking;
          policy_zero_guard_values[4] = excursion;
          Zero500Fail(13U, now);
          return;
        }
      }

      command_kp[j] = kp;
      command_kd[j] = kd;
      command_tff[j] = 0.0f;
      predicted = fabsf(kp * (ref[j] - s[j].position_rad) - kd * s[j].velocity_rad_s);
      if (policy_execution_normal) {
        float j_lim = PolicyExecution_Clamp(policy_jump_burst_nm, 2.5f, 6.8f);
        if (policy_active_mode == 4U && policy_climb_phase == 1U) {
          /* CLIMB_UP Phase 1: 零刚度轻阻尼前馈后摆 (kp=0, kd=0.08, tff=0.75 Nm)，柔和顺势后翻且绝不超速掀翻机身 */
          float ff_nm = PolicyExecution_Clamp(policy_climb_ff_nm, 0.0f, 2.5f);
          command_kp[j] = 0.0f;
          command_kd[j] = 0.08f;
          command_tff[j] = -(float)MotorDirection_GetSign(ids[j]) * ff_nm;
          predicted = ff_nm + fabsf(command_kd[j] * s[j].velocity_rad_s);
        } else if (policy_active_mode == 4U && policy_climb_phase == 2U) {
          /* CLIMB_UP Phase 2: 平顺后提至 -110° (kp=16, kd=1.0, 软限幅 5.0 Nm)，腿已由 Phase 1 顺势抬离地面 */
          command_kp[j] = 16.0f;
          command_kd[j] = 1.0f;
          command_tff[j] = 0.0f;
          predicted = fabsf(command_kp[j] * (ref[j] - s[j].position_rad) - command_kd[j] * s[j].velocity_rad_s);
          if (predicted > 5.0f) {
            float sc = 5.0f / predicted;
            command_kp[j] *= sc;
            command_kd[j] *= sc;
            predicted = 5.0f;
          }
        } else if (policy_active_mode == 2U && policy_jump_stair_active) {
          /* V7.0 实机 4.20kg 跳台阶冠军策略 (model_175.pt): 全程 Kp=95, Kd=2.2, 比例限幅 6.8 Nm (杜绝方波 tff 电流过冲) */
          command_kp[j] = 95.0f;
          command_kd[j] = 2.2f;
          command_tff[j] = 0.0f;
          predicted = fabsf(command_kp[j] * (ref[j] - s[j].position_rad) - command_kd[j] * s[j].velocity_rad_s);
          if (predicted > j_lim) {
            float sc = j_lim / predicted;
            command_kp[j] *= sc;
            command_kd[j] *= sc;
            predicted = j_lim;
          }
        } else if (policy_active_mode == 2U && policy_jump_phase == 1U) {
          /* 原地跳 Phase 1: 严格还原 wlr_jump_head.h 训练参数 (Kp=80, Kd=2.0, 比例限幅 5.5 Nm，杜绝 6.8 Nm 方波过冲导致落地栽头) */
          float stand_lim = (j_lim < 5.5f) ? j_lim : 5.5f;
          command_kp[j] = 80.0f;
          command_kd[j] = 2.0f;
          command_tff[j] = 0.0f;
          predicted = fabsf(command_kp[j] * (ref[j] - s[j].position_rad) - command_kd[j] * s[j].velocity_rad_s);
          if (predicted > stand_lim) {
            float sc = stand_lim / predicted;
            command_kp[j] *= sc;
            command_kd[j] *= sc;
            predicted = stand_lim;
          }
        } else if (policy_jump_land_ticks > 10U) {
          float land_lim = (j_lim < 3.5f) ? j_lim : 3.5f;
          command_kp[j] = POLICY_NORMAL_HIP_KP;
          command_kd[j] = 2.5f;
          predicted = fabsf(command_kp[j] * (ref[j] - s[j].position_rad) - command_kd[j] * s[j].velocity_rad_s);
          if (predicted > land_lim) {
            float sc = land_lim / predicted;
            command_kp[j] *= sc;
            command_kd[j] *= sc;
            predicted = land_lim;
          }
        } else if (in_jump_window) {
          uint8_t stair_air = (policy_active_mode == 2U && policy_jump_stair_active && policy_jump_phase == 2U) ? 1U : 0U;
          float air_cap = (policy_active_mode == 4U || stair_air) ? 6.0f
                        : ((policy_active_mode == 2U && policy_jump_phase == 3U) ? 5.0f : 4.5f);
          float air_lim = (j_lim < air_cap) ? j_lim : air_cap;
          command_kp[j] = stair_air ? 72.0f
                        : ((policy_active_mode == 4U) ? 60.0f
                        : ((policy_active_mode == 2U && policy_jump_phase == 3U) ? 55.0f : POLICY_NORMAL_HIP_KP));
          command_kd[j] = stair_air ? 2.0f
                        : ((policy_active_mode == 4U) ? 2.5f
                        : ((policy_active_mode == 2U && policy_jump_phase == 3U) ? 4.0f  : POLICY_NORMAL_HIP_KD));
          predicted = fabsf(command_kp[j] * (ref[j] - s[j].position_rad) - command_kd[j] * s[j].velocity_rad_s);
          if (predicted > air_lim) {
            float sc = air_lim / predicted;
            command_kp[j] *= sc;
            command_kd[j] *= sc;
            predicted = air_lim;
          }
        } else {
          command_kp[j] = POLICY_NORMAL_HIP_KP;
          command_kd[j] = POLICY_NORMAL_HIP_KD;
          if (normal_hip.torque_saturated) {
            policy_zero_torque_limit_count++;
          }
          predicted = fabsf(normal_hip.predicted_torque);
        }
      } else {
        float startup_lim = (elapsed < t_hold_ms) ? 4.5f : 2.9f;
        if (predicted > startup_lim) {
          float scale = startup_lim / predicted;
          command_kp[j] *= scale;
          command_kd[j] *= scale;
          predicted = startup_lim;
          policy_zero_torque_limit_count++;
        }
      }
      if (predicted > policy_zero_peak_estimate[j]) {
        policy_zero_peak_estimate[j] = predicted;
      }
    }

    if (policy_active_mode == 2U && policy_jump_stair_active) {
      for (j = 0U; j < 2U; ++j) {
        float gap = FlatHipGapDeg(s[j].position_rad - zero500.target[j],
                                  s[j+2U].position_rad - zero500.target[j+2U]);
        if (policy_jump_phase == 1U && gap > flat_hip_gap_deg[j]) flat_hip_gap_deg[j] = gap;
        if (gap > flat_hip_gap_deg[j+2U]) flat_hip_gap_deg[j+2U] = gap;
      }
    }

    /* 发送 4 髋 MIT 指令并更新保持快照 */
    for (j = 0U; j < 4U; j++) {
      if (DM_MotorSendMIT(ids[j], ref[j], 0.0f, command_kp[j], command_kd[j], command_tff[j]) != HAL_OK) {
        Zero500Fail(14U, now);
        return;
      }
      if (policy_execution_normal) {
        policy_normal_applied_hip[j] = (j < 2U ? -1.0f : 1.0f) * (ref[j] - zero500.target[j]);
        policy_handoff_values[8U + j] = policy_normal_applied_hip[j];
      }
      policy_zero_pose_sent_count++;
      zero500_commands++;
      if (policy_handoff_state == 1U || policy_handoff_state == 2U || policy_handoff_state == 3U) {
        policy_handoff_dispatch_count++;
      }
      holdbuf[j] = s[j].position_rad;
      holdbuf[4U + j] = s[j].velocity_rad_s;
      holdbuf[8U + j] = s[j].torque_nm;
      if (elapsed >= 22000U) {
        policy_zero_pose_held[j] = s[j].position_rad;
      }
    }

    if (elapsed >= t_hold_ms) {
      if (!zero500.hold_ms) {
        zero500.hold_ms = now;
      }
      holdbuf[21] = (PolicyObservation_ReadIMU(&check) == HAL_OK) ? 1.0f : 0.0f;
      for (j = 0U; j < 3U; j++) {
        holdbuf[12U + j] = check.gravity[j];
        holdbuf[15U + j] = check.wheel_center_m[0][j];
        holdbuf[18U + j] = check.wheel_center_m[1][j];
      }
      holdbuf[22] = zero500.kp;
      holdbuf[23] = zero500.kd;
      for (j = 0U; j < 4U; j++) {
        holdbuf[24U + j] = zero500.offset[j];
      }
      policy_zero_hold_seq++;
      memcpy((void *)policy_zero_hold_snapshot, holdbuf, sizeof(holdbuf));
      policy_zero_hold_elapsed_ms = now - zero500.hold_ms;
      policy_zero_hold_seq++;
    }
  }
}

/* ============================================================================
 * 模块 F：100 Hz 神经网络推理与外环控制 (StepPolicy100Inline)
 * ============================================================================ */

static void ResetPolicyObservationStream(void)
{
  PolicyObservation_ResetFrame(&policy_frame_state);
  policy_history_initialized = 0U;
  policy_observation_valid = 0U;
  policy_action_valid = 0U;
  policy_target_valid = 0U;
  memset(obs, 0, sizeof(obs));
  memset(policy_frame35, 0, sizeof(policy_frame35));
  memset(policy_previous_action, 0, sizeof(policy_previous_action));
}

static void HandleNormalActivationReset(void)
{
  if (policy_normal_reset_request) {
    ResetPolicyObservationStream();
    policy_pos_hold_x_m = 0.0f;
    policy_pos_hold_int_ms = 0.0f;
    policy_pos_hold_v_lpf = 0.0f;
    policy_pos_hold_vx_out = 0.0f;
    policy_pos_hold_nx1 = 0.0f;
    policy_pos_hold_nx2 = 0.0f;
    policy_pos_hold_ny1 = 0.0f;
    policy_pos_hold_ny2 = 0.0f;
    policy_pos_hold_yaw_rad = 0.0f;
    policy_pos_hold_wz_out = 0.0f;
    policy_normal_ready_generation = 0U;
    policy_normal_reset_pending = 1U;
    policy_normal_reset_request = 0U;
  }
}

static void AcknowledgeNormalFirstTarget(void)
{
  if (policy_normal_reset_pending && policy_target_latch.valid) {
    __DMB();
    policy_normal_ready_generation = policy_target_latch.generation;
    policy_normal_reset_pending = 0U;
    policy_normal_reset_count++;
  }
}

/**
  * @brief  初始化 X-CUBE-AI 四模式策略网络（权重位于 Flash）
  */
static void InitPolicyInline(void)
{
  const ai_handle activations[] = {AI_HANDLE_PTR(policy_activations)};
  ai_error error;

  error = ai_fourmoder_create_and_init(&policy_network, activations, NULL);
  policy_error = error;
  if (error.type != AI_ERROR_NONE) {
    policy_error_count++;
    policy_ready = 0U;
    return;
  }

  policy_ai_input  = ai_fourmoder_inputs_get(policy_network, NULL);
  policy_ai_output = ai_fourmoder_outputs_get(policy_network, NULL);
  if (policy_ai_input == NULL || policy_ai_output == NULL ||
      policy_ai_input[0].data == NULL || policy_ai_output[0].data == NULL) {
    policy_error = ai_fourmoder_get_error(policy_network);
    policy_error_count++;
    policy_network = ai_fourmoder_destroy(policy_network);
    policy_ready = 0U;
    return;
  }
  policy_ready = 1U;
}

/**
  * @brief  100 Hz 策略推理主流程：
  *         观测快照 -> 外环定点/航向 PID + 8.8 Hz 陷波 -> 拼接 186 维观测 ->
  *         神经网络前向 -> 动作限幅/质心偏置/起身仰刹增强 -> 发布目标锁存
  */
static void StepPolicy100Inline(void)
{
  uint32_t primask;
  float vx, wz, height;

  if (!policy_ready) {
    policy_observation_pending_count++;
    return;
  }

  policy_action_valid = 0U;
  policy_target_valid = 0U;
  policy_observation_valid = 0U;
  policy_fk_valid = 0U;
  HandleNormalActivationReset();

  /* 1. 关中断一次性采集 IMU、四髋、双轮及用户指令缓存 */
  primask = __get_PRIMASK();
  __disable_irq();
  policy_hips_valid   = (PolicyObservation_ReadHips(&policy_frame_input.hips) == HAL_OK);
  policy_wheels_valid = (PolicyObservation_ReadWheels(&policy_frame_input.wheels) == HAL_OK);
  policy_imu_valid    = (PolicyObservation_ReadIMU(&policy_frame_input) == HAL_OK);
  vx = policy_cmd_vx_m_s;
  wz = policy_cmd_wz_rad_s;
  height = policy_cmd_height_m;
  __set_PRIMASK(primask);

  policy_motors_valid = (policy_hips_valid && policy_wheels_valid);
  if (policy_motors_valid) policy_motor_update_count++;
  else policy_motor_error_count++;
  if (policy_imu_valid) policy_imu_update_count++;
  else policy_imu_error_count++;

  /* 处理 SWD 手动触发 RECOVER 请求 */
  if (policy_recover_request == 1U) {
    policy_recover_request = 0U;
    policy_active_mode = 1U;
    policy_recover_elapsed_s = 0.0f;
    policy_recover_phase = 2U;
    policy_jump_crouch_ticks = 0U;
    policy_jump_phase = 0U;
    policy_recover_count++;
  }
  /* 处理自动定距跳台阶 4 阶段状态机 (CH9=2000 + CH7=JUMP + CH8)：
   *   Stage 1 (SEEK)  : 16.1 cm 轻缓前滚触碰台阶 -> 轮式里程计归零 x_odom = 0.00 m
   *   Stage 2 (BACKUP): 里程计闭环退至台前 -0.55 m
   *   Stage 3 (SETTLE): 原地刹稳回正 0.25 s
   *   Stage 4 (RUNUP) : 边加速前冲边预蹲至 12.2 cm -> 到达台前 -0.22 m 精确触发满收腿起跳上台 */
  if (policy_stair_jump_stage >= 1U && policy_stair_jump_stage <= 4U) {
    if (policy_six_state != 2U || policy_active_mode != 0U || !policy_imu_valid || !policy_motors_valid) {
      policy_stair_abort = 1U;
      vx = policy_cmd_vx_m_s = policy_vx_cmd_slewed = 0.0f;
      policy_stair_jump_stage = 0U;
      policy_stair_jump_ticks = 0U;
    } else {
      static float sj_seek_v_peak = 0.0f;
      static float sj_v_lpf = 0.0f;
      static uint8_t sj_stall_ticks = 0U;
      static uint8_t sj_calm_ticks = 0U;
      static const uint8_t sj_hids[4] = {
        MOTOR_LEFT_HIP_1, MOTOR_LEFT_HIP_2, MOTOR_RIGHT_HIP_1, MOTOR_RIGHT_HIP_2
      };
      /* 实机 IMU(+X) 与轮速正方向相对 MuJoCo(+X=白护板车头) 旋转了 180°：
       * 朝白护板车头前进 = vx < 0，且策略轮速 0.5*(+wl_pol - wr_pol) > 0 */
      float w_fwd_nose = 0.5f * (policy_frame_input.wheels.velocity_rad_s[0] -
                                 policy_frame_input.wheels.velocity_rad_s[1]);
      float v_fwd_nose = w_fwd_nose * 0.04f; /* 朝白护板车头前进的轮速 [m/s]，正值=迎向台阶 */
      float htau = 0.0f;
      float ax_pk = imu_lin_ax_win_peak;
      uint32_t si;
      for (si = 0U; si < 4U; ++si) {
        DM_MotorState hs;
        if (DM_MotorGetState(sj_hids[si], &hs) == HAL_OK && hs.valid) {
          htau += fabsf(hs.torque_nm);
        }
      }
      sj_v_lpf = 0.80f * sj_v_lpf + 0.20f * v_fwd_nose;
      policy_stair_jump_odom_m += v_fwd_nose * 0.01f;
      policy_stair_jump_ticks++;
      wz = 0.0f;
      policy_wz_cmd_slewed = 0.0f;

      if (policy_stair_jump_stage == 1U) {
        /* Stage 1 (APPROACH): 朝白护板车头 (vx = -0.28) 轻触台阶前壁，停顿或撞台即归零里程计进 BACKOFF */
        if (policy_stair_jump_ticks == 1U) {
          sj_seek_v_peak = 0.0f;
          sj_v_lpf = 0.0f;
          sj_stall_ticks = 0U;
          imu_lin_ax_win_peak = 0.0f;
          ax_pk = 0.0f;
        } else {
          imu_lin_ax_win_peak = 0.0f;
        }
        height = 0.155f;
        policy_cmd_height_m = height;
        vx = -0.28f; /* 朝白护板车头轻缓前滚 */
        if (sj_v_lpf > sj_seek_v_peak) sj_seek_v_peak = sj_v_lpf;
        if (policy_stair_jump_ticks >= 20U && sj_seek_v_peak >= 0.12f &&
            (sj_v_lpf < 0.08f || ax_pk >= 4.0f)) {
          sj_stall_ticks++;
        } else {
          sj_stall_ticks = 0U;
        }
        if (sj_stall_ticks >= 5U || (policy_stair_jump_ticks >= 20U && sj_seek_v_peak >= 0.12f && ax_pk >= 4.5f)) {
          policy_stair_jump_odom_m = 0.0f;
          policy_jump_crouch_h_m = height;
          policy_stair_jump_stage = 2U;
          policy_stair_jump_ticks = 0U;
          sj_stall_ticks = 0U;
        } else if (policy_stair_jump_ticks >= 500U) {
          policy_stair_jump_stage = 0U;
          vx = 0.0f;
        }
      } else if (policy_stair_jump_stage == 2U) {
        /* Stage 2 (BACKOFF): 退后 28 cm (-0.28 m，含滑行稳停在 -35 cm) 同时压低至 12.5 cm，留足 20 cm 助跑段 */
        policy_jump_crouch_h_m -= 0.0012f;
        if (policy_jump_crouch_h_m < 0.125f) policy_jump_crouch_h_m = 0.125f;
        height = policy_jump_crouch_h_m;
        policy_cmd_height_m = height;
        vx = 0.30f; /* 远离台阶轻退 */
        if (policy_stair_jump_ticks >= 280U || policy_stair_jump_odom_m <= -0.280f) {
          policy_stair_jump_stage = 3U;
          policy_stair_jump_ticks = 0U;
          sj_calm_ticks = 0U;
        }
      } else if (policy_stair_jump_stage == 3U) {
        /* Stage 3 (SETTLE_PRE): 在 12.5 cm 蹲姿刹稳回正（保留碰台累计里程计以精确补偿刹车滑行） */
        policy_jump_crouch_h_m = 0.125f;
        height = 0.125f;
        policy_cmd_height_m = height;
        vx = 0.0f;
        if (policy_stair_jump_ticks == 1U) {
          sj_calm_ticks = 0U;
          policy_vx_cmd_slewed = 0.0f;
          if (FLAT_RUN_TEST) {
            policy_stair_jump_odom_m = -0.340f;
          }
        }
        if (fabsf(sj_v_lpf) < 0.06f && fabsf(policy_frame_input.gravity[0]) < 0.14f) {
          sj_calm_ticks++;
        } else {
          sj_calm_ticks = 0U;
        }
        if (sj_calm_ticks >= 12U || policy_stair_jump_ticks >= 100U) {
          policy_stair_jump_stage = 4U;
          policy_stair_jump_ticks = 0U;
        }
      } else if (policy_stair_jump_stage == 4U) {
        /* Stage 4 (RUNUP): 12.5 cm 蹲姿全速助跑 (vx=-1.05)，在鼻轮距箱 ~13.5 cm (odom=-0.135，轮心距箱 ~22 cm，x0≈0.13 m) 精确抬头起跳，杜绝刮箱角 */
        height = 0.125f;
        policy_cmd_height_m = height;
        vx = -1.05f;
        if (policy_vx_cmd_slewed > -1.05f) {
          policy_vx_cmd_slewed -= 0.080f;
          if (policy_vx_cmd_slewed < -1.05f) policy_vx_cmd_slewed = -1.05f;
        }
        if (CRSF_IsOnline(HAL_GetTick(), 250U) &&
            ((policy_stair_jump_odom_m >= -0.105f && v_fwd_nose >= 0.28f) ||
             (policy_stair_jump_odom_m >= -0.120f && v_fwd_nose >= 0.36f) ||
             policy_stair_jump_odom_m >= -0.095f ||
             policy_stair_jump_ticks >= 160U)) {
          for (si = 0U; si < 4U; ++si) flat_hip_gap_deg[si] = 0.0f;
          policy_stair_launch_w = w_fwd_nose;
          policy_stair_jump_stage = 5U;
          policy_stair_jump_ticks = 0U;
          policy_jump_stair_active = 1U;
          policy_active_mode = 2U;
          policy_jump_phase = 1U;
          policy_jump_elapsed_s = 0.0f;
          policy_jump_air_seen = 0U;
        }
      }
    }
  }

  /* 处理 CH7=JUMP + CH8 (CH9=1000 原生原地跳) 请求：先平滑预蹲至 0.125 m，等机身角速度稳住再起跳 */
  if (policy_jump_request == 1U) {
    policy_jump_request = 0U;
    if (policy_six_state == 2U && policy_active_mode == 0U && policy_jump_crouch_ticks == 0U) {
      policy_jump_crouch_ticks = 75U;
      policy_jump_crouch_h_m = height;
    }
  }
  if (policy_jump_land_ticks > 0U) {
    policy_jump_land_ticks--;
  }
  if (policy_stairs_land_ticks > 0U) {
    policy_stairs_land_ticks--;
    if (policy_active_mode == 0U) {
      /* STAIRS 触地交接 NORMAL 后 0.45 s 稳姿窗口：直接对齐 JUMP 落地做法，给 NORMAL 最稳的 16.13 cm + vx=0 自行接住刹停 */
      height = POLICY_DEFAULT_HEIGHT_M;
      vx = 0.0f;
      wz = 0.0f;
      policy_cmd_height_m = height;
      policy_vx_cmd_slewed = 0.0f;
      policy_wz_cmd_slewed = 0.0f;
    }
  }
  if (policy_jump_crouch_ticks > 0U && policy_active_mode == 0U) {
    uint8_t level_ok = (policy_imu_valid &&
                        policy_frame_input.gravity[2] < -0.94f &&
                        fabsf(policy_frame_input.gravity[0]) < 0.174f &&
                        fabsf(policy_frame_input.angular_rad_s[1]) < 0.5f) ? 1U : 0U;
    policy_jump_crouch_ticks--;
    policy_jump_crouch_h_m -= 0.0011f;
    if (policy_jump_crouch_h_m < 0.118f) policy_jump_crouch_h_m = 0.118f;
    height = policy_jump_crouch_h_m;
    vx = 0.0f;
    wz = 0.0f;
    policy_vx_cmd_slewed = 0.0f;
    policy_wz_cmd_slewed = 0.0f;
    if (policy_jump_crouch_ticks <= 35U && level_ok) {
      policy_jump_crouch_ticks = 0U;
      policy_active_mode = 2U;
      policy_jump_phase = 1U;
      policy_jump_elapsed_s = 0.0f;
      policy_jump_air_seen = 0U;
    }
  }
  if (policy_active_mode == 0U && policy_climb_stand_ticks > 0U) {
    uint32_t stand_elapsed = (policy_climb_stand_ticks <= 150U) ? (150U - policy_climb_stand_ticks) : 0U;
    float stand_u = PolicyExecution_Clamp((float)stand_elapsed / 35.0f, 0.0f, 1.0f);
    height = 0.130f + stand_u * (POLICY_DEFAULT_HEIGHT_M - 0.130f);
    policy_cmd_height_m = height;
    policy_climb_stand_ticks--;
    if (fabsf(vx) < 0.05f && fabsf(wz) < 0.05f) {
      vx = 0.0f;
      wz = 0.0f;
      policy_vx_cmd_slewed = 0.0f;
      policy_wz_cmd_slewed = 0.0f;
    }
  }
  if (policy_active_mode == 1U || policy_active_mode == 2U) {
    vx = 0.0f;
    wz = 0.0f;
    height = POLICY_DEFAULT_HEIGHT_M;
    policy_vx_cmd_slewed = 0.0f;
    policy_wz_cmd_slewed = 0.0f;
  } else if (policy_six_state == 2U) {
    /* 100 Hz 遥控加减速斜坡 + 过零换向自动刹停保护（先刹稳 0.4 s / 回正再反向加速，杜绝先后再前来回切翻车） */
    static uint8_t vx_rev_pause_ticks = 0U;
    float vx_goal = vx;
    if ((vx > 0.05f && policy_vx_cmd_slewed < -0.05f) ||
        (vx < -0.05f && policy_vx_cmd_slewed > 0.05f)) {
      /* 检测到正反急切：先以 0 为目标减速，过零后触发 0.35 s 刹稳停顿 */
      vx_goal = 0.0f;
      vx_rev_pause_ticks = 35U;
    } else if (vx_rev_pause_ticks > 0U) {
      float abs_gx_chk = fabsf(policy_frame_input.gravity[0]);
      if (fabsf(policy_vx_cmd_slewed) < 0.02f) {
        vx_rev_pause_ticks--;
        if (abs_gx_chk < 0.12f && fabsf(policy_pos_hold_v_lpf) < 0.12f && vx_rev_pause_ticks > 8U) {
          vx_rev_pause_ticks = 8U; /* 车身已回正且车速已刹住则提前放行 */
        }
      }
      vx_goal = 0.0f;
    }
    float dv_max = (fabsf(vx_goal) > fabsf(policy_vx_cmd_slewed)
                    ? PolicyExecution_Clamp(policy_vx_accel_m_s2, 0.5f, 5.0f)
                    : PolicyExecution_Clamp(policy_vx_brake_m_s2, 0.5f, 6.0f)) * POLICY_FRAME_DT_S;
    float dw_max = PolicyExecution_Clamp(policy_wz_slew_rad_s2, 1.0f, 12.0f) * POLICY_FRAME_DT_S;
    policy_vx_cmd_slewed += PolicyExecution_Clamp(vx_goal - policy_vx_cmd_slewed, -dv_max, dv_max);
    policy_wz_cmd_slewed += PolicyExecution_Clamp(wz - policy_wz_cmd_slewed, -dw_max, dw_max);
    vx = policy_vx_cmd_slewed;
    wz = policy_wz_cmd_slewed;
  } else {
    policy_vx_cmd_slewed = 0.0f;
    policy_wz_cmd_slewed = 0.0f;
  }

  /* 2. NORMAL / STAIRS 零速定点保持外环（STAIRS 采用高腿柔和门控：切档清零积分、|pitch|>5° 立即让权、增益减半限幅 +-0.12 m/s） */
  {
    static uint8_t pos_hold_anchored = 1U;
    static uint8_t pos_hold_calm_ticks = 0U;
    static uint8_t pos_hold_brake_ticks = 0U;
    static uint32_t pos_hold_prev_mode = 0U;
    if (policy_active_mode != pos_hold_prev_mode) {
      pos_hold_prev_mode = policy_active_mode;
      pos_hold_anchored = 0U;
      pos_hold_calm_ticks = 0U;
      pos_hold_brake_ticks = 0U;
      policy_pos_hold_x_m = 0.0f;
      policy_pos_hold_int_ms = 0.0f;
      policy_stairs_trim_int_deg = 2.0f;
      policy_stairs_trim_deg = 2.0f;
    }
    if ((policy_active_mode == 0U || (policy_active_mode == 3U && policy_stairs_phase == 0U && height >= 0.235f)) &&
        policy_climb_stand_ticks == 0U &&
        policy_pos_hold_enable && policy_six_state == 2U && policy_wheels_valid) {
      static float prev_pos_hold_h = 0.1613f;
      uint8_t is_tall = (policy_active_mode == 3U || height > 0.195f) ? 1U : 0U;
      uint8_t h_moving = (fabsf(height - prev_pos_hold_h) > 0.00015f) ? 1U : 0U;
      float tall_u = PolicyExecution_Clamp((height - 0.195f) / 0.050f, 0.0f, 1.0f);
      float tall_bias = is_tall ? (PolicyExecution_Clamp(policy_stairs_hover_vx, -0.40f, 0.45f) * tall_u) : 0.0f;
      prev_pos_hold_h = height;
      /* 轮半径 R = 0.04 m；策略定义左轮前进为负、右轮前进为正 */
      float v_fwd = 0.5f * (-policy_frame_input.wheels.velocity_rad_s[0]
                            + policy_frame_input.wheels.velocity_rad_s[1]) * 0.04f;
      float abs_gx = fabsf(policy_frame_input.gravity[0]);
      /* 倾角门控：NORMAL 与 STAIRS 均为 8~14 deg 线性让权给内环救平衡 */
      float tilt_gate = (abs_gx > 0.14f) ? PolicyExecution_Clamp(1.0f - (abs_gx - 0.14f) / 0.10f, 0.0f, 1.0f) : 1.0f;
      float mode_gain = 1.00f;

      /* 8.8 Hz Biquad 陷波器 (fs=100 Hz, f0=8.8 Hz, Q=0.85)，全程保持平滑滤波状态 */
      policy_pos_hold_v_lpf = 0.76398498f * v_fwd - 1.30029400f * policy_pos_hold_nx1
                            + 0.76398498f * policy_pos_hold_nx2
                            + 1.30029400f * policy_pos_hold_ny1 - 0.52796996f * policy_pos_hold_ny2;
      policy_pos_hold_nx2 = policy_pos_hold_nx1;
      policy_pos_hold_nx1 = v_fwd;
      policy_pos_hold_ny2 = policy_pos_hold_ny1;
      policy_pos_hold_ny1 = policy_pos_hold_v_lpf;

      if (fabsf(vx) < 0.005f) {
        float lim = is_tall ? 0.40f : PolicyExecution_Clamp(policy_pos_hold_max_vx, 0.0f, 0.6f);
        float out;

        if (h_moving) {
          /* 腿长升降过程解锚清位置弹簧，保留速度阻尼，防止升降完成后弹簧蓄力震荡 */
          pos_hold_anchored = 0U;
          pos_hold_calm_ticks = 0U;
          pos_hold_brake_ticks = 0U;
          policy_pos_hold_x_m = 0.0f;
        }

        if (fabsf(wz) >= 0.05f) {
          /* 转向期间解锚位置项并减半阻尼，避免旋转时与前后定点外环打架点头 */
          pos_hold_anchored = 0U;
          pos_hold_calm_ticks = 0U;
          pos_hold_brake_ticks = 0U;
          policy_pos_hold_x_m = 0.0f;
          out = (-policy_pos_hold_ki * policy_pos_hold_int_ms
                 - 0.5f * policy_pos_hold_kd * policy_pos_hold_v_lpf) * tilt_gate * mode_gain;
        } else if (!pos_hold_anchored) {
          /* 刹停阶段：松杆柔和减速（kd*1.10 且限幅 ±0.12 m/s），防止满速松手急刹后仰倒走 */
          policy_pos_hold_x_m = 0.0f;
          out = (-(is_tall ? 0.30f : 1.0f) * policy_pos_hold_ki * policy_pos_hold_int_ms
                 - policy_pos_hold_kd * (is_tall ? 1.10f : 1.0f) * policy_pos_hold_v_lpf) * tilt_gate * mode_gain;
          if (is_tall) {
            out = PolicyExecution_Clamp(out, -0.12f, 0.12f);
          }
          if (pos_hold_brake_ticks < 200U) pos_hold_brake_ticks++;
          if (fabsf(policy_pos_hold_v_lpf) < (is_tall ? 0.05f : 0.06f)) {
            if (++pos_hold_calm_ticks >= 15U) {
              pos_hold_anchored = 1U;
              pos_hold_calm_ticks = 0U;
              pos_hold_brake_ticks = 0U;
              policy_pos_hold_x_m = 0.0f;
            }
          } else {
            pos_hold_calm_ticks = 0U;
          }
          if (!pos_hold_anchored && pos_hold_brake_ticks >= (is_tall ? 50U : 80U)) {
            pos_hold_anchored = 1U;
            pos_hold_calm_ticks = 0U;
            pos_hold_brake_ticks = 0U;
            policy_pos_hold_x_m = 0.0f;
          }
        } else {
          /* 锚定阶段：高腿强阻尼位置弹簧 (kp*0.55, ki*0.90, kd*2.20)，既不震荡又能彻底锁死静漂 */
          policy_pos_hold_x_m = PolicyExecution_Clamp(policy_pos_hold_x_m + v_fwd * 0.01f, -0.30f, 0.30f);
          if (policy_pos_hold_ki > 0.001f) {
            float int_lim = is_tall ? 2.00f : 1.00f;
            policy_pos_hold_int_ms = PolicyExecution_Clamp(
                policy_pos_hold_int_ms + policy_pos_hold_x_m * 0.01f * tilt_gate, -int_lim, int_lim);
          } else {
            policy_pos_hold_int_ms = 0.0f;
          }
          out = (-policy_pos_hold_kp * (is_tall ? 0.55f : 1.0f) * policy_pos_hold_x_m
                 - policy_pos_hold_ki * (is_tall ? 0.90f : 1.0f) * policy_pos_hold_int_ms
                 - policy_pos_hold_kd * (is_tall ? 2.20f : 1.0f) * policy_pos_hold_v_lpf) * tilt_gate * mode_gain;
        }
        out = PolicyExecution_Clamp(out, -lim, lim);
        vx = PolicyExecution_Clamp(out + tall_bias, -0.55f, 0.65f);
        policy_pos_hold_vx_out = vx;
      } else {
        /* 行驶态：立即解锚并清零位置误差；高腿叠加 tall_bias 保证前后对称跟手 */
        pos_hold_anchored = 0U;
        pos_hold_calm_ticks = 0U;
        pos_hold_brake_ticks = 0U;
        policy_pos_hold_x_m = 0.0f;
        if (is_tall) {
          policy_pos_hold_int_ms = 0.0f;
          vx = PolicyExecution_Clamp(vx + tall_bias, -1.20f, 0.38f);
        } else {
          vx = PolicyExecution_Clamp(vx, (policy_stair_jump_stage == 4U) ? -1.05f : -0.50f, 0.75f);
        }
        policy_pos_hold_vx_out = vx;
      }
    } else {
      pos_hold_anchored = 1U;
      pos_hold_calm_ticks = 0U;
      pos_hold_brake_ticks = 0U;
      policy_pos_hold_x_m = 0.0f;
      policy_pos_hold_int_ms = 0.0f;
      policy_pos_hold_v_lpf = 0.0f;
      policy_pos_hold_vx_out = 0.0f;
      policy_pos_hold_nx1 = 0.0f;
      policy_pos_hold_nx2 = 0.0f;
      policy_pos_hold_ny1 = 0.0f;
      policy_pos_hold_ny2 = 0.0f;
    }
  }

  /* 3. NORMAL / STAIRS 零转向航向保持外环（松杆后等转向停稳再锚定新朝向，不回弹） */
  {
    static uint8_t yaw_hold_anchored = 1U;
    static uint8_t yaw_hold_calm_ticks = 0U;
    uint8_t yaw_mode_ok = (policy_active_mode == 0U || (policy_active_mode == 3U && policy_stairs_phase == 0U)) ? 1U : 0U;
    if (yaw_mode_ok && policy_pos_hold_enable &&
        policy_six_state == 2U && policy_imu_valid && fabsf(wz) < 0.02f) {
      if (!yaw_hold_anchored) {
        policy_pos_hold_yaw_rad = 0.0f;
        policy_pos_hold_wz_out = 0.0f;
        if (fabsf(policy_frame_input.angular_rad_s[2]) < 0.15f) {
          if (++yaw_hold_calm_ticks >= 15U) {
            yaw_hold_anchored = 1U;
            yaw_hold_calm_ticks = 0U;
          }
        } else {
          yaw_hold_calm_ticks = 0U;
        }
      } else {
        float wout;
        policy_pos_hold_yaw_rad = PolicyExecution_Clamp(
            policy_pos_hold_yaw_rad * 0.9995f + policy_frame_input.angular_rad_s[2] * 0.01f, -0.50f, 0.50f);
        wout = PolicyExecution_Clamp(-policy_pos_hold_yaw_kp * policy_pos_hold_yaw_rad, -0.50f, 0.50f);
        policy_pos_hold_wz_out = wout;
        wz = wout;
      }
    } else {
      if (policy_six_state == 2U && yaw_mode_ok && fabsf(wz) >= 0.02f) {
        yaw_hold_anchored = 0U;
        yaw_hold_calm_ticks = 0U;
      } else {
        yaw_hold_anchored = 1U;
        yaw_hold_calm_ticks = 0U;
      }
      policy_pos_hold_yaw_rad = 0.0f;
      policy_pos_hold_wz_out = 0.0f;
    }
  }

  /* 4. 组装 35 维单帧观测并推入 5 帧历史队列 + 11 维模式条件向量 */
  policy_command_valid = (PolicyObservation_SetNormalCommand(&policy_frame_input, vx, wz, height) == HAL_OK);
  if (policy_hips_valid) {
    policy_fk_valid = (PolicyObservation_ComputeWheelCenters(&policy_frame_input) == HAL_OK);
    if (!policy_fk_valid) policy_fk_error_count++;
  }
  memcpy(policy_frame_input.last_action, policy_previous_action, sizeof(policy_previous_action));

  if (policy_imu_valid && policy_motors_valid && policy_command_valid && policy_fk_valid &&
      PolicyObservation_BuildFrame35(&policy_frame_state, &policy_frame_input, policy_frame35) == HAL_OK &&
      PolicyObservation_PushFrame35(obs, policy_frame35, &policy_history_initialized) == HAL_OK) {
    uint32_t run_mode = policy_active_mode;
    memset(&obs[175], 0, 11U * sizeof(float));
    if (run_mode == 1U) {
      float gz_clamped = PolicyExecution_Clamp(-policy_frame_input.gravity[2], -1.0f, 1.0f);
      float tilt_rad   = acosf(gz_clamped);
      uint32_t phase   = (tilt_rad < 0.25f) ? 3U : 2U;
      float progress   = PolicyExecution_Clamp(policy_recover_elapsed_s / 2.5f, 0.0f, 1.0f);

      obs[176] = 1.0f;                 /* mode = RECOVER */
      obs[175U + 4U + phase] = 1.0f;   /* phase 2 -> obs[181], phase 3 -> obs[182] */
      obs[183] = progress;             /* 恢复进度 [0, 1] */
      obs[185] = 1.0f;                 /* cond[10] = 1.0 */
      policy_recover_tilt_deg = tilt_rad * 57.2957795f;
      policy_recover_phase = phase;

      /* 起身直立判据：倾角 < 8.6 deg 且 |wy| < 1.8 rad/s 连续保持 40 ms -> 交接至 NORMAL 并激活仰刹 */
      if (policy_six_state == 2U) {
        float wy_abs = fabsf(policy_frame_input.angular_rad_s[1]);
        policy_recover_elapsed_s += 0.01f;
        if (tilt_rad < 0.15f && wy_abs < 1.8f && policy_recover_elapsed_s >= 0.25f) {
          policy_recover_stable_ticks++;
          if (policy_recover_stable_ticks >= 4U) {
            policy_active_mode = 0U;
            policy_recover_phase = 0U;
            policy_recover_stable_ticks = 0U;
            policy_recover_brake_ticks = 60U; /* 600 ms 主动仰刹窗口 */
            policy_recover_success_count++;
          }
        } else {
          policy_recover_stable_ticks = 0U;
        }
      }
    } else if (run_mode == 2U) {
      /* JUMP 模式 (6S 锂电池 5.5 Nm 15~18 cm 最高跳 jump_head): phase 1=蹬伸(0..0.16s), phase 2=收腿(0.16..0.34s), phase 3=提前伸腿(0.34..0.45s), 落地交接 NORMAL */
      static const uint8_t jh_ids[4] = {
        MOTOR_LEFT_HIP_1, MOTOR_LEFT_HIP_2, MOTOR_RIGHT_HIP_1, MOTOR_RIGHT_HIP_2
      };
      float hsum = 0.0f;
      uint32_t j_i;
      for (j_i = 0U; j_i < 4U; ++j_i) {
        DM_MotorState hs;
        if (DM_MotorGetState(jh_ids[j_i], &hs) == HAL_OK && hs.valid) {
          hsum += fabsf(hs.torque_nm);
        }
      }
      float thrust_end_s = policy_jump_stair_active ? STAIR_JUMP_THRUST_END_S : JUMP_THRUST_END_S;
      policy_jump_elapsed_s += 0.01f;
      if (policy_jump_elapsed_s < thrust_end_s) {
        policy_jump_phase = 1U;
      } else {
        if (hsum < 1.3f || (policy_jump_stair_active && (imu_accel_norm_lpf < 6.5f || imu_accel_norm_m_s2 < 5.5f))) {
          policy_jump_air_seen = 1U;
        }
        {
          uint8_t stair_landed = (policy_jump_stair_active && policy_jump_air_seen &&
                                  policy_jump_elapsed_s >= 0.33f &&
                                  imu_accel_norm_lpf > 12.5f && imu_accel_norm_m_s2 > 30.0f) ? 1U : 0U;
          float t_min_land = policy_jump_stair_active ? 0.36f : 0.46f;
          if (stair_landed ||
              (!policy_jump_stair_active && policy_jump_air_seen && hsum > 1.8f && policy_jump_elapsed_s >= 0.38f) ||
              policy_jump_elapsed_s >= t_min_land) {
            policy_active_mode = 0U;
            policy_jump_phase = 0U;
            policy_jump_land_ticks = policy_jump_stair_active ? 45U : 35U;
            policy_cmd_height_m = POLICY_DEFAULT_HEIGHT_M;
            if (policy_jump_stair_active) {
              policy_cmd_vx_m_s = 0.0f;
              policy_vx_cmd_slewed = 0.0f;
              policy_stair_jump_stage = 0U;
              policy_jump_stair_active = 0U;
            }
          } else {
            policy_jump_phase = policy_jump_stair_active
                ? 2U
                : ((policy_jump_elapsed_s < 0.31f) ? 2U : 3U);
          }
        }
      }
      if (policy_active_mode == 2U) {
        if (policy_jump_stair_active) {
          float jprog = (policy_jump_phase == 1U)
              ? PolicyExecution_Clamp(policy_jump_elapsed_s / 0.16f, 0.0f, 1.0f)
              : ((policy_jump_phase == 2U)
                  ? PolicyExecution_Clamp((policy_jump_elapsed_s - 0.13f) / 0.30f, 0.0f, 1.0f)
                  : PolicyExecution_Clamp((policy_jump_elapsed_s - 0.45f) / 0.50f, 0.0f, 1.0f));
          obs[177] = 1.0f; /* 保持 exec_mode==2U 路由；推理副本 stair_obs 中切换为 STAIRS cond[3]=1.0 */
          obs[175U + 4U + policy_jump_phase] = 1.0f;
          obs[183] = jprog;
          obs[184] = 1.2f; /* model_175.pt cond[9] = 1.2 */
          obs[185] = 0.0f; /* model_175.pt cond[10] = 0.0 */
        } else {
          float jprog = (policy_jump_phase == 1U)
              ? PolicyExecution_Clamp(policy_jump_elapsed_s / thrust_end_s, 0.0f, 1.0f)
              : PolicyExecution_Clamp((policy_jump_elapsed_s - thrust_end_s) / 0.30f, 0.0f, 1.0f);
          obs[177] = 1.0f; /* mode = JUMP */
          obs[175U + 4U + policy_jump_phase] = 1.0f;
          obs[183] = jprog;
          obs[184] = 1.5f; /* target 0.15 m * 10 (15~18 cm highest jump) */
          obs[185] = jprog;
        }
      } else {
        obs[175] = 1.0f; /* 已落地交接 NORMAL */
      }
    } else if (policy_active_mode == 3U) {
      /* STAIRS 模式状态机（低通 IMU 失重 + 150 ms 最小腾空屏蔽 + 加速度/四髋受力双重触地判据，彻底杜绝半空误触） */
      if (policy_stairs_phase == 0U) {
        if (policy_cmd_height_m >= 0.215f && imu_accel_norm_lpf < 6.0f) {
          policy_stairs_ff_ticks++;
        } else {
          policy_stairs_ff_ticks = 0U;
        }
        if (policy_stairs_ff_ticks >= 2U) {
          float w_entry = 0.5f * (-policy_motor_target.wheel_policy_rad_s[0] +
                                   policy_motor_target.wheel_policy_rad_s[1]);
          policy_stairs_air_wheel_rad_s = PolicyExecution_Clamp(w_entry, 8.0f, 16.0f);
          policy_stairs_phase = 1U;
          policy_stairs_air_ticks = 0U;
          policy_stairs_ff_ticks = 0U;
        }
      } else {
        static const uint8_t sh_ids[4] = {
          MOTOR_LEFT_HIP_1, MOTOR_LEFT_HIP_2, MOTOR_RIGHT_HIP_1, MOTOR_RIGHT_HIP_2
        };
        float shsum = 0.0f;
        uint32_t si;
        for (si = 0U; si < 4U; ++si) {
          DM_MotorState hs;
          if (DM_MotorGetState(sh_ids[si], &hs) == HAL_OK && hs.valid) {
            shsum += fabsf(hs.torque_nm);
          }
        }
        policy_stairs_air_ticks++;
        if ((policy_stairs_air_ticks >= 15U &&
             ((imu_accel_norm_lpf > 14.5f && shsum > 2.0f) ||
              (imu_accel_norm_m_s2 > 18.0f && shsum > 2.5f) ||
              shsum > 4.2f)) ||
            policy_stairs_air_ticks >= 28U) {
          /* 真实触地！无缝交接给已验证的 NORMAL (v4)，直接切 16.13 cm + vx=0 接住刹停 */
          policy_active_mode = 0U;
          policy_stairs_phase = 0U;
          policy_stairs_done = 1U;
          policy_stairs_land_ticks = 45U;
          policy_jump_land_ticks = 35U;
          policy_cmd_height_m = POLICY_DEFAULT_HEIGHT_M;
        }
      }
      obs[175] = 1.0f; /* STAIRS 专职高腿头与 NORMAL 共享 mode=0 one-hot */
    } else {
      obs[175] = 1.0f; /* mode = NORMAL */
    }
    policy_observation_valid = 1U;
    policy_frame_update_count++;
  } else {
    policy_frame_error_count++;
    ResetPolicyObservationStream();
  }

  /* 5. CH9=2000 撞台检测 (100 Hz，纯 IMU 去重力 X 轴冲击判据 + 11.0 Nm 硬撞兜底，彻底消除高腿轮速抖动误触发) */
  {
    static float   climb_w_peak = 0.0f;
    static uint8_t climb_w_armed = 0U;
    float ax_win = imu_lin_ax_win_peak;
    imu_lin_ax_win_peak = 0.0f;
    if (policy_climb_manual_armed && policy_active_mode == 0U && policy_six_state == 2U &&
        policy_imu_valid && policy_climb_stand_ticks == 0U) {
      static const uint8_t ch_ids[4] = {
        MOTOR_LEFT_HIP_1, MOTOR_LEFT_HIP_2, MOTOR_RIGHT_HIP_1, MOTOR_RIGHT_HIP_2
      };
      float htau_sum = 0.0f;
      /* 与黑匣子 f[34]/f[35] 完全同一公式：t=7.44s 真前进撞台时 0.5*(-swl + swr) = +20.3 > 0，t=7.67s 反弹后退为 -6.5 < 0 */
      DM_MotorState swl, swr;
      float w_now = 0.0f;
      if (DM_MotorGetState(MOTOR_LEFT_WHEEL, &swl) == HAL_OK && swl.valid &&
          DM_MotorGetState(MOTOR_RIGHT_WHEEL, &swr) == HAL_OK && swr.valid) {
        w_now = 0.5f * (-swl.velocity_rad_s + swr.velocity_rad_s);
      }
      uint32_t ci;
      uint8_t hit_imu = 0U;
      uint8_t hit_torque = 0U;
      for (ci = 0U; ci < 4U; ++ci) {
        DM_MotorState hs;
        if (DM_MotorGetState(ch_ids[ci], &hs) == HAL_OK && hs.valid) {
          htau_sum += fabsf(hs.torque_nm);
        }
      }
      policy_climb_auto_ticks++;
      if (w_now > climb_w_peak) {
        climb_w_peak = w_now;
      }
      policy_climb_dbg_w_now = w_now;
      policy_climb_dbg_w_peak = climb_w_peak;
      policy_climb_dbg_htau = htau_sum;
      if (ax_win > policy_climb_dbg_ax_peak) {
        policy_climb_dbg_ax_peak = ax_win;
      }
      if (climb_w_peak >= 6.0f && w_now >= 3.0f) {
        climb_w_armed = 1U;
      }
      if (climb_w_armed && w_now >= 3.0f) {
        float ax_th = PolicyExecution_Clamp(policy_climb_ax_thresh, 3.0f, 15.0f);
        if (ax_win >= ax_th) {
          hit_imu = 1U;
        }
        if (htau_sum >= 11.0f) {
          hit_torque = 1U;
        }
      }
      if (hit_imu || hit_torque) {
        policy_climb_auto_approach = 0U;
        policy_climb_manual_armed = 0U;
        policy_climb_auto_ticks = 0U;
        climb_w_peak = 0.0f;
        climb_w_armed = 0U;
        policy_climb_trigger_count++;
        if (policy_climb_stop_at_limp) {
          policy_cmd_vx_m_s = 0.0f;
          policy_zero_pose_abort = 1U;
        } else {
          for (ci = 0U; ci < 4U; ++ci) {
            policy_climb_h_start[ci] = policy_frame_input.hips.position_rad[ci];
          }
          policy_climb_wheel_entry = 18.0f;
          policy_active_mode = 4U;
          policy_climb_phase = 1U;
          policy_climb_ticks = 0U;
        }
      }
    } else {
      policy_climb_auto_ticks = 0U;
      climb_w_peak = 0.0f;
      climb_w_armed = 0U;
    }
  }

  /* 6. 执行神经网络推理或 CLIMB_UP 状态机并将动作转换为电机目标 */
  if (policy_active_mode == 4U && policy_imu_valid && policy_inference_enabled) {
    /* CLIMB_UP (CH9+CH5) 卸力趴上 5 阶段状态机 (MuJoCo 12~15 cm 5/5 稳站验证):
     *   Phase 1: 0.25 s 六电机零力矩卸力滑上台面，彻底杜绝翘头后翻 (P=0°)
     *   Phase 2: 0.16 s 四髋后提 -110° + 0.20 s 保持，双轮正转 18 rad/s 将轮子拖上台面
     *   Phase 3: 0.12 s 零轮速 (wc=0) 短促收腿 (-19°/+20°) -> 无缝交接 NORMAL 站稳 */
    float dt_c = (float)policy_climb_ticks * 0.01f;
    float ht_c[4];
    float wc = 0.0f;
    uint32_t ci;

    policy_climb_ticks++;
    if (policy_climb_phase == 1U) {
      float limp_s = PolicyExecution_Clamp(policy_climb_limp_s, 0.10f, 0.60f);
      for (ci = 0U; ci < 4U; ++ci) {
        ht_c[ci] = policy_frame_input.hips.position_rad[ci];
      }
      wc = PolicyExecution_Clamp(policy_climb_wheel_limp, 0.0f, 24.0f);
      if (dt_c >= limp_s) {
        for (ci = 0U; ci < 4U; ++ci) {
          policy_climb_h_start[ci] = policy_frame_input.hips.position_rad[ci];
        }
        policy_climb_phase = 2U;
        policy_climb_ticks = 0U;
      }
    } else if (policy_climb_phase == 2U) {
      float fold_s = PolicyExecution_Clamp(policy_climb_fold_s, 0.08f, 0.40f);
      float hold_s = PolicyExecution_Clamp(policy_climb_hold_s, 0.10f, 1.00f);
      float fold_rad = PolicyExecution_Clamp(policy_climb_fold_deg, -115.0f, -30.0f) * 0.0174532925f;
      float u = PolicyExecution_Clamp(dt_c / fold_s, 0.0f, 1.0f);
      for (ci = 0U; ci < 4U; ++ci) {
        ht_c[ci] = policy_climb_h_start[ci] + u * (fold_rad - policy_climb_h_start[ci]);
      }
      wc = PolicyExecution_Clamp(policy_climb_wheel_entry, 0.0f, 24.0f);
      if (dt_c >= fold_s + hold_s) {
        for (ci = 0U; ci < 4U; ++ci) {
          policy_climb_h_start[ci] = policy_frame_input.hips.position_rad[ci];
        }
        policy_climb_phase = 3U;
        policy_climb_ticks = 0U;
      }
    } else {
      float tuck_s = PolicyExecution_Clamp(policy_climb_tuck_s, 0.08f, 0.30f);
      float u1 = PolicyExecution_Clamp(dt_c / (tuck_s * 0.75f), 0.0f, 1.0f);
      float u2 = PolicyExecution_Clamp(dt_c / tuck_s, 0.0f, 1.0f);
      float t1 = -19.0f * 0.0174532925f;
      float t2 =  20.0f * 0.0174532925f;
      ht_c[0] = policy_climb_h_start[0] + u1 * (t1 - policy_climb_h_start[0]);
      ht_c[1] = policy_climb_h_start[1] + u2 * (t2 - policy_climb_h_start[1]);
      ht_c[2] = policy_climb_h_start[2] + u1 * (t1 - policy_climb_h_start[2]);
      ht_c[3] = policy_climb_h_start[3] + u2 * (t2 - policy_climb_h_start[3]);
      wc = PolicyExecution_Clamp(policy_climb_wheel_tuck, 0.0f, 24.0f);
      if (dt_c >= tuck_s) {
        policy_active_mode = 0U;
        policy_climb_phase = 0U;
        policy_climb_ticks = 0U;
        policy_climb_stand_ticks = 150U;
        policy_stairs_done = 1U;
        policy_stairs_land_ticks = 45U;
        policy_jump_land_ticks = 35U;
        policy_cmd_height_m = 0.130f;
        policy_cmd_vx_m_s = 0.0f;
        policy_history_initialized = 0U;
      }
    }
    for (ci = 0U; ci < 4U; ++ci) {
      policy_motor_target.hip_policy_rad[ci] = ht_c[ci];
      (void)PolicyObservation_HipTargetToMotor((PolicyHipIndex)ci, ht_c[ci], &policy_motor_target.hip_motor_rad[ci]);
    }
    policy_motor_target.wheel_policy_rad_s[0] =  wc;
    policy_motor_target.wheel_policy_rad_s[1] = -wc;
    policy_motor_target.wheel_motor_rad_s[0]  = -(float)MotorDirection_GetSign(MOTOR_LEFT_WHEEL)  * wc;
    policy_motor_target.wheel_motor_rad_s[1]  = -(float)MotorDirection_GetSign(MOTOR_RIGHT_WHEEL) * wc;
    policy_observation_valid = 1U;
    policy_action_valid = 1U;
    policy_target_valid = 1U;
    policy_run_count++;
  } else if (policy_observation_valid && policy_inference_enabled) {
    uint8_t ch10_tall = (policy_active_mode == 0U && (height > 0.195f || policy_climb_stand_ticks > 0U)) ? 1U : 0U;
    uint32_t exec_mode = (policy_active_mode == 3U || ch10_tall)
        ? 3U
        : ((obs[177] > 0.5f) ? 2U : ((obs[176] > 0.5f) ? 1U : 0U));
    int infer_ok = 0;
    if (exec_mode == 3U) {
      if (ch10_tall || policy_stairs_phase == 0U) {
        WLR_StairsTallHead_Infer(obs, action);
      }
      infer_ok = 1;
    } else if (exec_mode == 2U) {
      static float stair_last_act[POLICY_ACTION_COUNT] = {0.0f};
      if (policy_jump_stair_active) {
        /* V8.0 精确绕 +Z 旋转 180° 刚体坐标映射 (STM32 +X=车尾 <-> MuJoCo +X=白护板车头):
         *   IMU:   wx/wy/gx/gy 取反, wz/gz 保持
         *   Hips:  左右对调 + 前后对调取反 (swap_neg: L1_mj=-R2, L2_mj=-R1, R1_mj=-L2, R2_mj=-L1)
         *   Wheel: 左右互换 (wL_mj=+wR_stm, wR_mj=+wL_stm，同时保证前进与偏航阻尼 100% 同号)
         *   FK/vx: 直接用 wlr_fk_wheel_ctrl 在 MuJoCo 坐标系重建 5 帧独立历史，零手工索引误差 */
        static float stair_obs[AI_FOURMODER_IN_1_SIZE];
        static PolicyFrameState stair_fstate;
        static uint8_t stair_hist_init = 0U;
        PolicyFrameInput mj_in;
        float fr_mj[POLICY_FRAME_DIM];
        uint32_t ci;
        if (policy_jump_elapsed_s <= 0.015f) {
          stair_hist_init = 0U;
          PolicyObservation_ResetFrame(&stair_fstate);
          memset(stair_last_act, 0, sizeof(stair_last_act));
        }
        memset(&mj_in, 0, sizeof(mj_in));
        mj_in.angular_rad_s[0] = -policy_frame_input.angular_rad_s[0];
        mj_in.angular_rad_s[1] = -policy_frame_input.angular_rad_s[1];
        mj_in.angular_rad_s[2] =  policy_frame_input.angular_rad_s[2];
        mj_in.gravity[0]       = -policy_frame_input.gravity[0];
        mj_in.gravity[1]       = -policy_frame_input.gravity[1];
        mj_in.gravity[2]       =  policy_frame_input.gravity[2];
        mj_in.cmd_vx_m_s       =  0.0f;
        mj_in.cmd_wz_rad_s     =  0.0f;
        mj_in.cmd_height_m     = (policy_jump_elapsed_s <= 0.015f) ? 0.125f : POLICY_DEFAULT_HEIGHT_M;
        mj_in.hips.position_rad[0]   = -policy_frame_input.hips.position_rad[3];
        mj_in.hips.position_rad[1]   = -policy_frame_input.hips.position_rad[2];
        mj_in.hips.position_rad[2]   = -policy_frame_input.hips.position_rad[1];
        mj_in.hips.position_rad[3]   = -policy_frame_input.hips.position_rad[0];
        mj_in.hips.velocity_rad_s[0] = -policy_frame_input.hips.velocity_rad_s[3];
        mj_in.hips.velocity_rad_s[1] = -policy_frame_input.hips.velocity_rad_s[2];
        mj_in.hips.velocity_rad_s[2] = -policy_frame_input.hips.velocity_rad_s[1];
        mj_in.hips.velocity_rad_s[3] = -policy_frame_input.hips.velocity_rad_s[0];
        mj_in.wheels.velocity_rad_s[0] = policy_frame_input.wheels.velocity_rad_s[1];
        mj_in.wheels.velocity_rad_s[1] = policy_frame_input.wheels.velocity_rad_s[0];
        memcpy(mj_in.last_action, stair_last_act, sizeof(stair_last_act));
        if (PolicyObservation_ComputeWheelCenters(&mj_in) == HAL_OK &&
            PolicyObservation_BuildFrame35(&stair_fstate, &mj_in, fr_mj) == HAL_OK &&
            PolicyObservation_PushFrame35(stair_obs, fr_mj, &stair_hist_init) == HAL_OK) {
          for (ci = 175U; ci < AI_FOURMODER_IN_1_SIZE; ++ci) {
            stair_obs[ci] = obs[ci];
          }
        } else {
          memcpy(stair_obs, obs, sizeof(stair_obs));
        }
        stair_obs[177] = 0.0f; /* mode = STAIRS (cond[3] = 1.0) */
        stair_obs[178] = 1.0f;
        stair_obs[185] = 0.0f; /* cond[10] = 0.0 */
        WLR_StairUpJump_Infer(stair_obs, action);
        /* V8.1: 精确对齐 MuJoCo 9/9 冠军的线性 clip(-1, 1)（杜绝 tanhf 压损 24% 满蹬/满收行程） */
        stair_last_act[0] = 0.5f * (PolicyExecution_Clamp(action[0], -1.0f, 1.0f) + PolicyExecution_Clamp(action[3], -1.0f, 1.0f));
        stair_last_act[3] = stair_last_act[0];
        stair_last_act[1] = 0.5f * (PolicyExecution_Clamp(action[1], -1.0f, 1.0f) + PolicyExecution_Clamp(action[4], -1.0f, 1.0f));
        stair_last_act[4] = stair_last_act[1];
        stair_last_act[2] = PolicyExecution_Clamp(action[2], -2.0f, 2.0f);
        stair_last_act[5] = PolicyExecution_Clamp(action[5], -2.0f, 2.0f);
      } else {
        WLR_JumpHead_Infer(obs, action);
      }
      infer_ok = 1;
    } else {
      /* 100 Hz 侧身/交叉步斜坡平滑滤波 */
      float r_tgt = (exec_mode == 0U) ? PolicyExecution_Clamp(policy_cmd_roll_rad, -0.25f, 0.25f) : 0.0f;
      float s_tgt = (exec_mode == 0U) ? PolicyExecution_Clamp(policy_cmd_stagger_rad, -0.35f, 0.35f) : 0.0f;
      policy_roll_slewed    += PolicyExecution_Clamp(r_tgt - policy_roll_slewed, -0.004f, 0.004f);
      policy_stagger_slewed += PolicyExecution_Clamp(s_tgt - policy_stagger_slewed, -0.006f, 0.006f);

      memcpy(policy_ai_input[0].data, obs, sizeof(obs));
      /* 侧身观测重力旋转：仅旋转推理输入副本里的 gravity (gy, gz)，保持单腿高度观测真实（已通过 MuJoCo 实测） */
      if (exec_mode == 0U && fabsf(policy_roll_slewed) > 0.002f) {
        float *in_buf = (float *)policy_ai_input[0].data;
        float cr = cosf(-policy_roll_slewed);
        float sr = sinf(-policy_roll_slewed);
        uint32_t fi;
        for (fi = 0U; fi < 5U; ++fi) {
          float *fr = &in_buf[fi * 35U];
          float gy = fr[4], gz = fr[5];
          fr[4] = gy * cr - gz * sr;
          fr[5] = gy * sr + gz * cr;
        }
      }
      if (ai_fourmoder_run(policy_network, policy_ai_input, policy_ai_output) == 1) {
        memcpy(action, policy_ai_output[0].data, sizeof(action));
        infer_ok = 1;
      }
    }
    if (infer_ok) {
      policy_run_count++;
      if (exec_mode == 3U) {
        /* STAIRS 专职高腿模式：Phase 0 高腿对称头 [-19,-38]..[+48,+20]；Phase 1 空中平滑稳姿 + 预匹配地速 */
        static const uint8_t s_hcol[4] = {0U, 1U, 3U, 4U};
        static const float s_lo[4] = {-0.33161256f, -0.66322512f, -0.33161256f, -0.66322512f};
        static const float s_hi[4] = { 0.83775804f,  0.34906585f,  0.83775804f,  0.34906585f};
        uint32_t s_i;
        if (policy_stairs_phase == 0U) {
          /* CoM=+32mm 高腿对称头配平（SWD 可调 policy_stairs_com_trim_deg：-1.5°退6.4、0.0°退1.0、+0.6°微后飘 -> +1.5° 微微往前 -X 飘） */
          float trim_u = PolicyExecution_Clamp((height - 0.1613f) / 0.084f, 0.0f, 1.0f);
          float st_com_trim_rad = (PolicyExecution_Clamp(policy_stairs_com_trim_deg, -4.0f, 4.0f) * trim_u) * 0.0174532925f;
          for (s_i = 0U; s_i < 4U; ++s_i) {
            float u = tanhf(action[s_hcol[s_i]]);
            float sc = (u >= 0.0f) ? (s_hi[s_i] - 0.1f) : (0.1f - s_lo[s_i]);
            float hp_raw = PolicyExecution_Clamp(0.1f + u * sc + st_com_trim_rad, s_lo[s_i], s_hi[s_i]);
            /* 100 Hz 髋角斜率保护（<= 2.0 deg / 10ms = 3.5 rad/s），杜绝切换 CH7 瞬间猛跳触发 error=12 */
            float prev_hp = policy_motor_target.hip_policy_rad[s_i];
            float hp = PolicyExecution_Clamp(prev_hp + PolicyExecution_Clamp(hp_raw - prev_hp, -0.035f, 0.035f), s_lo[s_i], s_hi[s_i]);
            policy_motor_target.hip_policy_rad[s_i] = hp;
            (void)PolicyObservation_HipTargetToMotor((PolicyHipIndex)s_i, hp, &policy_motor_target.hip_motor_rad[s_i]);
          }
          {
            float wl = PolicyExecution_Clamp(action[2], -1.6f, 1.6f) * 12.5663706f;
            float wr = PolicyExecution_Clamp(action[5], -1.6f, 1.6f) * 12.5663706f;
            policy_motor_target.wheel_policy_rad_s[0] = wl;
            policy_motor_target.wheel_policy_rad_s[1] = wr;
            policy_motor_target.wheel_motor_rad_s[0]  = -1.0f * (float)MotorDirection_GetSign(MOTOR_LEFT_WHEEL)  * wl;
            policy_motor_target.wheel_motor_rad_s[1]  =  1.0f * (float)MotorDirection_GetSign(MOTOR_RIGHT_WHEEL) * wr;
          }
          for (s_i = 0U; s_i < POLICY_ACTION_COUNT; ++s_i) {
            policy_previous_action[s_i] = action[s_i];
          }
        } else {
          /* Phase 1: 空中保持待缓冲微屈姿态 (+38,-30) -> (+34,-27)（保留完整触地吸能行程）+ 锁存离台轮速 */
          float u_air = PolicyExecution_Clamp((float)policy_stairs_air_ticks / 20.0f, 0.0f, 1.0f);
          float h1a = (38.0f - u_air * 4.0f) * 0.0174532925f;
          float h2a = (-30.0f + u_air * 3.0f) * 0.0174532925f;
          float ht_air[4] = {h1a, h2a, h1a, h2a};
          float wa = policy_stairs_air_wheel_rad_s;
          for (s_i = 0U; s_i < 4U; ++s_i) {
            policy_motor_target.hip_policy_rad[s_i] = ht_air[s_i];
            (void)PolicyObservation_HipTargetToMotor((PolicyHipIndex)s_i, ht_air[s_i], &policy_motor_target.hip_motor_rad[s_i]);
          }
          policy_motor_target.wheel_policy_rad_s[0] = -wa;
          policy_motor_target.wheel_policy_rad_s[1] =  wa;
          policy_motor_target.wheel_motor_rad_s[0]  = -1.0f * (float)MotorDirection_GetSign(MOTOR_LEFT_WHEEL)  * (-wa);
          policy_motor_target.wheel_motor_rad_s[1]  =  1.0f * (float)MotorDirection_GetSign(MOTOR_RIGHT_WHEEL) * ( wa);
        }
        policy_action_valid = 1U;
        policy_target_valid = 1U;
      } else if (exec_mode == 2U && policy_jump_stair_active) {
        /* V8.0 4.20kg 跳台阶冠军头解码：MuJoCo 空间 [-25,-40]..[+50,+55] -> 逆 180° Z 旋转 (swap_neg + 左右互换) 到 STM32 */
        static const uint8_t st_hcol[4] = {0U, 1U, 3U, 4U};
        static const float st_lo[4] = {-0.43633231f, -0.69813170f, -0.43633231f, -0.69813170f}; /* -25, -40 deg */
        static const float st_hi[4] = { 0.87266463f,  0.95993109f,  0.87266463f,  0.95993109f}; /* +50, +55 deg */
        float u_raw[4], u_sym[4], ht_mj[4], ht_stm[4];
        float wl_mj, wr_mj, wl, wr;
        uint32_t j_i;
        for (j_i = 0U; j_i < 4U; ++j_i) {
          u_raw[j_i] = PolicyExecution_Clamp(action[st_hcol[j_i]], -1.0f, 1.0f);
        }
        u_sym[0] = u_sym[2] = 0.5f * (u_raw[0] + u_raw[2]);
        u_sym[1] = u_sym[3] = 0.5f * (u_raw[1] + u_raw[3]);
        for (j_i = 0U; j_i < 4U; ++j_i) {
          float u = u_sym[j_i];
          float sc = (u >= 0.0f) ? (st_hi[j_i] - 0.1f) : (0.1f - st_lo[j_i]);
          ht_mj[j_i] = 0.1f + u * sc;
        }
        /* V8.1: 腾空初段 (Phase 2 前 140 ms) 温和收腿加深 +6 deg（严限 CAD [st_lo, st_hi] 内），补足实机惯量滞后 */
        if (policy_jump_phase == 2U && policy_jump_elapsed_s < 0.29f) {
          const float tb = 0.10471976f; /* 6 deg */
          ht_mj[0] = ht_mj[2] = PolicyExecution_Clamp(ht_mj[0] - tb, st_lo[0], st_hi[0]);
          ht_mj[1] = ht_mj[3] = PolicyExecution_Clamp(ht_mj[1] + tb, st_lo[1], st_hi[1]);
        }
        /* 精确逆 swap_neg + 左右互换: STM32 L1/R1 = -ht_mj[1] ([-55,+40]°), L2/R2 = -ht_mj[0] ([-50,+25]°) */
        ht_stm[0] = -ht_mj[3];
        ht_stm[1] = -ht_mj[2];
        ht_stm[2] = -ht_mj[1];
        ht_stm[3] = -ht_mj[0];
        for (j_i = 0U; j_i < 4U; ++j_i) {
          policy_motor_target.hip_policy_rad[j_i] = ht_stm[j_i];
          (void)PolicyObservation_HipTargetToMotor((PolicyHipIndex)j_i, ht_stm[j_i], &policy_motor_target.hip_motor_rad[j_i]);
        }
        /* V8.3: Phase 1/2 对称直推 + 偏航阻尼 + 蹬伸 +3.0 rad/s 前推 + 触顶窗口 (230~400ms) 禁止倒转并轻柔前拉 (>= +5.0 rad/s)，杜绝踩边倒车滑下 */
        wl_mj = PolicyExecution_Clamp(action[2], -2.0f, 2.0f) * 12.5663706f;
        wr_mj = PolicyExecution_Clamp(action[5], -2.0f, 2.0f) * 12.5663706f;
        if (policy_jump_phase == 1U || policy_jump_phase == 2U) {
          float w_fwd = 0.5f * (-wl_mj + wr_mj);
          float w_yaw = PolicyExecution_Clamp(-2.0f * policy_frame_input.angular_rad_s[2], -3.0f, 3.0f);
          if (policy_jump_phase == 1U && policy_jump_elapsed_s >= 0.05f) {
            w_fwd += 3.0f;
          } else if (policy_jump_phase == 2U && policy_jump_elapsed_s >= 0.23f && policy_jump_elapsed_s <= 0.40f) {
            if (w_fwd < 5.0f) w_fwd = 5.0f;
          }
          wl_mj = PolicyExecution_Clamp(-w_fwd + w_yaw, -25.132741f, 25.132741f);
          wr_mj = PolicyExecution_Clamp( w_fwd + w_yaw, -25.132741f, 25.132741f);
        }
        wl = wr_mj;
        wr = wl_mj;
        policy_motor_target.wheel_policy_rad_s[0] = wl;
        policy_motor_target.wheel_policy_rad_s[1] = wr;
        policy_motor_target.wheel_motor_rad_s[0]  = -1.0f * (float)MotorDirection_GetSign(MOTOR_LEFT_WHEEL)  * wl;
        policy_motor_target.wheel_motor_rad_s[1]  =  1.0f * (float)MotorDirection_GetSign(MOTOR_RIGHT_WHEEL) * wr;
        /* 平滑更新 NORMAL 历史 last_action，便于落地无冲击交接 */
        policy_previous_action[0] = -u_sym[3];
        policy_previous_action[1] = -u_sym[2];
        policy_previous_action[3] = -u_sym[1];
        policy_previous_action[4] = -u_sym[0];
        policy_previous_action[2] = PolicyExecution_Clamp(action[5], -1.0f, 1.0f);
        policy_previous_action[5] = PolicyExecution_Clamp(action[2], -1.0f, 1.0f);
        policy_action_valid = 1U;
        policy_target_valid = 1U;
      } else if (exec_mode == 2U) {
        /* JUMP 模式：100% 对齐 Isaac Lab / MuJoCo 的 Phase 2/3 动作斜率平滑滤波 + 分阶段髋限位 */
        static const uint8_t j_hcol[4] = {0U, 1U, 3U, 4U};
        static const uint8_t j_wcol[2] = {2U, 5U};
        static const float j_lo[4]     = {-0.33161256f, -0.48869219f, -0.33161256f, -0.48869219f};
        static const float j_hi_ext[4] = { 0.87266463f,  0.95993109f,  0.87266463f,  0.95993109f};
        static const float j_hi_std[4] = { 0.57595865f,  0.34906585f,  0.57595865f,  0.34906585f};
        static float jump_filt_act[6]  = {0.0f};
        const float *j_hi = (policy_jump_phase == 3U) ? j_hi_std : j_hi_ext;
        float act_sq[6];
        uint32_t j_i;
        for (j_i = 0U; j_i < 4U; ++j_i) {
          act_sq[j_hcol[j_i]] = tanhf(action[j_hcol[j_i]]);
        }
        {
          float w_cap = (policy_jump_phase == 3U) ? 1.6f : 1.0f;
          act_sq[2] = PolicyExecution_Clamp(action[2], -w_cap, w_cap);
          act_sq[5] = PolicyExecution_Clamp(action[5], -w_cap, w_cap);
        }
        if (policy_jump_phase == 2U) {
          float p2_alpha = policy_jump_stair_active ? 0.85f : 0.45f;
          float p2_slew  = policy_jump_stair_active ? 0.40f : 0.16f;
          for (j_i = 0U; j_i < 4U; ++j_i) {
            uint8_t c = j_hcol[j_i];
            jump_filt_act[c] += PolicyExecution_Clamp(p2_alpha * (act_sq[c] - jump_filt_act[c]), -p2_slew, p2_slew);
          }
          jump_filt_act[2] = act_sq[2];
          jump_filt_act[5] = act_sq[5];
        } else if (policy_jump_phase == 3U) {
          for (j_i = 0U; j_i < 4U; ++j_i) {
            uint8_t c = j_hcol[j_i];
            jump_filt_act[c] += PolicyExecution_Clamp(0.60f * (act_sq[c] - jump_filt_act[c]), -0.08f, 0.08f);
          }
          for (j_i = 0U; j_i < 2U; ++j_i) {
            uint8_t c = j_wcol[j_i];
            jump_filt_act[c] += PolicyExecution_Clamp(0.60f * (act_sq[c] - jump_filt_act[c]), -0.40f, 0.40f);
          }
        } else {
          for (j_i = 0U; j_i < 6U; ++j_i) {
            jump_filt_act[j_i] = act_sq[j_i];
          }
        }
        for (j_i = 0U; j_i < 4U; ++j_i) {
          float u = jump_filt_act[j_hcol[j_i]];
          float sc = (u >= 0.0f) ? (j_hi[j_i] - 0.1f) : (0.1f - j_lo[j_i]);
          float hp = 0.1f + u * sc;
          if (policy_jump_phase == 1U) {
            float p_trim = policy_jump_stair_active ? StairThrustTrimDeg(policy_frame_input.angular_rad_s[1], policy_jump_pitch_trim_deg) : policy_jump_pitch_trim_deg;
            float trim_rad = PolicyExecution_Clamp(p_trim, -15.0f, 15.0f) * 0.0174532925f;
            hp = PolicyExecution_Clamp(hp + trim_rad, j_lo[j_i], j_hi[j_i]);
          } else if (policy_jump_stair_active && policy_jump_phase == 2U && (j_i % 2U == 1U) && hp > 0.66322512f) {
            /* Phase 2 保留 V5.3 原生高速满收腿，但将 L2/R2 上限钳在 +38° 以防撞击 +43.8° 机械硬限位 */
            hp = 0.66322512f;
          }
          policy_motor_target.hip_policy_rad[j_i] = hp;
          (void)PolicyObservation_HipTargetToMotor((PolicyHipIndex)j_i, hp, &policy_motor_target.hip_motor_rad[j_i]);
        }
        if (policy_jump_stair_active && (policy_jump_phase == 1U || policy_jump_phase == 2U)) {
          /* Hold measured entry speed through thrust and tuck. */
          float wc_j = policy_stair_launch_w;
          policy_motor_target.wheel_policy_rad_s[0] =  wc_j;
          policy_motor_target.wheel_policy_rad_s[1] = -wc_j;
          policy_motor_target.wheel_motor_rad_s[0]  = -(float)MotorDirection_GetSign(MOTOR_LEFT_WHEEL)  * wc_j;
          policy_motor_target.wheel_motor_rad_s[1]  = -(float)MotorDirection_GetSign(MOTOR_RIGHT_WHEEL) * wc_j;
        } else {
          policy_motor_target.wheel_policy_rad_s[0] = jump_filt_act[2] * 12.0f;
          policy_motor_target.wheel_policy_rad_s[1] = jump_filt_act[5] * 12.0f;
          policy_motor_target.wheel_motor_rad_s[0]  = -policy_motor_target.wheel_policy_rad_s[0];
          policy_motor_target.wheel_motor_rad_s[1]  =  policy_motor_target.wheel_motor_rad_s[1];
        }
        for (j_i = 0U; j_i < 4U; ++j_i) {
          policy_previous_action[j_hcol[j_i]] = policy_motor_target.hip_policy_rad[j_i] / 0.5f;
        }
        policy_previous_action[2] = PolicyExecution_Clamp(jump_filt_act[2], -1.0f, 1.0f);
        policy_previous_action[5] = PolicyExecution_Clamp(jump_filt_act[5], -1.0f, 1.0f);
        policy_action_valid = 1U;
        policy_target_valid = 1U;
      } else if (PolicyObservation_NormalActionToTarget(action, &policy_motor_target) == HAL_OK) {
        if (exec_mode == 1U) {
          /* RECOVER-V2 分方向轮速包络：前倒 (+X, gx>0.05) 放宽至 20.1 rad/s，后倒 (-X) 限 15.0 rad/s */
          static const uint8_t hcol[POLICY_HIP_COUNT] = {0U, 1U, 3U, 4U};
          uint32_t i;
          float rec_w_lim = (policy_frame_input.gravity[0] > 0.05f)
                            ? 20.106193f
                            : PolicyExecution_Clamp(policy_recover_wheel_speed_limit, 10.0f, 20.106193f);
          for (i = 0U; i < POLICY_WHEEL_COUNT; ++i) {
            policy_motor_target.wheel_policy_rad_s[i] =
                PolicyExecution_Clamp(policy_motor_target.wheel_policy_rad_s[i], -rec_w_lim, rec_w_lim);
            policy_motor_target.wheel_motor_rad_s[i] =
                PolicyExecution_Clamp(policy_motor_target.wheel_motor_rad_s[i], -rec_w_lim, rec_w_lim);
          }
          for (i = 0U; i < POLICY_ACTION_COUNT; ++i) {
            policy_previous_action[i] = PolicyExecution_Clamp(action[i], -1.0f, 1.0f);
          }
          for (i = 0U; i < POLICY_HIP_COUNT; ++i) {
            policy_previous_action[hcol[i]] = policy_motor_target.hip_policy_rad[i] * 10.0f;
          }
        } else {
          /* NORMAL 模式：叠加 6S 电池对称质心配平偏置 + CH7 上档加宽侧身/交叉步差动偏置 */
          {
            static const float n_lo_rad[4] = {-0.33161256f, -0.48869219f, -0.33161256f, -0.48869219f};
            static const float n_hi_rad[4] = { 0.57595865f,  0.34906585f,  0.57595865f,  0.34906585f};
            static const float s_lo_rad[4] = {-0.33161256f, -0.66322512f, -0.33161256f, -0.66322512f}; /* 严格对齐真实机械限位 [-19,-38] deg */
            static const float s_hi_rad[4] = { 0.83775804f,  0.34906585f,  0.83775804f,  0.34906585f}; /* 严格对齐真实机械限位 [+48,+20] deg */
            uint8_t stunt_active = (rc_mode_select == 2U || fabsf(policy_roll_slewed) > 0.002f ||
                                    fabsf(policy_stagger_slewed) > 0.002f) ? 1U : 0U;
            float base_trim = PolicyExecution_Clamp(policy_hip_com_trim_deg, -8.0f, 8.0f);
            float hip_trim_rad = base_trim * 0.0174532925f;
            float dh_r = 1.65f * policy_roll_slewed;
            float st_r = policy_stagger_slewed;
            float stunt_d[4] = { +dh_r + st_r, -dh_r + st_r, -dh_r - st_r, +dh_r - st_r };
            if (hip_trim_rad != 0.0f || stunt_active) {
              uint32_t i;
              const float *lo_p = stunt_active ? s_lo_rad : n_lo_rad;
              const float *hi_p = stunt_active ? s_hi_rad : n_hi_rad;
              for (i = 0U; i < POLICY_HIP_COUNT; ++i) {
                float add_rad = hip_trim_rad + (stunt_active ? stunt_d[i] : 0.0f);
                policy_motor_target.hip_policy_rad[i] = PolicyExecution_Clamp(
                    policy_motor_target.hip_policy_rad[i] + add_rad, lo_p[i], hi_p[i]);
                (void)PolicyObservation_HipTargetToMotor((PolicyHipIndex)i,
                      policy_motor_target.hip_policy_rad[i], &policy_motor_target.hip_motor_rad[i]);
              }
            }
          }
          /* RECOVER 刚起身交接后 600 ms 内：若仍带余速，主动给轮速前推补偿使机身略仰 (-7 deg) 快速刹停 */
          if (policy_recover_brake_ticks > 0U) {
            float v_now = 0.5f * (-policy_frame_input.wheels.velocity_rad_s[0]
                                  + policy_frame_input.wheels.velocity_rad_s[1]) * 0.04f;
            policy_recover_brake_ticks--;
            if (v_now > 0.30f && policy_frame_input.gravity[0] > -0.12f) {
              float w_boost = PolicyExecution_Clamp(12.0f * v_now, 0.0f, 8.0f);
              policy_motor_target.wheel_motor_rad_s[0] =
                  PolicyExecution_Clamp(policy_motor_target.wheel_motor_rad_s[0] + w_boost, -25.0f, 25.0f);
              policy_motor_target.wheel_motor_rad_s[1] =
                  PolicyExecution_Clamp(policy_motor_target.wheel_motor_rad_s[1] - w_boost, -25.0f, 25.0f);
            } else if (v_now < -0.30f && policy_frame_input.gravity[0] < 0.12f) {
              float w_boost = PolicyExecution_Clamp(12.0f * v_now, -8.0f, 0.0f);
              policy_motor_target.wheel_motor_rad_s[0] =
                  PolicyExecution_Clamp(policy_motor_target.wheel_motor_rad_s[0] + w_boost, -25.0f, 25.0f);
              policy_motor_target.wheel_motor_rad_s[1] =
                  PolicyExecution_Clamp(policy_motor_target.wheel_motor_rad_s[1] - w_boost, -25.0f, 25.0f);
            }
          }
          memcpy(policy_previous_action, action, sizeof(policy_previous_action));
        }
        policy_action_valid = 1U;
        policy_target_valid = 1U;
      } else {
        policy_error_count++;
        memset(action, 0, sizeof(action));
        memset(policy_previous_action, 0, sizeof(policy_previous_action));
      }
    } else {
      policy_error = ai_fourmoder_get_error(policy_network);
      policy_error_count++;
      memset(action, 0, sizeof(action));
      memset(policy_previous_action, 0, sizeof(policy_previous_action));
    }
  } else {
    memset(action, 0, sizeof(action));
    memset(policy_previous_action, 0, sizeof(policy_previous_action));
    policy_observation_pending_count++;
  }

  PublishPolicyTargetLatch();
  AcknowledgeNormalFirstTarget();
}

/* ============================================================================
 * 模块 G：目标锁存、黑匣子录波与 SWD 快照遥测
 * ============================================================================ */

static void PublishPolicyTargetLatch(void)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  if (policy_inference_enabled && policy_observation_valid &&
      policy_action_valid && policy_target_valid) {
    memcpy((void *)&policy_target_latch.target, &policy_motor_target, sizeof(policy_motor_target));
    policy_target_latch.publish_ms = HAL_GetTick();
    policy_target_latch.generation++;
    policy_target_latch.valid = 1U;
  } else {
    policy_target_latch.valid = 0U;
  }
  __DMB();
  __set_PRIMASK(primask);
}

static void ReadPolicyTargetLatch(void)
{
  PolicyTargetLatch local;
  uint32_t primask = __get_PRIMASK();
  uint32_t age;

  __disable_irq();
  memcpy(&local, (const void *)&policy_target_latch, sizeof(local));
  __set_PRIMASK(primask);

  age = HAL_GetTick() - local.publish_ms;
  control500_target_age_ms = local.valid ? age : 0xFFFFFFFFU;
  control500_latched_valid = (local.valid && age <= 30U);
  if (control500_latched_valid) {
    control500_valid_cycles++;
    if (control500_last_generation != local.generation) control500_new_targets++;
    else control500_reused_targets++;
    control500_last_generation = local.generation;
    memcpy((void *)control500_shadow_target, &local.target, sizeof(local.target));
  } else {
    control500_invalid_cycles++;
  }
}

static void ResetFallTrace(uint32_t now)
{
  policy_fall_head = 0U;
  policy_fall_count = 0U;
  policy_fall_frozen = 0U;
  policy_fall_since_ms = now;
  policy_fall_armed = 1U;
  policy_fall_last_sample_ms = now - policy_normal_trace_interval_ms;
}

/**
  * @brief  黑匣子环形录波（NORMAL 模式 100 Hz 抽样，共 1024 帧 / 10.24 s；
  *         首次发生故障或正常退出时自动冻结并刷新 AXI SRAM D-Cache 供 SWD 读取）
  */
static void CaptureFallTrace(void)
{
  static PolicyFrameInput imu;
  static float row[48];
  static const uint8_t hips[4]   = {MOTOR_LEFT_HIP_1, MOTOR_LEFT_HIP_2, MOTOR_RIGHT_HIP_1, MOTOR_RIGHT_HIP_2};
  static const uint8_t wheels[2] = {MOTOR_LEFT_WHEEL, MOTOR_RIGHT_WHEEL};
  DM_MotorState s;
  uint32_t j, imu_valid;
  uint8_t is_terminal;

  if (!policy_fall_armed || policy_fall_frozen) {
    return;
  }
  is_terminal = (policy_six_error || policy_zero_pose_error ||
                 policy_six_state == 3U || policy_six_state == 100U || policy_six_state == 255U);
  if (policy_execution_normal && policy_fall_count > 0U &&
      !policy_inline_ran_this_cycle && !is_terminal) {
    return;
  }

  policy_fall_last_sample_ms = HAL_GetTick();
  (void)policy_fall_last_sample_ms;

  row[0] = (float)(HAL_GetTick() - policy_fall_since_ms);
  row[1] = (float)policy_six_state;
  row[2] = (float)policy_six_error;
  row[3] = (float)control500_target_age_ms;

  imu_valid = (PolicyObservation_ReadIMU(&imu) == HAL_OK);
  if (imu_valid) {
    for (j = 0U; j < 3U; j++) {
      row[4U + j] = imu.angular_rad_s[j];
      row[7U + j] = imu.gravity[j];
    }
  }
  for (j = 0U; j < 4U; j++) {
    row[10U + j] = control500_shadow_target[j];
    row[14U + j] = policy_execution_normal ? policy_normal_applied_hip[j] : zero500.offset[j];
    if (DM_MotorGetState(hips[j], &s) == HAL_OK) {
      row[18U + j] = (j < 2U ? 1.0f : -1.0f) * (s.position_rad - zero500.target[j]);
      row[22U + j] = (j < 2U ? 1.0f : -1.0f) * s.velocity_rad_s;
      row[26U + j] = s.torque_nm;
    }
  }
  for (j = 0U; j < 2U; j++) {
    row[30U + j] = policy_six_values[2U + j];
    row[32U + j] = policy_six_values[4U + j];
    row[38U + j] = policy_six_values[10U + j];
    if (DM_MotorGetState(wheels[j], &s) == HAL_OK) {
      row[34U + j] = s.velocity_rad_s;
      row[36U + j] = s.torque_nm;
    }
  }
  row[40] = (float)control500_last_generation;
  row[41] = (float)((control500_latched_valid ? 1U : 0U) | (imu_valid ? 2U : 0U));
  memcpy(&row[42], policy_frame_input.last_action, 6U * sizeof(float));
  memcpy((void *)policy_fall_trace[policy_fall_head], row, sizeof(row));
  policy_accel_trace[policy_fall_head][0] = row[0];
  policy_accel_trace[policy_fall_head][1] = imu_lin_ax_m_s2;
  policy_accel_trace[policy_fall_head][2] = imu_lin_ax_lpf;
  policy_accel_trace[policy_fall_head][3] = imu_accel_norm_m_s2;

  policy_fall_head = (policy_fall_head + 1U) % 1024U;
  if (policy_fall_count < 1024U) {
    policy_fall_count++;
  }
  if (is_terminal) {
    SCB_CleanDCache_by_Addr((uint32_t *)flat_hip_gap_deg, 32);
    SCB_CleanDCache_by_Addr((uint32_t *)policy_fall_trace, sizeof(policy_fall_trace));
    SCB_CleanDCache_by_Addr((uint32_t *)policy_accel_trace, sizeof(policy_accel_trace));
    __DMB();
    policy_fall_frozen = 1U;
    SCB_CleanDCache_by_Addr((uint32_t *)((uintptr_t)&policy_fall_head & ~(uintptr_t)31U), 64);
  }
}

/**
  * @brief  SWD 按需快照（写 policy_shadow_request=1 触发，不发送任何电机指令）
  */
static void CapturePolicyShadow(void)
{
  DM_MotorState s;
  uint32_t j, primask;

  if (!policy_shadow_request) {
    return;
  }
  policy_shadow_meta[0] = HAL_GetTick();
  policy_shadow_meta[1] = (policy_ready ? 1U : 0U) | (policy_observation_valid ? 2U : 0U) |
                          (policy_action_valid ? 4U : 0U) | (policy_target_valid ? 8U : 0U) |
                          (policy_hips_valid ? 16U : 0U) | (policy_wheels_valid ? 32U : 0U) |
                          (policy_imu_valid ? 64U : 0U) | (policy_fk_valid ? 128U : 0U) |
                          (policy_command_valid ? 256U : 0U) | (policy_inference_enabled ? 512U : 0U);
  policy_shadow_meta[2]  = policy_run_count;
  policy_shadow_meta[3]  = policy_error_count;
  policy_shadow_meta[4]  = policy_overrun_count;
  policy_shadow_meta[5]  = policy_frame_error_count;
  policy_shadow_meta[6]  = policy_observation_pending_count;
  policy_shadow_meta[7]  = policy_imu_error_count;
  policy_shadow_meta[8]  = policy_motor_error_count;
  policy_shadow_meta[9]  = policy_fk_error_count;
  policy_shadow_meta[10] = policy_frame_update_count;
  policy_shadow_meta[11] = policy_inference_enabled;
  policy_shadow_meta[12] = 0U;
  policy_shadow_meta[13] = policy_zero_pose_state;
  policy_shadow_meta[14] = 0U;
  policy_shadow_meta[15] = policy_history_initialized;

  memcpy((void *)policy_shadow_obs, obs, sizeof(obs));
  memcpy((void *)policy_shadow_action, action, sizeof(action));
  memcpy((void *)policy_shadow_target, &policy_motor_target, sizeof(policy_motor_target));
  memcpy((void *)policy_shadow_frame, policy_frame35, sizeof(policy_frame35));
  memcpy((void *)policy_shadow_input, &policy_frame_input, sizeof(policy_frame_input));

  for (j = 0U; j < 6U; j++) {
    if (DM_MotorGetState((uint8_t)(j + 1U), &s) == HAL_OK) {
      policy_shadow_motor[j][0] = s.error;
      policy_shadow_motor[j][1] = s.valid;
      policy_shadow_motor[j][2] = HAL_GetTick() - s.last_rx_ms;
      policy_shadow_motor[j][3] = s.rx_count;
    } else {
      policy_shadow_motor[j][0] = 255U;
      policy_shadow_motor[j][1] = 0U;
      policy_shadow_motor[j][2] = 0xFFFFFFFFU;
      policy_shadow_motor[j][3] = 0U;
    }
  }

  primask = __get_PRIMASK();
  __disable_irq();
  policy_shadow_meta[16] = control500_cycles;
  policy_shadow_meta[17] = control500_overruns;
  policy_shadow_meta[18] = motor_feedback_request_count;
  policy_shadow_meta[19] = motor_feedback_request_error_count;
  policy_shadow_meta[20] = policy_target_latch.generation;
  policy_shadow_meta[21] = control500_new_targets;
  policy_shadow_meta[22] = control500_reused_targets;
  policy_shadow_meta[23] = control500_valid_cycles;
  policy_shadow_meta[24] = control500_invalid_cycles;
  policy_shadow_meta[25] = control500_target_age_ms;
  policy_shadow_meta[26] = control500_last_generation;
  policy_shadow_meta[27] = control500_latched_valid;
  policy_shadow_meta[28] = policy_target_latch.valid;
  policy_shadow_meta[29] = motor_state_cycles;
  policy_shadow_meta[30] = policy_handoff_dispatch_count;
  policy_shadow_meta[31] = 500U;

  memcpy((void *)policy_shadow_control_target, (const void *)control500_shadow_target, sizeof(control500_shadow_target));
  memcpy((void *)policy_shadow_hold, (const void *)policy_zero_hold_snapshot, sizeof(policy_zero_hold_snapshot));
  policy_shadow_zero500[0] = policy_zero_pose_state;
  policy_shadow_zero500[1] = policy_zero_pose_error;
  policy_shadow_zero500[2] = policy_zero_hold_seq;
  policy_shadow_zero500[3] = policy_zero_hold_elapsed_ms;
  policy_shadow_zero500[4] = zero500_commands;
  policy_shadow_zero500[5] = zero500_cycles;
  policy_shadow_zero500[6] = zero500_errors;
  policy_shadow_zero500[7] = zero500.phase;

  policy_shadow_handoff_meta[0] = policy_handoff_state;
  policy_shadow_handoff_meta[1] = policy_handoff_error;
  policy_shadow_handoff_meta[2] = policy_handoff_elapsed_ms;
  policy_shadow_handoff_meta[3] = policy_handoff_return_reason;
  policy_shadow_handoff_meta[4] = policy_handoff_dispatch_count;
  policy_shadow_handoff_meta[5] = policy_handoff_limit_count;
  policy_shadow_handoff_meta[6] = control500_last_generation;
  policy_shadow_handoff_meta[7] = control500_latched_valid;
  memcpy((void *)policy_shadow_handoff_values, (const void *)policy_handoff_values, sizeof(policy_handoff_values));

  policy_shadow_six_meta[0] = policy_six_state;
  policy_shadow_six_meta[1] = policy_six_error;
  policy_shadow_six_meta[2] = policy_six_elapsed_ms;
  policy_shadow_six_meta[3] = policy_six_reason;
  policy_shadow_six_meta[4] = policy_six_wheel_frames;
  policy_shadow_six_meta[5] = policy_six_disabled_mask;
  policy_shadow_six_meta[6] = policy_handoff_dispatch_count;
  policy_shadow_six_meta[7] = zero500_commands;
  memcpy((void *)policy_shadow_six_values, (const void *)policy_six_values, sizeof(policy_six_values));
  memcpy((void *)policy_shadow_ground_guard, (const void *)policy_ground_guard, sizeof(policy_ground_guard));
  __set_PRIMASK(primask);

  policy_shadow_request = 0U;
  __DMB();
  policy_shadow_done++;
}

/**
  * @brief  Policy_Task 占位线程（推理已内联至 500 Hz StartMotorTask 以消除跨任务延迟）
  */
void Policy_Task(void *argument)
{
  (void)argument;
  for (;;) {
    osDelay(1000U);
  }
}

/* USER CODE END Application */
