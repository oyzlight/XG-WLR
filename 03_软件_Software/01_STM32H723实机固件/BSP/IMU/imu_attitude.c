#include "imu_attitude.h"
#include <float.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

volatile float imu_attitude_kp = IMU_ATTITUDE_DEFAULT_KP;
volatile float imu_attitude_ki = IMU_ATTITUDE_DEFAULT_KI;
volatile uint32_t imu_attitude_error_count;
volatile uint32_t imu_attitude_accel_reject_count;
static volatile IMUAttitudeSample attitude_state;
static float attitude_q[4] = {1.0f,0.0f,0.0f,0.0f};
static float integral_correction[3];
static uint8_t initialized;

static int finite_value(float value)
{
  return value == value && value <= FLT_MAX && value >= -FLT_MAX;
}

static float clamp(float value, float lo, float hi)
{
  return value < lo ? lo : (value > hi ? hi : value);
}

static int normalize_quaternion(float q[4])
{
  float norm_sq = q[0]*q[0]+q[1]*q[1]+q[2]*q[2]+q[3]*q[3];
  float inv_norm;
  uint32_t i;
  if (!finite_value(norm_sq) || norm_sq < 1.0e-12f) return 0;
  inv_norm = 1.0f / sqrtf(norm_sq);
  for (i=0U;i<4U;++i) q[i] *= inv_norm;
  return 1;
}

static void publish(const IMUAttitudeSample *sample)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  attitude_state = *sample;
  __set_PRIMASK(primask);
}

void IMUAttitude_Init(void)
{
  IMUAttitudeSample empty = {0};
  memset(integral_correction,0,sizeof(integral_correction));
  attitude_q[0]=1.0f;
  attitude_q[1]=attitude_q[2]=attitude_q[3]=0.0f;
  initialized=0U;
  imu_attitude_error_count=0U;
  imu_attitude_accel_reject_count=0U;
  empty.quaternion[0]=1.0f;
  empty.gravity[2]=-1.0f;
  publish(&empty);
}

void IMUAttitude_Invalidate(void)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  attitude_state.valid=0U;
  __set_PRIMASK(primask);
  initialized=0U;
  memset(integral_correction,0,sizeof(integral_correction));
  imu_attitude_error_count++;
}

static HAL_StatusTypeDef invalid(void)
{
  IMUAttitude_Invalidate();
  return HAL_ERROR;
}

HAL_StatusTypeDef IMUAttitude_Update(const float gyro_body[3],
                                   const float accel_body[3], float dt_s)
{
  IMUAttitudeSample next = {0};
  float q[4], next_q[4], omega[3], up[3], measured_up[3]={0}, error[3]={0};
  float accel_norm_sq=0.0f, accel_norm, weight=0.0f;
  float kp=imu_attitude_kp, ki=imu_attitude_ki;
  float norm_error;
  uint32_t i;
  uint8_t was_initialized=initialized;
  if (gyro_body==NULL || accel_body==NULL || !finite_value(dt_s) ||
      dt_s<=0.0f || dt_s>IMU_ATTITUDE_MAX_DT_S ||
      !finite_value(kp) || !finite_value(ki) || kp<0.0f || ki<0.0f ||
      kp>20.0f || ki>20.0f) return invalid();
  for (i=0U;i<3U;++i) {
    if (!finite_value(gyro_body[i]) || !finite_value(accel_body[i])) return invalid();
    accel_norm_sq += accel_body[i]*accel_body[i];
  }
  if (!finite_value(accel_norm_sq)) return invalid();
  accel_norm=sqrtf(accel_norm_sq);
  if (accel_norm>1.0e-6f) {
    norm_error=fabsf(accel_norm/IMU_ATTITUDE_G_M_S2-1.0f);
    weight=clamp((IMU_ATTITUDE_ACCEL_REJECT_G-norm_error) /
                 (IMU_ATTITUDE_ACCEL_REJECT_G-IMU_ATTITUDE_ACCEL_FULL_TRUST_G),0.0f,1.0f);
    for (i=0U;i<3U;++i) measured_up[i]=accel_body[i]/accel_norm;
  }
  if (!was_initialized) {
    float roll,pitch,cr,sr,cp,sp;
    if (weight<=0.0f) return invalid();
    /* Euler roll/pitch from specific-force direction, yaw=0.
     * Works upright or inverted; it does not assume a level power-up pose.
     */
    roll=atan2f(measured_up[1],measured_up[2]);
    pitch=atan2f(-measured_up[0],sqrtf(measured_up[1]*measured_up[1]+
                                    measured_up[2]*measured_up[2]));
    cr=cosf(0.5f*roll); sr=sinf(0.5f*roll);
    cp=cosf(0.5f*pitch); sp=sinf(0.5f*pitch);
    q[0]=cr*cp; q[1]=sr*cp; q[2]=cr*sp; q[3]=-sr*sp;
    if (!normalize_quaternion(q)) return invalid();
    memset(integral_correction,0,sizeof(integral_correction));
    /* The first orientation is at the current sample time, so no integration
     * across a preceding, unknown interval on this first sample.
     */
  } else {
    memcpy(q,attitude_q,sizeof(q));
    up[0]=2.0f*(q[1]*q[3]-q[0]*q[2]);
    up[1]=2.0f*(q[0]*q[1]+q[2]*q[3]);
    up[2]=1.0f-2.0f*(q[1]*q[1]+q[2]*q[2]);
    if (weight>0.0f) {
      /* Measured up cross predicted up: correct sign for BODY->WORLD q. */
      error[0]=measured_up[1]*up[2]-measured_up[2]*up[1];
      error[1]=measured_up[2]*up[0]-measured_up[0]*up[2];
      error[2]=measured_up[0]*up[1]-measured_up[1]*up[0];
    } else {
      imu_attitude_accel_reject_count++;
    }
    for (i=0U;i<3U;++i) {
      if (ki<=0.0f) integral_correction[i]=0.0f;
      else if (weight>0.0f) {
        integral_correction[i]=clamp(integral_correction[i]+ki*weight*error[i]*dt_s,
                                     -IMU_ATTITUDE_INTEGRAL_LIMIT_RAD_S,
                                     IMU_ATTITUDE_INTEGRAL_LIMIT_RAD_S);
      }
      omega[i]=gyro_body[i]+kp*weight*error[i]+integral_correction[i];
    }
    /* q <- q * exp(omega*dt/2). Uses the OLD q for every component. */
    {
      float speed_sq=omega[0]*omega[0]+omega[1]*omega[1]+omega[2]*omega[2];
      float speed,half_angle,s,dw,dx,dy,dz;
      if (!finite_value(speed_sq)) return invalid();
      speed=sqrtf(speed_sq);
      half_angle=0.5f*speed*dt_s;
      s=speed>1.0e-6f ? sinf(half_angle)/speed : 0.5f*dt_s;
      dw=cosf(half_angle); dx=omega[0]*s; dy=omega[1]*s; dz=omega[2]*s;
      next_q[0]=q[0]*dw-q[1]*dx-q[2]*dy-q[3]*dz;
      next_q[1]=q[0]*dx+q[1]*dw+q[2]*dz-q[3]*dy;
      next_q[2]=q[0]*dy-q[1]*dz+q[2]*dw+q[3]*dx;
      next_q[3]=q[0]*dz+q[1]*dy-q[2]*dx+q[3]*dw;
    }
    if (!normalize_quaternion(next_q)) return invalid();
    memcpy(q,next_q,sizeof(q));
  }

  memcpy(next.quaternion,q,sizeof(q));
  next.gravity[0]=2.0f*(q[0]*q[2]-q[1]*q[3]);
  next.gravity[1]=-2.0f*(q[0]*q[1]+q[2]*q[3]);
  next.gravity[2]=2.0f*(q[1]*q[1]+q[2]*q[2])-1.0f;
  next.accel_weight=weight;
  next.accel_norm_m_s2=accel_norm;
  next.dt_s=dt_s;
  next.last_rx_ms=HAL_GetTick();
  next.update_count=attitude_state.update_count+1U;
  next.valid=1U;
  memcpy(attitude_q,q,sizeof(q));
  initialized=1U;
  publish(&next);
  return HAL_OK;
}

HAL_StatusTypeDef IMUAttitude_GetState(IMUAttitudeSample *sample)
{
  uint32_t primask;
  if (sample==NULL) return HAL_ERROR;
  primask=__get_PRIMASK();
  __disable_irq();
  *sample=attitude_state;
  __set_PRIMASK(primask);
  return sample->valid && ((int32_t)(HAL_GetTick()-sample->last_rx_ms)<=(int32_t)IMU_ATTITUDE_MAX_AGE_MS)
         ? HAL_OK : HAL_ERROR;
}
