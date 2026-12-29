"""WLR STM32H723 达妙电机 ID 连接 & 故障诊断监控台 (Standalone Pro UI).

CMSIS-DAP SWD 非侵入式附着 (attach) 读取，不暂停、不复位主控。
"""
import ctypes
import math
import queue
import struct
import threading
import time
import tkinter as tk
from tkinter import filedialog, scrolledtext
from pathlib import Path

from elftools.elf.elffile import ELFFile
from pyocd.core.helpers import ConnectHelper

# Windows HiDPI 清晰渲染
try:
    ctypes.windll.shcore.SetProcessDpiAwareness(1)
except Exception:
    pass

def _default_elf_path() -> Path:
    base = Path(__file__).resolve().parent.parent / "01_STM32H723实机固件"
    for cand in (
        base / "release" / "WLR_Code.axf",
        base / "MDK-ARM" / "WLR_Code" / "WLR_Code.axf",
    ):
        if cand.exists():
            return cand
    return base / "release" / "WLR_Code.axf"


DEFAULT_ELF = _default_elf_path()

# 颜色主题 (Modern Carbon Slate)
C_BG       = "#0f131a"
C_PANEL    = "#171d27"
C_CARD     = "#1c2432"
C_CARD_IN  = "#141a24"
C_BORDER   = "#2a3548"
C_TEXT     = "#eef2f7"
C_SUB      = "#8b98ab"
C_CYAN     = "#38bdf8"
C_GREEN    = "#22c55e"
C_GREEN_BG = "#14532d"
C_AMBER    = "#f59e0b"
C_AMBER_BG = "#451a03"
C_RED      = "#ef4444"
C_RED_BG   = "#450a0a"
C_BLUE_BTN = "#2563eb"

MOTOR_NAMES = {
    1: ("ID 1  右轮", "DM-H6215"),
    2: ("ID 2  右髋1", "DM-4310"),
    3: ("ID 3  右髋2", "DM-4310"),
    4: ("ID 4  左轮", "DM-H6215"),
    5: ("ID 5  左髋1", "DM-4310"),
    6: ("ID 6  左髋2", "DM-4310"),
}

DM_ERR_MAP = {
    0x0: ("0 失能待机", "#94a3b8"),
    0x1: ("1 使能正常", "#22c55e"),
    0x8: ("8 超压保护", "#ef4444"),
    0x9: ("9 欠压保护", "#ef4444"),
    0xA: ("A 过流保护", "#ef4444"),
    0xB: ("B MOS过温", "#f59e0b"),
    0xC: ("C 线圈过温", "#f59e0b"),
    0xD: ("D 通讯丢失", "#ef4444"),
    0xE: ("E 过载保护", "#ef4444"),
}

ZERO_ERR_MAP = {
    0: "正常",
    8: "8: 电机使能超时",
    11: "11: 髋读取/运动学失败",
    12: "12: 电机掉线或报故障",
    13: "13: 归零跟踪超差",
    14: "14: 髋力矩/转速超限",
    17: "17: 目标角超出安全限位",
    18: "18: 髋角映射/轮心解算失败",
    20: "20: MIT 限幅保护",
}

SIX_ERR_MAP = {
    0: "正常",
    11: "11: 电机掉线/故障",
    12: "12: 姿态超限/倾倒保护",
    13: "13: 轮力矩/MIT保护",
    14: "14: 悬空/离地空转保护",
    15: "15: 轮速/轮矩守卫触发",
}

MODE_MAP = {0: "NORMAL", 1: "RECOVER", 2: "JUMP", 3: "STAIRS"}
AUTO_MAP = {0: "等待解锁", 1: "归零起立中", 2: "等直立确认", 3: "正常运行", 99: "启动失败"}


def load_symbols(elf_path: Path):
    syms, sizes = {}, {}
    with elf_path.open("rb") as f:
        elf = ELFFile(f)
        for s in elf.get_section_by_name(".symtab").iter_symbols():
            if s.name and s["st_value"] != 0:
                syms[s.name] = int(s["st_value"])
                sizes[s.name] = int(s["st_size"])
    return syms, sizes


def r_u32(t, sy, name, default=0):
    return t.read32(sy[name]) if name in sy else default


def r_f32(t, sy, name, default=0.0):
    if name not in sy:
        return default
    return struct.unpack("<f", struct.pack("<I", t.read32(sy[name])))[0]


def parse_motors_array(raw_bytes, stride):
    """Parse static DM_MotorEntry motors[7] (ARMCC stride = 48 bytes)."""
    out = {}
    for idx in range(1, 7):
        off = idx * stride
        chunk = raw_bytes[off : off + 48]
        bus, model, mode, _p0, can_id, fb_id, pmax, vmax, tmax = struct.unpack_from("<BBBBHHfff", chunk, 0)
        pos, vel, tq, err, valid, _p1, last_rx_ms, rx_cnt = struct.unpack_from("<fffBBHII", chunk, 20)
        reg = chunk[44]
        out[idx] = dict(
            bus=bus, model=model, mode=mode, can_id=can_id, fb_id=fb_id,
            tmax=tmax if tmax > 0.1 else (2.0 if idx in (1, 4) else 7.0),
            pos=pos, vel=vel, tq=tq, err=err, valid=valid,
            last_rx_ms=last_rx_ms, rx_cnt=rx_cnt, reg=reg,
        )
    return out


class SwdWorker(threading.Thread):
    def __init__(self, elf_path: Path, out_q: queue.Queue, stop_ev: threading.Event):
        super().__init__(daemon=True)
        self.elf_path = elf_path
        self.out_q = out_q
        self.stop_ev = stop_ev

    def run(self):
        try:
            sy, sz = load_symbols(self.elf_path)
        except Exception as e:
            self.out_q.put(("error", f"读取 AXF 符号表失败: {e}"))
            return

        if "motors" not in sy or sz.get("motors", 0) < 7 * 48:
            self.out_q.put(("error", "AXF 中未找到 motors[7] 符号，请确认选择了正确的 WLR_Code.axf"))
            return
        stride = sz["motors"] // 7

        try:
            with ConnectHelper.session_with_chosen_probe(
                target_override="stm32h723xx",
                options={"connect_mode": "attach", "resume_on_disconnect": True},
            ) as session:
                t = session.target
                self.out_q.put(("connected", f"已连接 STM32H723 (符号表: {self.elf_path.name})"))
                prev_t = time.monotonic()
                prev_can1 = r_u32(t, sy, "dm_can1_rx_total")
                prev_can2 = r_u32(t, sy, "dm_can2_rx_total")
                prev_rx = {}

                while not self.stop_ev.is_set():
                    try:
                        now_mono = time.monotonic()
                        dt = max(0.02, now_mono - prev_t)
                        uw_tick = r_u32(t, sy, "uwTick")
                        raw_m = bytes(t.read_memory_block8(sy["motors"], sz["motors"]))
                        motors = parse_motors_array(raw_m, stride)

                        for idx, m in motors.items():
                            age = (uw_tick - m["last_rx_ms"]) & 0xFFFFFFFF if m["rx_cnt"] > 0 else uw_tick
                            if age > 0x80000000:
                                age = 0
                            m["age_ms"] = age
                            pr = prev_rx.get(idx, m["rx_cnt"])
                            m["hz"] = max(0.0, ((m["rx_cnt"] - pr) & 0xFFFFFFFF) / dt)
                            prev_rx[idx] = m["rx_cnt"]

                        can1 = r_u32(t, sy, "dm_can1_rx_total")
                        can2 = r_u32(t, sy, "dm_can2_rx_total")
                        can1_hz = max(0.0, ((can1 - prev_can1) & 0xFFFFFFFF) / dt)
                        can2_hz = max(0.0, ((can2 - prev_can2) & 0xFFFFFFFF) / dt)
                        prev_can1, prev_can2, prev_t = can1, can2, now_mono

                        crsf_ok, crsf_lq, crsf_rssi, ch6, ch7 = 0, 0, 0, -1.0, -1.0
                        if "crsf_state" in sy:
                            cb = bytes(t.read_memory_block8(sy["crsf_state"], 116))
                            crsf_ok, crsf_lq = cb[0], cb[2]
                            crsf_rssi = struct.unpack_from("<b", cb, 3)[0]
                            norms = struct.unpack_from("<10f", cb, 52)
                            ch6, ch7 = norms[5], norms[6]

                        pitch_deg, roll_deg = 0.0, 0.0
                        if "policy_frame_input" in sy:
                            g3 = struct.unpack("<3f", bytes(t.read_memory_block8(sy["policy_frame_input"] + 12, 12)))
                            if abs(g3[0]) + abs(g3[1]) + abs(g3[2]) > 0.1:
                                pitch_deg = math.degrees(math.atan2(g3[0], math.hypot(g3[1], g3[2])))
                                roll_deg = math.degrees(math.atan2(-g3[1], -g3[2]))

                        data = dict(
                            uw_tick=uw_tick, motors=motors,
                            can1=can1, can2=can2, can1_hz=can1_hz, can2_hz=can2_hz,
                            autostart=r_u32(t, sy, "policy_autostart_state"),
                            rc_arm=r_u32(t, sy, "rc_arm_latched"),
                            rc_mode=r_u32(t, sy, "rc_mode_select"),
                            zero_st=r_u32(t, sy, "policy_zero_pose_state"),
                            zero_err=r_u32(t, sy, "policy_zero_pose_error"),
                            zero_j=r_u32(t, sy, "policy_zero_guard_joint"),
                            six_st=r_u32(t, sy, "policy_six_state"),
                            six_err=r_u32(t, sy, "policy_six_error"),
                            six_rsn=r_u32(t, sy, "policy_six_reason"),
                            act_mode=r_u32(t, sy, "policy_active_mode"),
                            st_ph=r_u32(t, sy, "policy_stairs_phase"),
                            cmd_h=r_f32(t, sy, "policy_cmd_height_m"),
                            cmd_vx=r_f32(t, sy, "policy_cmd_vx_m_s"),
                            acc_norm=r_f32(t, sy, "imu_accel_norm_m_s2", 9.81),
                            pitch=pitch_deg, roll=roll_deg,
                            crsf_ok=crsf_ok, crsf_lq=crsf_lq, crsf_rssi=crsf_rssi, ch6=ch6, ch7=ch7,
                        )
                        self.out_q.put(("data", data))
                    except Exception as e:
                        self.out_q.put(("error", f"SWD 读取中断: {e}"))
                        break
                    time.sleep(0.085)
        except Exception as e:
            self.out_q.put(("error", f"无法连接 CMSIS-DAP（请检查插头或先关闭 Keil 调试）: {e}"))
        finally:
            self.out_q.put(("disconnected", "已断开"))


class MotorDiagApp(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("WLR 达妙电机 ID 连接 & 故障诊断监控台")
        self.geometry("1120x780")
        self.minsize(980, 700)
        self.configure(bg=C_BG)

        self.elf_path = DEFAULT_ELF
        self.q = queue.Queue()
        self.stop_ev = None
        self.worker = None
        self.drop_counts = {i: 0 for i in range(1, 7)}
        self.was_offline = {i: False for i in range(1, 7)}
        self.last_errs = {}

        self._build_ui()
        self.after(50, self._poll_queue)
        self.after(300, self.connect)

    def _mk_btn(self, parent, text, cmd, bg="#263144", fg="#e2e8f0"):
        return tk.Button(
            parent, text=text, command=cmd, bg=bg, fg=fg,
            activebackground="#334155", activeforeground="white",
            font=("Microsoft YaHei UI", 9, "bold"), relief="flat",
            padx=12, pady=4, cursor="hand2",
        )

    def _build_ui(self):
        # 1. 顶部标题与控制栏
        top = tk.Frame(self, bg=C_PANEL, pady=10, padx=16)
        top.pack(fill="x")
        title_box = tk.Frame(top, bg=C_PANEL)
        title_box.pack(side="left")
        tk.Label(title_box, text="WLR 6路达妙电机诊断监控台", font=("Microsoft YaHei UI", 14, "bold"),
                 fg=C_TEXT, bg=C_PANEL).pack(anchor="w")
        self.lbl_elf = tk.Label(title_box, text=f"AXF: {self.elf_path}", font=("Consolas", 8),
                                fg=C_SUB, bg=C_PANEL)
        self.lbl_elf.pack(anchor="w")

        self.btn_conn = self._mk_btn(top, "连接 SWD", self.toggle_conn, bg=C_BLUE_BTN, fg="white")
        self.btn_conn.pack(side="right", padx=(6, 0))
        self._mk_btn(top, "选择 AXF", self.pick_elf).pack(side="right", padx=4)
        self._mk_btn(top, "清零掉线", self.reset_drops).pack(side="right", padx=4)
        self._mk_btn(top, "清空日志", self.clear_log).pack(side="right", padx=4)

        self.pill_conn = tk.Label(top, text=" ● 未连接 ", font=("Microsoft YaHei UI", 9, "bold"),
                                  fg="#fecaca", bg=C_RED_BG, padx=10, pady=4)
        self.pill_conn.pack(side="right", padx=12)

        # 2. 顶部 3 宫格状态条 (CAN 总线 / IMU / CRSF 遥控)
        strip = tk.Frame(self, bg=C_BG, padx=14, pady=8)
        strip.pack(fill="x")
        for col in range(3):
            strip.columnconfigure(col, weight=1)

        def make_tile(col, title):
            f = tk.Frame(strip, bg=C_CARD, highlightbackground=C_BORDER, highlightthickness=1, padx=12, pady=8)
            f.grid(row=0, column=col, sticky="nsew", padx=5)
            tk.Label(f, text=title, font=("Microsoft YaHei UI", 9, "bold"), fg=C_SUB, bg=C_CARD, anchor="w").pack(fill="x")
            val = tk.Label(f, text="--", font=("Consolas", 10, "bold"), fg=C_TEXT, bg=C_CARD, anchor="w")
            val.pack(fill="x", pady=(3, 0))
            sub = tk.Label(f, text="--", font=("Microsoft YaHei UI", 9), fg=C_SUB, bg=C_CARD, anchor="w")
            sub.pack(fill="x", pady=(1, 0))
            return val, sub

        self.t_can_v, self.t_can_s = make_tile(0, "CAN1 / CAN2 总线实时帧率")
        self.t_imu_v, self.t_imu_s = make_tile(1, "IMU 机身姿态 & 合加速度")
        self.t_rc_v,  self.t_rc_s  = make_tile(2, "CRSF 遥控链路 & 开关状态")

        # 3. 6 路电机分组网格（右腿 ID 1~3 / 左腿 ID 4~6）
        body = tk.Frame(self, bg=C_BG, padx=14)
        body.pack(fill="x")
        self.cards = {}

        for row_idx, (sec_title, ids) in enumerate([("右侧腿部电机 (ID 1 ~ 3)", (1, 2, 3)),
                                                     ("左侧腿部电机 (ID 4 ~ 6)", (4, 5, 6))]):
            sec = tk.Frame(body, bg=C_BG)
            sec.pack(fill="x", pady=(2 if row_idx == 0 else 6, 2))
            tk.Label(sec, text=sec_title, font=("Microsoft YaHei UI", 9, "bold"),
                     fg=C_CYAN, bg=C_BG, anchor="w").pack(fill="x", padx=6, pady=(0, 3))
            row_f = tk.Frame(sec, bg=C_BG)
            row_f.pack(fill="x")
            for c_i, idx in enumerate(ids):
                row_f.columnconfigure(c_i, weight=1)
                outer = tk.Frame(row_f, bg=C_CARD, highlightbackground=C_BORDER, highlightthickness=1)
                outer.grid(row=0, column=c_i, sticky="nsew", padx=5)

                accent = tk.Frame(outer, bg="#475569", width=5)
                accent.pack(side="left", fill="y")

                inner = tk.Frame(outer, bg=C_CARD, padx=10, pady=8)
                inner.pack(side="left", fill="both", expand=True)

                # 卡片头部：电机名 + 状态徽章
                hdr = tk.Frame(inner, bg=C_CARD)
                hdr.pack(fill="x")
                name_main, name_model = MOTOR_NAMES[idx]
                tk.Label(hdr, text=name_main, font=("Microsoft YaHei UI", 11, "bold"),
                         fg=C_TEXT, bg=C_CARD).pack(side="left")
                tk.Label(hdr, text=f" {name_model}", font=("Consolas", 8),
                         fg=C_SUB, bg=C_CARD).pack(side="left", pady=(3, 0))
                st_lbl = tk.Label(hdr, text=" 等待 ", font=("Microsoft YaHei UI", 9, "bold"),
                                  fg="#e2e8f0", bg="#334155", padx=8, pady=1)
                st_lbl.pack(side="right")

                # 总线与达妙状态行
                bus_row = tk.Frame(inner, bg=C_CARD)
                bus_row.pack(fill="x", pady=(5, 2))
                bus_lbl = tk.Label(bus_row, text="CAN?  ESC=--  MST=--", font=("Consolas", 9),
                                   fg=C_SUB, bg=C_CARD)
                bus_lbl.pack(side="left")
                err_lbl = tk.Label(bus_row, text="--", font=("Microsoft YaHei UI", 9, "bold"),
                                   fg=C_SUB, bg=C_CARD)
                err_lbl.pack(side="right")

                # 数据指标区
                stat_box = tk.Frame(inner, bg=C_CARD_IN, padx=8, pady=5)
                stat_box.pack(fill="x", pady=(3, 4))
                comm_lbl = tk.Label(stat_box, text="延迟: -- ms   速率: -- Hz   掉线: 0 次",
                                    font=("Consolas", 9), fg="#cbd5e1", bg=C_CARD_IN, anchor="w")
                comm_lbl.pack(fill="x")
                val_lbl = tk.Label(stat_box, text="角度: --°   转速: -- r/s   力矩: -- Nm",
                                   font=("Consolas", 9), fg="#93c5fd", bg=C_CARD_IN, anchor="w")
                val_lbl.pack(fill="x", pady=(2, 0))

                # 力矩负载进度条
                bar_cv = tk.Canvas(inner, height=6, bg="#0b0f17", highlightthickness=0)
                bar_cv.pack(fill="x", pady=(2, 0))
                bar_rect = bar_cv.create_rectangle(0, 0, 0, 6, fill=C_CYAN, width=0)

                self.cards[idx] = dict(
                    outer=outer, accent=accent, st=st_lbl, bus=bus_lbl, err=err_lbl,
                    comm=comm_lbl, val=val_lbl, bar_cv=bar_cv, bar_rect=bar_rect,
                )

        # 4. 系统状态机 & 中文诊断横幅
        diag_box = tk.Frame(self, bg=C_CARD, highlightbackground=C_BORDER, highlightthickness=1, padx=14, pady=9)
        diag_box.pack(fill="x", padx=19, pady=(10, 6))
        self.lbl_fsm = tk.Label(diag_box, text="状态机: 等待连接 STM32H723...",
                                font=("Microsoft YaHei UI", 9, "bold"), fg="#cbd5e1", bg=C_CARD, anchor="w")
        self.lbl_fsm.pack(fill="x")
        self.lbl_advice = tk.Label(diag_box, text="诊断结论: 请插入 CMSIS-DAP 调试器并给主控上电",
                                   font=("Microsoft YaHei UI", 10, "bold"), fg=C_CYAN, bg=C_CARD, anchor="w")
        self.lbl_advice.pack(fill="x", pady=(4, 0))

        # 5. 底部彩色告警日志
        log_f = tk.Frame(self, bg=C_BG, padx=19)
        log_f.pack(fill="both", expand=True, pady=(2, 10))
        tk.Label(log_f, text="实时掉线 / 故障告警日志（晃动线束时观察此处与上方「掉线次数」）",
                 font=("Microsoft YaHei UI", 9, "bold"), fg=C_SUB, bg=C_BG, anchor="w").pack(fill="x", pady=(0, 3))
        self.txt_log = scrolledtext.ScrolledText(
            log_f, height=7, bg="#0a0e14", fg="#d1d5db",
            font=("Consolas", 9), relief="flat", insertbackground="white",
            highlightbackground=C_BORDER, highlightthickness=1,
        )
        self.txt_log.tag_config("err",  foreground="#f87171")
        self.txt_log.tag_config("ok",   foreground="#4ade80")
        self.txt_log.tag_config("info", foreground="#38bdf8")
        self.txt_log.pack(fill="both", expand=True)

    def log(self, msg, tag="info"):
        ts = time.strftime("%H:%M:%S")
        self.txt_log.insert("end", f"[{ts}] {msg}\n", tag)
        self.txt_log.see("end")

    def clear_log(self):
        self.txt_log.delete("1.0", "end")

    def reset_drops(self):
        for i in range(1, 7):
            self.drop_counts[i] = 0
        self.log("已清零全部 6 路电机的历史掉线计数。", "info")

    def pick_elf(self):
        p = filedialog.askopenfilename(
            title="选择 STM32 编译生成的 WLR_Code.axf",
            initialdir=str(self.elf_path.parent) if self.elf_path.parent.exists() else ".",
            filetypes=[("ARM ELF/AXF", "*.axf *.elf"), ("All files", "*.*")],
        )
        if p:
            self.elf_path = Path(p)
            self.lbl_elf.config(text=f"AXF: {self.elf_path}")
            self.log(f"已切换符号表文件: {self.elf_path}", "info")
            if self.worker and self.worker.is_alive():
                self.stop_ev.set()
                self.after(250, self.connect)

    def toggle_conn(self):
        if self.worker and self.worker.is_alive():
            self.stop_ev.set()
        else:
            self.connect()

    def connect(self):
        if self.worker and self.worker.is_alive():
            return
        if not self.elf_path.is_file():
            self.log(f"找不到符号表文件 {self.elf_path}，请点击「选择 AXF」指定路径。", "err")
            return
        self.stop_ev = threading.Event()
        self.worker = SwdWorker(self.elf_path, self.q, self.stop_ev)
        self.worker.start()
        self.pill_conn.config(text=" ● 连接中... ", fg="#fde68a", bg=C_AMBER_BG)
        self.btn_conn.config(text="断开 SWD", bg="#dc2626")

    def _poll_queue(self):
        try:
            while True:
                kind, payload = self.q.get_nowait()
                if kind == "connected":
                    self.pill_conn.config(text=" ● 已连接 (10Hz) ", fg="#bbf7d0", bg=C_GREEN_BG)
                    self.log(payload, "ok")
                elif kind == "disconnected":
                    self.pill_conn.config(text=" ● 未连接 ", fg="#fecaca", bg=C_RED_BG)
                    self.btn_conn.config(text="连接 SWD", bg=C_BLUE_BTN)
                elif kind == "error":
                    self.pill_conn.config(text=" ● 连接异常 ", fg="#fecaca", bg=C_RED_BG)
                    self.btn_conn.config(text="重新连接", bg=C_BLUE_BTN)
                    self.log(payload, "err")
                elif kind == "data":
                    self._render(payload)
        except queue.Empty:
            pass
        self.after(50, self._poll_queue)

    def _render(self, d):
        up_s = d["uw_tick"] / 1000.0
        self.t_can_v.config(text=f"CAN1: {d['can1_hz']:5.0f} Hz  |  CAN2: {d['can2_hz']:5.0f} Hz")
        self.t_can_s.config(text=f"累计包: CAN1={d['can1']}  CAN2={d['can2']}  (运行 {up_s:.0f}s)")

        self.t_imu_v.config(text=f"Pitch {d['pitch']:+5.1f}°   Roll {d['roll']:+5.1f}°")
        self.t_imu_s.config(text=f"合加速度 |a| = {d['acc_norm']:.2f} m/s²   (静止≈9.81)")

        ch7_s = "NORMAL(下)" if d["rc_mode"] == 0 else ("JUMP(中)" if d["rc_mode"] == 1 else "STAIRS(上)")
        self.t_rc_v.config(
            text=f"{'● 在线' if d['crsf_ok'] else '● 断联'}  LQ {d['crsf_lq']}%  {d['crsf_rssi']} dBm",
            fg=C_GREEN if d["crsf_ok"] else C_RED,
        )
        self.t_rc_s.config(text=f"CH6={'已解锁' if d['rc_arm'] else '未解锁'}({d['ch6']:+.2f})   CH7={ch7_s}")

        offline_ids, fault_ids = [], []
        for idx in range(1, 7):
            m = d["motors"][idx]
            c = self.cards[idx]
            age = m["age_ms"]
            is_off = (m["rx_cnt"] == 0) or (age >= 200)
            is_lag = (not is_off) and (age >= 30)
            m_name = MOTOR_NAMES[idx][0]

            if is_off and not self.was_offline[idx]:
                self.drop_counts[idx] += 1
                self.log(f"[掉线] {m_name} (CAN{m['bus']} ESC=0x{m['can_id']:02X}) 失联! age={age}ms", "err")
            elif (not is_off) and self.was_offline[idx]:
                self.log(f"[恢复] {m_name} 已重新上线 (rx={m['rx_cnt']})", "ok")
            self.was_offline[idx] = is_off

            if is_off:
                offline_ids.append(f"{m_name}")
                c["st"].config(text=" ● 掉线 ", bg=C_RED, fg="white")
                c["accent"].config(bg=C_RED)
                c["outer"].config(highlightbackground=C_RED)
            elif is_lag:
                c["st"].config(text=" ● 卡顿 ", bg=C_AMBER, fg="#111827")
                c["accent"].config(bg=C_AMBER)
                c["outer"].config(highlightbackground=C_AMBER)
            else:
                has_fault = m["err"] not in (0, 1)
                col = C_RED if has_fault else C_GREEN
                c["st"].config(text=" ● 故障 " if has_fault else " ● 在线 ", bg=col, fg="white" if has_fault else "#052e16")
                c["accent"].config(bg=col)
                c["outer"].config(highlightbackground=col if has_fault else C_BORDER)

            err_txt, err_col = DM_ERR_MAP.get(m["err"], (f"0x{m['err']:X} 未知故障", C_RED))
            if m["err"] not in (0, 1) and not is_off:
                fault_ids.append(f"{m_name}({err_txt})")
                if self.last_errs.get(f"m{idx}") != m["err"]:
                    self.log(f"[故障] {m_name} 报错: {err_txt}", "err")
            self.last_errs[f"m{idx}"] = m["err"]

            c["bus"].config(text=f"CAN{m['bus']}  ESC=0x{m['can_id']:02X}  MST=0x{m['fb_id']:02X}")
            c["err"].config(text=err_txt, fg=err_col)
            c["comm"].config(
                text=f"延迟:{age:5d}ms  速率:{m['hz']:4.0f}Hz  掉线:{self.drop_counts[idx]}次",
                fg=C_RED if (is_off or self.drop_counts[idx] > 0) else "#cbd5e1",
            )
            c["val"].config(text=f"角:{math.degrees(m['pos']):+6.1f}°  速:{m['vel']:+5.2f}r/s  矩:{m['tq']:+5.2f}Nm")

            # 更新力矩负载条
            cv = c["bar_cv"]
            w_cv = max(1, cv.winfo_width())
            ratio = min(1.0, abs(m["tq"]) / max(0.5, m["tmax"]))
            bar_col = C_RED if ratio > 0.85 else (C_AMBER if ratio > 0.55 else C_CYAN)
            cv.coords(c["bar_rect"], 0, 0, int(w_cv * ratio), 6)
            cv.itemconfig(c["bar_rect"], fill=bar_col)

        mode_s = MODE_MAP.get(d["act_mode"], str(d["act_mode"]))
        auto_s = AUTO_MAP.get(d["autostart"], str(d["autostart"]))
        z_err_s = ZERO_ERR_MAP.get(d["zero_err"], f"错误码 {d['zero_err']}")
        s_err_s = SIX_ERR_MAP.get(d["six_err"], f"错误码 {d['six_err']}")
        self.lbl_fsm.config(
            text=(
                f"模式: {mode_s} (STAIRS子态={d['st_ph']})  |  启动: {auto_s}  |  "
                f"归零: st={d['zero_st']} ({z_err_s}, j={d['zero_j']})  |  "
                f"六轴: st={d['six_st']} ({s_err_s}, rsn={d['six_rsn']})  |  "
                f"指令: h={d['cmd_h']*100:.1f}cm  vx={d['cmd_vx']:+.2f}m/s"
            )
        )

        if offline_ids:
            self.lbl_advice.config(
                text=f"⚠ 掉线告警：{'、'.join(offline_ids)} 无 CAN 反馈！请检查对应电机 CAN/供电插头，轻晃线束观察「掉线」计数。",
                fg=C_RED,
            )
        elif fault_ids:
            self.lbl_advice.config(text=f"⚠ 电机硬件故障：{'，'.join(fault_ids)}，请检查供电电压/温度/负载。", fg=C_RED)
        elif d["zero_err"] != 0:
            self.lbl_advice.config(text=f"⚠ 归零保护停机：{z_err_s}（关节 j={d['zero_j']}）", fg=C_AMBER)
        elif d["six_err"] != 0:
            self.lbl_advice.config(text=f"⚠ 运行保护停机：{s_err_s}（reason={d['six_rsn']}）", fg=C_AMBER)
        elif not d["rc_arm"]:
            self.lbl_advice.config(
                text="✔ 全部 6 路电机在线且无故障！当前为上电防误触锁定态，将 CH6 先拨下再拨上即可起立。",
                fg=C_CYAN,
            )
        else:
            self.lbl_advice.config(text="✔ 全部 6 路电机在线正常、无通信/硬件故障，系统运行正常！", fg=C_GREEN)

        for k_err, val_err, label in [("zero", d["zero_err"], z_err_s), ("six", d["six_err"], s_err_s)]:
            if val_err != 0 and self.last_errs.get(k_err) != val_err:
                self.log(f"[保护触发] {k_err}: {label}", "err")
            self.last_errs[k_err] = val_err


if __name__ == "__main__":
    app = MotorDiagApp()
    app.mainloop()
