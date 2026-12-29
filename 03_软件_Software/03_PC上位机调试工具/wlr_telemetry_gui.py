"""WLR STM32H723 实时遥测监控与波形示波器 (Standalone Pro UI).

通过 CMSIS-DAP SWD 非侵入式附着 (attach) 实时读取：
- 6 电机实时扭矩 [Nm] + 四髋力矩和 + 位置 [deg]
- 三轴机体加速度 ax/ay/az [m/s^2] + 合加速度 |a| + 去重力前向线加速度 lin_ax
- 左右轮速 [rad/s] + 前进轮速 w_fwd [rad/s] & 车速 v_fwd [m/s]
- 机身俯仰角 Pitch / 横滚角 Roll [deg]
- 4 路实时滚动波形 + 峰值保持 + 暂停回看 + 一键录制 CSV
"""
import csv
import ctypes
import datetime
import math
import queue
import struct
import threading
import time
import tkinter as tk
from collections import deque
from pathlib import Path
from tkinter import filedialog, messagebox

from elftools.elf.elffile import ELFFile
from pyocd.core.helpers import ConnectHelper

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
DEFAULT_CSV_DIR = Path(__file__).resolve().parent / "logs"

# Modern Carbon Slate Theme
C_BG      = "#0d1117"
C_PANEL   = "#161b22"
C_CARD    = "#1c2330"
C_BORDER  = "#2d3748"
C_TEXT    = "#eef2f7"
C_SUB     = "#8b98ab"
C_CYAN    = "#38bdf8"
C_GREEN   = "#22c55e"
C_AMBER   = "#f59e0b"
C_RED     = "#ef4444"
C_PURPLE  = "#c084fc"
C_PINK    = "#f472b6"
C_BLUE    = "#3b82f6"
C_GRID    = "#222b3a"


def load_symbols(elf_path: Path):
    syms, sizes = {}, {}
    with elf_path.open("rb") as f:
        elf = ELFFile(f)
        for s in elf.get_section_by_name(".symtab").iter_symbols():
            if s.name and s["st_value"] != 0:
                syms[s.name] = int(s["st_value"])
                sizes[s.name] = int(s["st_size"])
    return syms, sizes


def r_f32(t, sy, name, default=0.0):
    if name not in sy:
        return default
    return struct.unpack("<f", struct.pack("<I", t.read32(sy[name])))[0]


def r_u32(t, sy, name, default=0):
    return t.read32(sy[name]) if name in sy else default


def parse_motors(raw_bytes, stride):
    out = {}
    for idx in range(1, 7):
        off = idx * stride
        chunk = raw_bytes[off : off + 48]
        pos, vel, tq, err, valid = struct.unpack_from("<fffBB", chunk, 20)
        out[idx] = (pos, vel, tq, err, valid)
    return out


class SwdTelemetryWorker(threading.Thread):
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
        has_accel = "accel_state" in sy
        has_att = "attitude_state" in sy

        try:
            with ConnectHelper.session_with_chosen_probe(
                target_override="cortex_m",
                options={"connect_mode": "attach", "resume_on_disconnect": True, "frequency": 2000000},
            ) as session:
                t = session.board.target
                self.out_q.put(("connected", f"已连接 STM32H723 ({self.elf_path.name})"))
                t0 = time.monotonic()

                while not self.stop_ev.is_set():
                    try:
                        now = time.monotonic() - t0
                        raw_m = bytes(t.read_memory_block8(sy["motors"], sz["motors"]))
                        m = parse_motors(raw_m, stride)

                        # 3-axis accel (BMI088_AccelSample: raw[3]=6B + pad 2B + m_s2[3]=12B)
                        bx = by = bz = 0.0
                        if has_accel:
                            ra = bytes(t.read_memory_block8(sy["accel_state"] + 8, 12))
                            sx, sy_a, sz_a = struct.unpack("<fff", ra)
                            # IMUFrame_SensorToBody: bx = +sy, by = -sx, bz = +sz
                            bx, by, bz = sy_a, -sx, sz_a

                        # Attitude gravity[3] (IMUAttitudeSample: quat[4]=16B + gravity[3]=12B)
                        gx, gy, gz = 0.0, 0.0, -1.0
                        if has_att:
                            rg = bytes(t.read_memory_block8(sy["attitude_state"] + 16, 12))
                            gx, gy, gz = struct.unpack("<fff", rg)

                        pitch_deg = math.degrees(math.atan2(gx, -gz)) if (gx != 0.0 or gz != 0.0) else 0.0
                        roll_deg = math.degrees(math.atan2(gy, -gz)) if (gy != 0.0 or gz != 0.0) else 0.0

                        a_norm = r_f32(t, sy, "imu_accel_norm_m_s2", math.sqrt(bx * bx + by * by + bz * bz))
                        lin_ax = r_f32(t, sy, "imu_lin_ax_m_s2", bx + 9.80665 * gx)
                        lin_ax_lpf = r_f32(t, sy, "imu_lin_ax_lpf", lin_ax)
                        cmd_h = r_f32(t, sy, "policy_cmd_height_m", 0.1613)
                        mode = r_u32(t, sy, "policy_active_mode", 0)
                        six_st = r_u32(t, sy, "policy_six_state", 0)
                        six_err = r_u32(t, sy, "policy_six_error", 0)

                        # IDs: 1=R_Wheel, 2=R_Hip1, 3=R_Hip2, 4=L_Wheel, 5=L_Hip1, 6=L_Hip2
                        w_r = m[1][1]
                        w_l = m[4][1]
                        w_fwd = 0.5 * (-w_l + w_r)
                        v_fwd = w_fwd * 0.04
                        htau_sum = abs(m[2][2]) + abs(m[3][2]) + abs(m[5][2]) + abs(m[6][2])

                        pkt = {
                            "t": now,
                            "ax": bx, "ay": by, "az": bz,
                            "a_norm": a_norm, "lin_ax": lin_ax, "lin_ax_lpf": lin_ax_lpf,
                            "pitch": pitch_deg, "roll": roll_deg,
                            "w_l": w_l, "w_r": w_r, "w_fwd": w_fwd, "v_fwd": v_fwd,
                            "tq": [m[i][2] for i in range(1, 7)],
                            "pos": [math.degrees(m[i][0]) for i in range(1, 7)],
                            "err": [m[i][3] for i in range(1, 7)],
                            "htau_sum": htau_sum,
                            "cmd_h": cmd_h * 100.0,
                            "mode": mode, "six_st": six_st, "six_err": six_err,
                        }
                        if self.out_q.qsize() > 60:
                            try:
                                self.out_q.get_nowait()
                            except queue.Empty:
                                pass
                        self.out_q.put(("data", pkt))
                    except Exception as e:
                        self.out_q.put(("warn", f"SWD 读取异常: {e}"))
                        time.sleep(0.15)
                        continue
                    time.sleep(0.020)  # ~35-45 Hz live stream
        except Exception as e:
            self.out_q.put(("error", f"SWD 连接失败（请检查 CMSIS-DAP 是否插好、Keil 是否占用了调试器）:\n{e}"))


class LiveScope(tk.Frame):
    """Lightweight smooth multi-channel oscilloscope on Tkinter Canvas."""

    def __init__(self, parent, title, unit, channels, y_min, y_max, max_pts=240):
        super().__init__(parent, bg=C_CARD, highlightbackground=C_BORDER, highlightthickness=1)
        self.title = title
        self.unit = unit
        self.channels = channels  # list of (key, label, color)
        self.y_min = y_min
        self.y_max = y_max
        self.max_pts = max_pts
        self.bufs = {k: deque(maxlen=max_pts) for k, _, _ in channels}

        hdr = tk.Frame(self, bg=C_CARD)
        hdr.pack(fill=tk.X, padx=8, pady=(5, 2))
        tk.Label(hdr, text=f"{title} [{unit}]", fg=C_TEXT, bg=C_CARD, font=("Microsoft YaHei UI", 9, "bold")).pack(side=tk.LEFT)

        self.val_lbls = {}
        for k, lbl, col in reversed(channels):
            vl = tk.Label(hdr, text=f"{lbl}: --", fg=col, bg=C_CARD, font=("Consolas", 9, "bold"))
            vl.pack(side=tk.RIGHT, padx=(8, 0))
            self.val_lbls[k] = (lbl, vl)

        self.canvas = tk.Canvas(self, bg=C_BG, height=132, highlightthickness=0)
        self.canvas.pack(fill=tk.BOTH, expand=True, padx=6, pady=(0, 6))

    def push(self, vals: dict):
        for k, _, _ in self.channels:
            v = vals.get(k, 0.0)
            self.bufs[k].append(v)
            lbl, widget = self.val_lbls[k]
            widget.config(text=f"{lbl}:{v:+6.2f}")

    def clear(self):
        for b in self.bufs.values():
            b.clear()
        self.redraw()

    def redraw(self):
        c = self.canvas
        w = max(200, c.winfo_width())
        h = max(80, c.winfo_height())
        c.delete("all")

        pad_l, pad_r, pad_t, pad_b = 44, 8, 8, 8
        pw = w - pad_l - pad_r
        ph = h - pad_t - pad_b
        yr = max(1e-6, self.y_max - self.y_min)

        # Horizontal grid + labels
        for i in range(5):
            frac = i / 4.0
            y = pad_t + ph * (1.0 - frac)
            yv = self.y_min + yr * frac
            c.create_line(pad_l, y, w - pad_r, y, fill=C_GRID, dash=(2, 3))
            c.create_text(pad_l - 4, y, text=f"{yv:+.0f}" if yr >= 10 else f"{yv:+.1f}",
                          fill=C_SUB, anchor=tk.E, font=("Consolas", 8))

        # Zero line if inside range
        if self.y_min < 0.0 < self.y_max:
            y0 = pad_t + ph * (1.0 - (0.0 - self.y_min) / yr)
            c.create_line(pad_l, y0, w - pad_r, y0, fill="#475569", width=1)

        # Plot each channel
        for k, _, col in self.channels:
            pts = self.bufs[k]
            n = len(pts)
            if n < 2:
                continue
            dx = pw / max(1, self.max_pts - 1)
            x_start = pad_l + (self.max_pts - n) * dx
            coords = []
            for idx, v in enumerate(pts):
                vc = max(self.y_min, min(self.y_max, v))
                x = x_start + idx * dx
                y = pad_t + ph * (1.0 - (vc - self.y_min) / yr)
                coords.extend((x, y))
            c.create_line(*coords, fill=col, width=1.6, smooth=False)


class TelemetryApp(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("WLR 轮腿机器人实时遥测监控台 (扭矩 / 三轴加速度 / 轮速 / 姿态)")
        self.geometry("1280x860")
        self.minsize(1060, 720)
        self.configure(bg=C_BG)

        self.elf_path = DEFAULT_ELF
        self.worker = None
        self.stop_ev = threading.Event()
        self.q = queue.Queue()
        self.paused = False
        self.recording = False
        self.csv_file = None
        self.csv_writer = None
        self.csv_path = None
        self.csv_rows = 0
        self.fps_cnt = 0
        self.fps_t0 = time.monotonic()

        self.peaks = {"a_norm": 0.0, "lin_ax": 0.0, "w_fwd": 0.0, "htau": 0.0, "pitch": 0.0}

        self._build_ui()
        self.protocol("WM_DELETE_WINDOW", self._on_close)
        self.after(30, self._poll)
        if self.elf_path.exists():
            self.after(200, self._connect)

    def _build_ui(self):
        # Top toolbar
        top = tk.Frame(self, bg=C_PANEL, highlightbackground=C_BORDER, highlightthickness=1)
        top.pack(fill=tk.X, padx=10, pady=(8, 6))

        self.lbl_status = tk.Label(top, text="● 未连接", fg=C_AMBER, bg=C_PANEL, font=("Microsoft YaHei UI", 10, "bold"))
        self.lbl_status.pack(side=tk.LEFT, padx=10, pady=8)

        self.lbl_rate = tk.Label(top, text="0 Hz | 模式: -- | 腿高: -- cm", fg=C_SUB, bg=C_PANEL, font=("Consolas", 9))
        self.lbl_rate.pack(side=tk.LEFT, padx=8)

        btn_cfg = dict(font=("Microsoft YaHei UI", 9, "bold"), relief=tk.FLAT, padx=10, pady=4, cursor="hand2")
        self.btn_conn = tk.Button(top, text="连接 SWD", bg=C_BLUE, fg="white", command=self._toggle_connect, **btn_cfg)
        self.btn_conn.pack(side=tk.RIGHT, padx=(4, 8), pady=6)

        self.btn_rec = tk.Button(top, text="开始录制 CSV", bg="#15803d", fg="white", command=self._toggle_record, **btn_cfg)
        self.btn_rec.pack(side=tk.RIGHT, padx=4, pady=6)

        self.btn_pause = tk.Button(top, text="暂停波形", bg="#334155", fg="white", command=self._toggle_pause, **btn_cfg)
        self.btn_pause.pack(side=tk.RIGHT, padx=4, pady=6)

        tk.Button(top, text="清空峰值", bg="#334155", fg="white", command=self._reset_peaks, **btn_cfg).pack(side=tk.RIGHT, padx=4, pady=6)
        tk.Button(top, text="选择 AXF", bg="#334155", fg="white", command=self._pick_elf, **btn_cfg).pack(side=tk.RIGHT, padx=4, pady=6)

        # Numeric KPI strip (4 cards)
        cards = tk.Frame(self, bg=C_BG)
        cards.pack(fill=tk.X, padx=10, pady=(0, 6))
        for i in range(4):
            cards.columnconfigure(i, weight=1, uniform="kpi")

        self.kpi_accel = self._make_card(cards, 0, "三轴加速度 & 冲击 [m/s²]", C_CYAN)
        self.kpi_wheel = self._make_card(cards, 1, "轮速 & 前进速度", C_GREEN)
        self.kpi_tq    = self._make_card(cards, 2, "6 电机实时扭矩 [Nm]", C_AMBER)
        self.kpi_att   = self._make_card(cards, 3, "姿态 & 峰值保持 (Peak)", C_PURPLE)

        # 2x2 Live Scopes
        grid = tk.Frame(self, bg=C_BG)
        grid.pack(fill=tk.BOTH, expand=True, padx=10, pady=(0, 8))
        grid.columnconfigure(0, weight=1, uniform="g")
        grid.columnconfigure(1, weight=1, uniform="g")
        grid.rowconfigure(0, weight=1, uniform="r")
        grid.rowconfigure(1, weight=1, uniform="r")

        self.sc_accel = LiveScope(
            grid, "三轴加速度 & 合加速度", "m/s²",
            [("ax", "ax", C_RED), ("ay", "ay", C_GREEN), ("az", "az", C_CYAN),
             ("a_norm", "|a|", C_AMBER), ("lin_ax_lpf", "lin_ax", C_PINK)],
            -25.0, 35.0,
        )
        self.sc_accel.grid(row=0, column=0, sticky="nsew", padx=(0, 4), pady=(0, 4))

        self.sc_wheel = LiveScope(
            grid, "双轮转速 & 前进轮速", "rad/s",
            [("w_fwd", "前进wf", C_CYAN), ("w_l", "左轮", C_GREEN), ("w_r", "右轮", C_AMBER)],
            -30.0, 30.0,
        )
        self.sc_wheel.grid(row=0, column=1, sticky="nsew", padx=(4, 0), pady=(0, 4))

        self.sc_tq = LiveScope(
            grid, "四髋力矩和 & 单关节扭矩", "Nm",
            [("htau_sum", "四髋和", C_RED), ("tq_rh1", "右髋1", C_CYAN), ("tq_rh2", "右髋2", C_BLUE),
             ("tq_lh1", "左髋1", C_GREEN), ("tq_lh2", "左髋2", C_AMBER), ("tq_rw", "右轮", C_PURPLE)],
            -6.0, 12.0,
        )
        self.sc_tq.grid(row=1, column=0, sticky="nsew", padx=(0, 4), pady=(4, 0))

        self.sc_att = LiveScope(
            grid, "机身俯仰 / 横滚角", "deg",
            [("pitch", "Pitch", C_AMBER), ("roll", "Roll", C_CYAN)],
            -45.0, 45.0,
        )
        self.sc_att.grid(row=1, column=1, sticky="nsew", padx=(4, 0), pady=(4, 0))

    def _make_card(self, parent, col, title, accent):
        f = tk.Frame(parent, bg=C_CARD, highlightbackground=C_BORDER, highlightthickness=1)
        f.grid(row=0, column=col, sticky="nsew", padx=(0 if col == 0 else 4, 0 if col == 3 else 4))
        tk.Label(f, text=title, fg=accent, bg=C_CARD, font=("Microsoft YaHei UI", 9, "bold")).pack(anchor=tk.W, padx=8, pady=(5, 2))
        lbl = tk.Label(f, text="--\n--\n--", fg=C_TEXT, bg=C_CARD, justify=tk.LEFT, font=("Consolas", 9))
        lbl.pack(anchor=tk.W, padx=8, pady=(0, 6))
        return lbl

    def _pick_elf(self):
        p = filedialog.askopenfilename(title="选择 WLR_Code.axf", filetypes=[("AXF/ELF", "*.axf *.elf"), ("All", "*.*")])
        if p:
            self.elf_path = Path(p)
            if self.worker and self.worker.is_alive():
                self._disconnect()
                self._connect()

    def _toggle_connect(self):
        if self.worker and self.worker.is_alive():
            self._disconnect()
        else:
            self._connect()

    def _connect(self):
        if not self.elf_path.exists():
            messagebox.showwarning("未找到 AXF", f"找不到符号表文件:\n{self.elf_path}\n请点击「选择 AXF」指定路径。")
            return
        self.stop_ev.clear()
        self.worker = SwdTelemetryWorker(self.elf_path, self.q, self.stop_ev)
        self.worker.start()
        self.lbl_status.config(text="● 正在连接 SWD...", fg=C_AMBER)
        self.btn_conn.config(text="断开 SWD", bg="#b91c1c")

    def _disconnect(self):
        self.stop_ev.set()
        self.worker = None
        self.lbl_status.config(text="● 已断开", fg=C_SUB)
        self.btn_conn.config(text="连接 SWD", bg=C_BLUE)

    def _toggle_pause(self):
        self.paused = not self.paused
        self.btn_pause.config(text="继续波形" if self.paused else "暂停波形",
                              bg=C_AMBER if self.paused else "#334155")

    def _reset_peaks(self):
        for k in self.peaks:
            self.peaks[k] = 0.0

    def _toggle_record(self):
        if not self.recording:
            DEFAULT_CSV_DIR.mkdir(parents=True, exist_ok=True)
            ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
            self.csv_path = DEFAULT_CSV_DIR / f"telemetry_{ts}.csv"
            self.csv_file = self.csv_path.open("w", newline="", encoding="utf-8")
            self.csv_writer = csv.writer(self.csv_file)
            self.csv_writer.writerow([
                "t_s", "ax", "ay", "az", "a_norm", "lin_ax", "lin_ax_lpf",
                "w_fwd", "v_fwd", "w_left", "w_right",
                "pitch_deg", "roll_deg", "htau_sum",
                "tq_rw", "tq_rh1", "tq_rh2", "tq_lw", "tq_lh1", "tq_lh2",
                "pos_rw", "pos_rh1", "pos_rh2", "pos_lw", "pos_lh1", "pos_lh2",
                "cmd_h_cm", "mode", "six_st", "six_err",
            ])
            self.csv_rows = 0
            self.recording = True
            self.btn_rec.config(text="停止录制 (0行)", bg=C_RED)
        else:
            self.recording = False
            if self.csv_file:
                self.csv_file.close()
                self.csv_file = None
                self.csv_writer = None
            self.btn_rec.config(text="开始录制 CSV", bg="#15803d")
            messagebox.showinfo("录制已保存", f"已保存 {self.csv_rows} 帧数据到:\n{self.csv_path}")

    def _poll(self):
        latest = None
        while True:
            try:
                kind, payload = self.q.get_nowait()
            except queue.Empty:
                break
            if kind == "connected":
                self.lbl_status.config(text=f"● {payload}", fg=C_GREEN)
            elif kind == "error":
                self.lbl_status.config(text="● 连接失败", fg=C_RED)
                self.btn_conn.config(text="连接 SWD", bg=C_BLUE)
                messagebox.showerror("SWD 连接错误", payload)
            elif kind == "warn":
                self.lbl_status.config(text=f"● {payload[:48]}", fg=C_AMBER)
            elif kind == "data":
                latest = payload
                self.fps_cnt += 1
                self._update_peaks(payload)
                if self.recording and self.csv_writer:
                    p = payload
                    self.csv_writer.writerow([
                        f"{p['t']:.4f}", f"{p['ax']:.3f}", f"{p['ay']:.3f}", f"{p['az']:.3f}",
                        f"{p['a_norm']:.3f}", f"{p['lin_ax']:.3f}", f"{p['lin_ax_lpf']:.3f}",
                        f"{p['w_fwd']:.3f}", f"{p['v_fwd']:.3f}", f"{p['w_l']:.3f}", f"{p['w_r']:.3f}",
                        f"{p['pitch']:.2f}", f"{p['roll']:.2f}", f"{p['htau_sum']:.3f}",
                        *[f"{x:.3f}" for x in p["tq"]],
                        *[f"{x:.2f}" for x in p["pos"]],
                        f"{p['cmd_h']:.2f}", p["mode"], p["six_st"], p["six_err"],
                    ])
                    self.csv_rows += 1
                if not self.paused:
                    self._push_scopes(payload)

        if latest is not None:
            self._update_cards(latest)
            if not self.paused:
                self.sc_accel.redraw()
                self.sc_wheel.redraw()
                self.sc_tq.redraw()
                self.sc_att.redraw()

        now = time.monotonic()
        if now - self.fps_t0 >= 0.5:
            hz = self.fps_cnt / (now - self.fps_t0)
            self.fps_cnt = 0
            self.fps_t0 = now
            if latest is not None:
                mnames = {0: "NORMAL", 1: "RECOVER", 2: "JUMP", 3: "STAIRS", 4: "CLIMB"}
                mn = mnames.get(latest["mode"], str(latest["mode"]))
                self.lbl_rate.config(text=f"{hz:4.1f} Hz | 模式:{mn} | 腿高:{latest['cmd_h']:.1f}cm | six_err:{latest['six_err']}")
            if self.recording:
                self.btn_rec.config(text=f"停止录制 ({self.csv_rows}行)")

        self.after(25, self._poll)

    def _update_peaks(self, p):
        self.peaks["a_norm"] = max(self.peaks["a_norm"], p["a_norm"])
        self.peaks["lin_ax"] = max(self.peaks["lin_ax"], abs(p["lin_ax_lpf"]))
        self.peaks["w_fwd"]  = max(self.peaks["w_fwd"], abs(p["w_fwd"]))
        self.peaks["htau"]   = max(self.peaks["htau"], p["htau_sum"])
        self.peaks["pitch"]  = max(self.peaks["pitch"], abs(p["pitch"]))

    def _push_scopes(self, p):
        self.sc_accel.push(p)
        self.sc_wheel.push(p)
        tq = p["tq"]
        self.sc_tq.push({
            "htau_sum": p["htau_sum"],
            "tq_rw": tq[0], "tq_rh1": tq[1], "tq_rh2": tq[2],
            "tq_lw": tq[3], "tq_lh1": tq[4], "tq_lh2": tq[5],
        })
        self.sc_att.push(p)

    def _update_cards(self, p):
        self.kpi_accel.config(text=(
            f"ax={p['ax']:+6.2f}  ay={p['ay']:+6.2f}  az={p['az']:+6.2f}\n"
            f"|a|={p['a_norm']:5.2f}  lin_ax={p['lin_ax']:+6.2f}\n"
            f"lin_ax_lpf={p['lin_ax_lpf']:+6.2f} m/s²"
        ))
        self.kpi_wheel.config(text=(
            f"前进 w_fwd = {p['w_fwd']:+6.2f} rad/s\n"
            f"车速 v_fwd = {p['v_fwd']:+6.2f} m/s\n"
            f"左轮={p['w_l']:+6.2f}  右轮={p['w_r']:+6.2f}"
        ))
        tq = p["tq"]
        self.kpi_tq.config(text=(
            f"四髋力矩和 = {p['htau_sum']:5.2f} Nm\n"
            f"右: 轮{tq[0]:+5.2f} 髋1{tq[1]:+5.2f} 髋2{tq[2]:+5.2f}\n"
            f"左: 轮{tq[3]:+5.2f} 髋1{tq[4]:+5.2f} 髋2{tq[5]:+5.2f}"
        ))
        self.kpi_att.config(text=(
            f"Pitch={p['pitch']:+6.2f}°  Roll={p['roll']:+6.2f}°\n"
            f"Peak |a|={self.peaks['a_norm']:5.1f}  |lin_ax|={self.peaks['lin_ax']:4.1f}\n"
            f"Peak wf={self.peaks['w_fwd']:4.1f}  四髋={self.peaks['htau']:4.1f}Nm"
        ))

    def _on_close(self):
        self.stop_ev.set()
        if self.csv_file:
            self.csv_file.close()
        self.destroy()


if __name__ == "__main__":
    app = TelemetryApp()
    app.mainloop()
