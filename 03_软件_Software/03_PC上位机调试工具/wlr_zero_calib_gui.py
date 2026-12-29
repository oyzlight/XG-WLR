"""WLR STM32H723 达妙电机一键失能 & 零点标定保存工具 (WLR_ZeroCalib).

通过 CMSIS-DAP SWD 非侵入式附着 STM32H723：
  1. 一键失能全部 6 颗电机并锁停自启（方便手动摆正折叠标定姿态）
  2. 一键对勾选的 DM-J4310 髋电机发送 0xFE 标定零点并写入电机 Flash 保存
  3. 一键清除故障码并恢复待机（仍需遥控 CH6 解锁起立）
"""
import ctypes
import math
import queue
import struct
import threading
import time
import tkinter as tk
from pathlib import Path
from tkinter import filedialog, messagebox, scrolledtext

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

C_BG       = "#0f131a"
C_PANEL    = "#171d27"
C_CARD     = "#1c2432"
C_BORDER   = "#2a3548"
C_TEXT     = "#eef2f7"
C_SUB      = "#8b98ab"
C_CYAN     = "#38bdf8"
C_GREEN    = "#22c55e"
C_AMBER    = "#f59e0b"
C_RED      = "#ef4444"
C_BLUE     = "#2563eb"

MOTOR_INFO = {
    2: ("ID 2  右髋 1 (前)", "DM-J4310", True),
    3: ("ID 3  右髋 2 (后)", "DM-J4310", True),
    5: ("ID 5  左髋 1 (前)", "DM-J4310", True),
    6: ("ID 6  左髋 2 (后)", "DM-J4310", True),
    1: ("ID 1  右轮",        "DM-H6215", False),
    4: ("ID 4  左轮",        "DM-H6215", False),
}

DM_ERR_MAP = {
    0x0: ("失能待机", "#94a3b8"),
    0x1: ("使能运行", "#22c55e"),
    0x8: ("超压保护", "#ef4444"),
    0x9: ("欠压保护", "#ef4444"),
    0xA: ("过流保护", "#ef4444"),
    0xB: ("MOS过温",  "#f59e0b"),
    0xC: ("线圈过温", "#f59e0b"),
    0xD: ("通讯丢失", "#ef4444"),
    0xE: ("过载保护", "#ef4444"),
}


def load_symbols(elf_path: Path):
    syms, sizes = {}, {}
    with elf_path.open("rb") as f:
        elf = ELFFile(f)
        sec = elf.get_section_by_name(".symtab")
        for s in sec.iter_symbols():
            if s.name:
                syms[s.name] = int(s["st_value"])
                sizes[s.name] = int(s["st_size"])
    return syms, sizes


def parse_motors(raw_bytes: bytes, stride: int):
    out = {}
    for idx in range(1, 7):
        off = idx * stride
        chunk = raw_bytes[off : off + 48]
        bus, model, mode, _p0, can_id, fb_id, pmax, vmax, tmax = struct.unpack_from("<BBBBHHfff", chunk, 0)
        pos, vel, tq, err, valid, _p1, last_rx_ms, rx_cnt = struct.unpack_from("<fffBBHII", chunk, 20)
        out[idx] = dict(
            bus=bus, model=model, mode=mode, can_id=can_id,
            pos=pos, vel=vel, tq=tq, err=err, valid=valid,
            last_rx_ms=last_rx_ms, rx_cnt=rx_cnt,
        )
    return out


class CalibWorker(threading.Thread):
    def __init__(self, elf_path: Path, cmd_q: queue.Queue, out_q: queue.Queue, stop_ev: threading.Event):
        super().__init__(daemon=True)
        self.elf_path = elf_path
        self.cmd_q = cmd_q
        self.out_q = out_q
        self.stop_ev = stop_ev

    def run(self):
        try:
            sy, sz = load_symbols(self.elf_path)
        except Exception as e:
            self.out_q.put(("error", f"读取 AXF 符号表失败: {e}"))
            return

        required = ("motors", "uwTick", "policy_calib_cmd", "policy_calib_status", "policy_calib_mask", "policy_calib_ok_mask")
        missing = [k for k in required if k not in sy]
        if missing:
            self.out_q.put((
                "error",
                f"当前 AXF 缺少标定邮箱符号 {missing}，请先烧录包含标定邮箱的新固件！",
            ))
            return

        stride = sz["motors"] // 7
        try:
            with ConnectHelper.session_with_chosen_probe(
                target_override="stm32h723xx",
                options={"connect_mode": "attach", "resume_on_disconnect": True, "frequency": 1000000},
            ) as session:
                t = session.target
                self.out_q.put(("connected", f"已连接 STM32H723 ({self.elf_path.name}, SWD 1MHz)"))
                while not self.stop_ev.is_set():
                    # 1. 处理 UI 发来的命令
                    try:
                        while True:
                            cmd_type, payload = self.cmd_q.get_nowait()
                            self._exec_cmd(t, sy, cmd_type, payload)
                    except queue.Empty:
                        pass

                    # 2. 轮询 6 电机实时状态
                    try:
                        uw_tick = t.read32(sy["uwTick"])
                        raw_m = bytes(t.read_memory_block8(sy["motors"], sz["motors"]))
                        motors = parse_motors(raw_m, stride)
                        for m in motors.values():
                            age = (uw_tick - m["last_rx_ms"]) & 0xFFFFFFFF if m["rx_cnt"] > 0 else 99999
                            if age > 0x80000000:
                                age = 0
                            m["age_ms"] = age
                        z_err = t.read32(sy["policy_zero_pose_error"]) if "policy_zero_pose_error" in sy else 0
                        s_err = t.read32(sy["policy_six_error"]) if "policy_six_error" in sy else 0
                        auto_en = t.read32(sy["policy_autostart_enable"]) if "policy_autostart_enable" in sy else 0
                        self.out_q.put(("data", dict(motors=motors, z_err=z_err, s_err=s_err, auto_en=auto_en)))
                    except Exception as e:
                        self.out_q.put(("error", f"SWD 读取中断: {e}"))
                        break
                    time.sleep(0.08)
        except Exception as e:
            self.out_q.put(("error", f"无法连接 CMSIS-DAP（请检查插头或先关闭 Keil/其他监测工具）: {e}"))

    def _exec_cmd(self, t, sy, cmd_type: str, payload):
        if cmd_type == "disable":
            self.out_q.put(("log", ">>> 下发 [一键失能全部 6 电机] 命令..."))
            t.write32(sy["policy_calib_status"], 0)
            t.write32(sy["policy_calib_cmd"], 1)
            st = self._wait_done(t, sy, timeout_s=1.5)
            if st == 2:
                self.out_q.put(("log", "[成功] 6 颗电机已全部失能并锁定自启，现在可以手动摆正双腿到标定位置。"))
            else:
                self.out_q.put(("log", f"[警告] 失能命令返回状态={st}，请确认各电机显示为 [失能待机]。"))

        elif cmd_type == "save_zero":
            mask = int(payload)
            ids = [i for i in (2, 3, 5, 6) if (mask & (1 << i))]
            self.out_q.put(("log", f">>> 下发 [标定零点并保存 0xFE] 到电机 ID={ids} (mask=0x{mask:02X})..."))
            t.write32(sy["policy_calib_status"], 0)
            t.write32(sy["policy_calib_mask"], mask)
            t.write32(sy["policy_calib_cmd"], 2)
            st = self._wait_done(t, sy, timeout_s=1.5)
            ok_mask = t.read32(sy["policy_calib_ok_mask"])
            ok_ids = [i for i in ids if (ok_mask & (1 << i))]
            fail_ids = [i for i in ids if not (ok_mask & (1 << i))]
            if st == 2 and not fail_ids:
                self.out_q.put(("log", f"[成功] 电机 ID={ok_ids} 零点已写入 Flash 保存！请观察上方角度已归 0.00°。"))
            else:
                self.out_q.put(("log", f"[失败] 成功={ok_ids}, 失败={fail_ids}（请先点击①一键失能，并确认电机在线且为失能状态）。"))

        elif cmd_type == "resume":
            self.out_q.put(("log", ">>> 下发 [清除故障码并恢复待机] 命令..."))
            t.write32(sy["policy_calib_status"], 0)
            t.write32(sy["policy_calib_cmd"], 3)
            st = self._wait_done(t, sy, timeout_s=1.0)
            if st == 2:
                self.out_q.put(("log", "[成功] 已清除旧故障码并恢复正常待机（遥控器 CH6 解锁即可正常起立）。"))
            else:
                self.out_q.put(("log", f"[警告] 恢复命令返回状态={st}。"))

    def _wait_done(self, t, sy, timeout_s=1.5):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout_s:
            cmd_left = t.read32(sy["policy_calib_cmd"])
            st = t.read32(sy["policy_calib_status"])
            if cmd_left == 0 and st in (2, 3):
                return st
            time.sleep(0.03)
        return t.read32(sy["policy_calib_status"])


class ZeroCalibApp:
    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("WLR 达妙电机一键失能 & 零点标定保存工具")
        self.root.geometry("860x660")
        self.root.configure(bg=C_BG)
        self.root.minsize(820, 620)

        self.elf_path = DEFAULT_ELF
        self.cmd_q = queue.Queue()
        self.out_q = queue.Queue()
        self.stop_ev = threading.Event()
        self.worker = None
        self.connected = False
        self.hip_vars = {}
        self.cards = {}

        self._build_ui()
        self._poll_ui()
        self.root.after(200, self.connect)
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)

    def _build_ui(self):
        # 顶栏
        top = tk.Frame(self.root, bg=C_PANEL, height=56)
        top.pack(fill="x", padx=12, pady=(10, 6))
        top.pack_propagate(False)

        tk.Label(top, text="WLR 零点标定 & 电机失能控制台", bg=C_PANEL, fg=C_TEXT,
                 font=("Microsoft YaHei UI", 13, "bold")).pack(side="left", padx=14)

        self.lbl_conn = tk.Label(top, text="● 未连接", bg=C_PANEL, fg=C_AMBER,
                                 font=("Microsoft YaHei UI", 10, "bold"))
        self.lbl_conn.pack(side="left", padx=12)

        tk.Button(top, text="重连 SWD", command=self.reconnect, bg=C_BLUE, fg="white",
                  relief="flat", padx=12, pady=4, font=("Microsoft YaHei UI", 9, "bold"),
                  cursor="hand2").pack(side="right", padx=10)
        tk.Button(top, text="选择 AXF", command=self.pick_elf, bg=C_CARD, fg=C_TEXT,
                  relief="flat", padx=10, pady=4, font=("Microsoft YaHei UI", 9),
                  cursor="hand2").pack(side="right", padx=4)

        # 操作指引条
        guide = tk.Frame(self.root, bg="#142033", highlightbackground="#264066", highlightthickness=1)
        guide.pack(fill="x", padx=12, pady=4)
        tk.Label(
            guide,
            text="标准标定流程：  ① 点击 [一键失能全部电机]  →  ② 手动把双腿摆到折叠机械零点姿态  →  ③ 点击 [标定零点并保存]  →  ④ 点击 [恢复正常待机]",
            bg="#142033", fg="#bae6fd", font=("Microsoft YaHei UI", 9, "bold"), pady=8
        ).pack(anchor="w", padx=12)

        # 6 电机实时卡片 (2 列 x 3 行)
        grid = tk.Frame(self.root, bg=C_BG)
        grid.pack(fill="x", padx=12, pady=6)
        order = [2, 5, 3, 6, 1, 4]
        for idx_pos, mid in enumerate(order):
            r, c = divmod(idx_pos, 2)
            grid.columnconfigure(c, weight=1)
            name, model, is_hip = MOTOR_INFO[mid]
            card = tk.Frame(grid, bg=C_CARD, highlightbackground=C_BORDER, highlightthickness=1)
            card.grid(row=r, column=c, sticky="nsew", padx=5, pady=5)

            hdr = tk.Frame(card, bg=C_CARD)
            hdr.pack(fill="x", padx=10, pady=(8, 2))
            if is_hip:
                var = tk.BooleanVar(value=True)
                self.hip_vars[mid] = var
                tk.Checkbutton(hdr, text=name, variable=var, bg=C_CARD, fg=C_TEXT,
                               selectcolor=C_BG, activebackground=C_CARD, activeforeground=C_TEXT,
                               font=("Microsoft YaHei UI", 10, "bold")).pack(side="left")
            else:
                tk.Label(hdr, text=f"  {name} (仅监测)", bg=C_CARD, fg=C_SUB,
                         font=("Microsoft YaHei UI", 10, "bold")).pack(side="left")
            lbl_st = tk.Label(hdr, text="离线", bg=C_CARD, fg=C_SUB, font=("Microsoft YaHei UI", 9, "bold"))
            lbl_st.pack(side="right")

            body = tk.Frame(card, bg=C_CARD)
            body.pack(fill="x", padx=14, pady=(2, 8))
            lbl_deg = tk.Label(body, text="--.-- °", bg=C_CARD, fg=C_CYAN,
                               font=("Consolas", 16, "bold"))
            lbl_deg.pack(side="left")
            lbl_rad = tk.Label(body, text="(--.--- rad | -- Nm)", bg=C_CARD, fg=C_SUB,
                               font=("Consolas", 9))
            lbl_rad.pack(side="right", pady=(6, 0))
            self.cards[mid] = (lbl_st, lbl_deg, lbl_rad)

        # 三大核心操作按钮
        btns = tk.Frame(self.root, bg=C_BG)
        btns.pack(fill="x", padx=12, pady=8)
        for i in range(3):
            btns.columnconfigure(i, weight=1)

        self.btn_disable = tk.Button(
            btns, text="① 一键失能全部电机", command=self.on_disable,
            bg="#b91c1c", fg="white", activebackground="#dc2626", activeforeground="white",
            relief="flat", height=2, font=("Microsoft YaHei UI", 11, "bold"), cursor="hand2"
        )
        self.btn_disable.grid(row=0, column=0, sticky="ew", padx=5)

        self.btn_calib = tk.Button(
            btns, text="② 标定零点并保存 (0xFE)", command=self.on_save_zero,
            bg="#d97706", fg="white", activebackground="#f59e0b", activeforeground="white",
            relief="flat", height=2, font=("Microsoft YaHei UI", 11, "bold"), cursor="hand2"
        )
        self.btn_calib.grid(row=0, column=1, sticky="ew", padx=5)

        self.btn_resume = tk.Button(
            btns, text="③ 清除故障并恢复待机", command=self.on_resume,
            bg="#15803d", fg="white", activebackground="#16a34a", activeforeground="white",
            relief="flat", height=2, font=("Microsoft YaHei UI", 11, "bold"), cursor="hand2"
        )
        self.btn_resume.grid(row=0, column=2, sticky="ew", padx=5)

        # 状态摘要行
        self.lbl_sys = tk.Label(self.root, text="系统状态：等待连接...", bg=C_BG, fg=C_SUB,
                                font=("Microsoft YaHei UI", 9))
        self.lbl_sys.pack(anchor="w", padx=16, pady=(0, 4))

        # 日志框
        self.log_box = scrolledtext.ScrolledText(
            self.root, bg=C_PANEL, fg=C_TEXT, insertbackground=C_TEXT,
            font=("Consolas", 9), height=10, relief="flat", bd=6
        )
        self.log_box.pack(fill="both", expand=True, padx=12, pady=(0, 12))

    def log(self, msg: str):
        ts = time.strftime("%H:%M:%S")
        self.log_box.insert("end", f"[{ts}] {msg}\n")
        self.log_box.see("end")

    def pick_elf(self):
        p = filedialog.askopenfilename(title="选择 WLR_Code.axf", filetypes=[("AXF/ELF", "*.axf;*.elf"), ("All", "*.*")])
        if p:
            self.elf_path = Path(p)
            self.log(f"已切换符号表: {self.elf_path}")
            self.reconnect()

    def connect(self):
        if not self.elf_path.exists():
            self.log(f"[错误] 未找到默认符号表: {self.elf_path}，请点击右上角 [选择 AXF]。")
            return
        self.stop_ev.clear()
        self.worker = CalibWorker(self.elf_path, self.cmd_q, self.out_q, self.stop_ev)
        self.worker.start()

    def reconnect(self):
        self.stop_ev.set()
        self.connected = False
        self.lbl_conn.config(text="● 重连中...", fg=C_AMBER)
        self.root.after(250, self.connect)

    def on_disable(self):
        if not self.connected:
            messagebox.showwarning("未连接", "请先连接 CMSIS-DAP SWD！")
            return
        self.cmd_q.put(("disable", None))

    def on_save_zero(self):
        if not self.connected:
            messagebox.showwarning("未连接", "请先连接 CMSIS-DAP SWD！")
            return
        mask = 0
        chosen = []
        for mid, var in self.hip_vars.items():
            if var.get():
                mask |= (1 << mid)
                chosen.append(mid)
        if mask == 0:
            messagebox.showwarning("未勾选电机", "请至少勾选一颗 DM-J4310 髋电机！")
            return
        ok = messagebox.askyesno(
            "确认写入零点到电机 Flash",
            f"确认将当前机械姿态作为电机 ID={chosen} 的零点并写入电机 Flash？\n\n"
            "请确认：\n1. 所有电机已处于 [失能待机] 状态\n2. 双腿已准确摆放到标准折叠标定位置",
        )
        if ok:
            self.cmd_q.put(("save_zero", mask))

    def on_resume(self):
        if not self.connected:
            messagebox.showwarning("未连接", "请先连接 CMSIS-DAP SWD！")
            return
        self.cmd_q.put(("resume", None))

    def _poll_ui(self):
        try:
            while True:
                kind, payload = self.out_q.get_nowait()
                if kind == "connected":
                    self.connected = True
                    self.lbl_conn.config(text="● 已连接", fg=C_GREEN)
                    self.log(payload)
                elif kind == "error":
                    self.connected = False
                    self.lbl_conn.config(text="● 已断开", fg=C_RED)
                    self.log(payload)
                elif kind == "log":
                    self.log(payload)
                elif kind == "data":
                    self._update_cards(payload)
        except queue.Empty:
            pass
        self.root.after(80, self._poll_ui)

    def _update_cards(self, d: dict):
        motors = d["motors"]
        for mid, (lbl_st, lbl_deg, lbl_rad) in self.cards.items():
            m = motors[mid]
            online = (m["valid"] == 1 and m["age_ms"] < 200)
            if not online:
                lbl_st.config(text="离线/超时", fg=C_RED)
                lbl_deg.config(text="--.-- °", fg=C_SUB)
                lbl_rad.config(text="(--.--- rad)", fg=C_SUB)
            else:
                st_txt, st_col = DM_ERR_MAP.get(m["err"], (f"码0x{m['err']:X}", C_AMBER))
                lbl_st.config(text=st_txt, fg=st_col)
                deg = math.degrees(m["pos"])
                deg_col = C_GREEN if abs(deg) < 2.0 else (C_CYAN if abs(deg) < 90.0 else C_RED)
                lbl_deg.config(text=f"{deg:+7.2f} °", fg=deg_col)
                lbl_rad.config(text=f"({m['pos']:+.3f} rad | {m['tq']:+.2f} Nm)", fg=C_SUB)
        auto_str = "已锁定(标定模式)" if d["auto_en"] == 0 else "允许遥控解锁"
        self.lbl_sys.config(
            text=f"系统状态：自启={auto_str}   |   归零错误码={d['z_err']}   |   六电机错误码={d['s_err']}"
        )

    def on_close(self):
        self.stop_ev.set()
        self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()
    ZeroCalibApp(root)
    root.mainloop()
