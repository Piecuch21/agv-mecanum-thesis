import socket
import tkinter as tk
from tkinter import messagebox
import time
import math
import threading
import json
import os

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
LOG_DIR = os.path.join(BASE_DIR, "logs")
os.makedirs(LOG_DIR, exist_ok=True)
TRIM_FILE = os.path.join(BASE_DIR, "wheel_trim.json")

UDP_PORT = 4210
UDP_TELEMETRY_PORT = 4211
TELEMETRY_STALE_SEC = 1.5

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)


def load_trims() -> dict:
    default = {
        "trim_lp": 100,
        "trim_lt": 100,
        "trim_pp": 100,
        "trim_pt": 100,
        "speed_pct": 45,
        "swap_mode": "normal",
        "pid_kp": 0.18,
        "pid_ki": 0.90,
        "pid_kd": 0.012,
        "yaw_pid": True,
    }
    if os.path.exists(TRIM_FILE):
        try:
            with open(TRIM_FILE, "r", encoding="utf-8") as f:
                data = json.load(f)
                for k in default:
                    if k in data:
                        default[k] = data[k]
        except Exception:
            pass
    if default["swap_mode"] not in ("normal", "swap_left", "swap_right"):
        default["swap_mode"] = "normal"
    return default


def save_trims(data: dict) -> None:
    try:
        with open(TRIM_FILE, "w", encoding="utf-8") as f:
            json.dump(data, f, indent=2)
    except Exception:
        pass


class VirtualJoystick(tk.Canvas):
    def __init__(self, master, size=160, callback=None, label="", lock_y=False, **kwargs):
        super().__init__(master, width=size, height=size, bg="#111111", highlightthickness=1, highlightbackground="#2a2a2a", **kwargs)
        self.size = size
        self.cx, self.cy = size // 2, size // 2
        self.R, self.r = (size // 2) - 20, 17
        self.callback = callback
        self.lock_y = lock_y

        self.create_text(self.cx, 13, text=label, fill="#e5e7eb", font=("Consolas", 9, "bold"))

        if self.lock_y:
            self.create_line(self.cx - self.R, self.cy, self.cx + self.R, self.cy, fill="#2b2b2b", dash=(4, 4))
            self.create_rectangle(
                self.cx - self.R - self.r, self.cy - self.r,
                self.cx + self.R + self.r, self.cy + self.r,
                outline="#3f3f46", width=2
            )
        else:
            self.create_line(self.cx, self.cy - self.R, self.cx, self.cy + self.R, fill="#2b2b2b", dash=(4, 4))
            self.create_line(self.cx - self.R, self.cy, self.cx + self.R, self.cy, fill="#2b2b2b", dash=(4, 4))
            self.create_oval(
                self.cx - self.R, self.cy - self.R,
                self.cx + self.R, self.cy + self.R,
                outline="#3f3f46", width=2
            )

        self.knob = self.create_oval(
            self.cx - self.r, self.cy - self.r,
            self.cx + self.r, self.cy + self.r,
            fill="#22c55e", outline="#111111", width=1
        )
        self.bind("<B1-Motion>", self.drag)
        self.bind("<ButtonRelease-1>", self.release)

    def drag(self, event):
        x, y = event.x, event.y
        if self.lock_y:
            y = self.cy

        dist = math.hypot(x - self.cx, y - self.cy)
        if dist > self.R:
            x = self.cx + (x - self.cx) * self.R / dist
            y = self.cy + (y - self.cy) * self.R / dist

        if abs(x - self.cx) < 10:
            x = self.cx
        if abs(y - self.cy) < 10:
            y = self.cy

        if not self.lock_y:
            dx = x - self.cx
            dy = y - self.cy
            if abs(dx) > 15 and abs(dy) > 15 and abs(abs(dx) - abs(dy)) < 10:
                avg = (abs(dx) + abs(dy)) * 0.5
                x = self.cx + math.copysign(avg, dx)
                y = self.cy + math.copysign(avg, dy)

        self.coords(self.knob, x - self.r, y - self.r, x + self.r, y + self.r)
        if self.callback:
            self.callback((x - self.cx) / self.R, (self.cy - y) / self.R)

    def release(self, event):
        self.coords(self.knob, self.cx - self.r, self.cy - self.r, self.cx + self.r, self.cy + self.r)
        if self.callback:
            self.callback(0.0, 0.0)


class AGVCommander:
    def __init__(self, root):
        self.root = root
        self.init_ok = False
        self.root.title("AGV v2 MECANUM - ESP32-S3 BLDC")
        self.root.geometry("1080x660")
        self.root.configure(bg="#111111")

        self.listen_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        if hasattr(socket, "SO_EXCLUSIVEADDRUSE"):
            self.listen_sock.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
        self.listen_sock.settimeout(0.5)
        try:
            self.listen_sock.bind(("0.0.0.0", UDP_TELEMETRY_PORT))
        except OSError as exc:
            try:
                self.listen_sock.close()
            except Exception:
                pass
            self.root.withdraw()
            messagebox.showerror(
                "Okno AGV już działa",
                f"Inna instancja joystick_agv.py zajmuje już port UDP {UDP_TELEMETRY_PORT}.\n\n"
                f"Zamknij poprzednie okno przed uruchomieniem nowego.\n({exc})",
            )
            self.root.destroy()
            return

        self.cfg = load_trims()

        # --- GORNY PASEK ---
        top_bar = tk.Frame(root, bg="#181818", pady=6, padx=10)
        top_bar.pack(fill="x", padx=10, pady=(8, 4))

        tk.Label(top_bar, text="IP ESP32:", fg="#d4d4d8", bg="#181818", font=("Consolas", 10, "bold")).pack(side=tk.LEFT)
        self.ip_entry = tk.Entry(
            top_bar, font=("Consolas", 10, "bold"), width=14, justify="center",
            bg="#222222", fg="#e5e7eb", insertbackground="white", relief="flat"
        )
        self.ip_entry.insert(0, "Oczekuję...")
        self.ip_entry.pack(side=tk.LEFT, padx=(4, 8), ipady=2)

        self.link_label = tk.Label(
            top_bar, text="LINK: BRAK", fg="#f87171", bg="#181818", font=("Consolas", 9, "bold")
        )
        self.link_label.pack(side=tk.LEFT, padx=(0, 10))

        tk.Button(
            top_bar, text="ZAPISZ KALIBRACJĘ", bg="#15803d", fg="white", relief="flat",
            font=("Consolas", 9, "bold"), padx=8, pady=3, command=self.save_current_trims
        ).pack(side=tk.LEFT, padx=3)

        tk.Button(
            top_bar, text="STOP (SPACJA)", bg="#b91c1c", fg="white", relief="flat",
            font=("Consolas", 9, "bold"), padx=8, pady=3, command=self.emergency_stop
        ).pack(side=tk.LEFT, padx=3)

        self.cmd_label = tk.Label(
            top_bar, text="WYSYŁANE [LP, LT, PP, PT]: 0, 0, 0, 0",
            fg="#38bdf8", bg="#181818", font=("Consolas", 10, "bold")
        )
        self.cmd_label.pack(side=tk.RIGHT)

        # --- DWIE KOLUMNY: LEWA = STEROWANIE | PRAWA = FUNKCJE DODATKOWE ---
        cols = tk.Frame(root, bg="#111111")
        cols.pack(fill="both", expand=True, padx=10, pady=4)

        left_col = tk.Frame(cols, bg="#111111")
        left_col.pack(side=tk.LEFT, fill="both", expand=True, padx=(0, 5))

        right_col = tk.Frame(cols, bg="#111111")
        right_col.pack(side=tk.RIGHT, fill="both", expand=True, padx=(5, 0))

        # --- LEWA KOLUMNA: TYLKO STEROWANIE ---
        ctrl_frame = tk.LabelFrame(
            left_col, text="STEROWANIE", bg="#1b1b1b", fg="#e5e7eb",
            font=("Consolas", 10, "bold"), padx=10, pady=10
        )
        ctrl_frame.pack(fill="both", expand=True)

        joy_row = tk.Frame(ctrl_frame, bg="#1b1b1b")
        joy_row.pack(pady=(8, 12))

        self.joy_move = VirtualJoystick(
            joy_row, size=165, label="RUCH (Przód/Tył/Boki)", callback=self.on_move
        )
        self.joy_move.pack(side=tk.LEFT, padx=10)

        self.joy_rotate = VirtualJoystick(
            joy_row, size=165, label="TYLKO OBRÓT", lock_y=True, callback=self.on_rotate
        )
        self.joy_rotate.pack(side=tk.LEFT, padx=10)

        self.speed_slider = tk.Scale(
            ctrl_frame, from_=10, to=100, orient=tk.HORIZONTAL, bg="#1b1b1b", fg="#facc15",
            troughcolor="#2a2a2a", highlightthickness=0, label="Limit Prędkości / Mocy (%):",
            font=("Consolas", 9, "bold")
        )
        self.speed_slider.set(self.cfg["speed_pct"])
        self.speed_slider.pack(fill="x", pady=(4, 12))

        tk.Label(
            ctrl_frame,
            text="WASD / Strzałki = jazda (W+D = skos 45°) | Q/E = obrót | Spacja = STOP",
            bg="#1b1b1b", fg="#a1a1aa", font=("Consolas", 8, "bold")
        ).pack(anchor="w", pady=(4, 0))

        # --- PRAWA KOLUMNA: FUNKCJE DODATKOWE ---
        pid_frame = tk.LabelFrame(
            right_col, text="PID KÓŁ I STABILIZACJA KURSU (YAW)", bg="#1b1b1b", fg="#38bdf8",
            font=("Consolas", 9, "bold"), padx=8, pady=6
        )
        pid_frame.pack(fill="x", pady=(0, 6))

        pid_r1 = tk.Frame(pid_frame, bg="#1b1b1b")
        pid_r1.pack(fill="x")

        tk.Label(pid_r1, text="Kp:", bg="#1b1b1b", fg="#e5e7eb", font=("Consolas", 9, "bold")).pack(side=tk.LEFT)
        self.kp_entry = tk.Entry(pid_r1, width=6, bg="#111111", fg="#38bdf8", insertbackground="white", font=("Consolas", 9))
        self.kp_entry.insert(0, f"{float(self.cfg['pid_kp']):.3f}")
        self.kp_entry.pack(side=tk.LEFT, padx=(2, 6))

        tk.Label(pid_r1, text="Ki:", bg="#1b1b1b", fg="#e5e7eb", font=("Consolas", 9, "bold")).pack(side=tk.LEFT)
        self.ki_entry = tk.Entry(pid_r1, width=6, bg="#111111", fg="#38bdf8", insertbackground="white", font=("Consolas", 9))
        self.ki_entry.insert(0, f"{float(self.cfg['pid_ki']):.3f}")
        self.ki_entry.pack(side=tk.LEFT, padx=(2, 6))

        tk.Label(pid_r1, text="Kd:", bg="#1b1b1b", fg="#e5e7eb", font=("Consolas", 9, "bold")).pack(side=tk.LEFT)
        self.kd_entry = tk.Entry(pid_r1, width=7, bg="#111111", fg="#38bdf8", insertbackground="white", font=("Consolas", 9))
        self.kd_entry.insert(0, f"{float(self.cfg['pid_kd']):.4f}")
        self.kd_entry.pack(side=tk.LEFT, padx=(2, 8))

        tk.Button(
            pid_r1, text="WYŚLIJ PID", bg="#0369a1", fg="white", relief="flat",
            font=("Consolas", 8, "bold"), padx=6, pady=2, command=self.send_pid_gains
        ).pack(side=tk.LEFT, padx=2)
        tk.Button(
            pid_r1, text="DOMYŚLNE", bg="#3f3f46", fg="white", relief="flat",
            font=("Consolas", 8, "bold"), padx=6, pady=2, command=self.reset_pid_defaults
        ).pack(side=tk.LEFT, padx=2)

        pid_r2 = tk.Frame(pid_frame, bg="#1b1b1b")
        pid_r2.pack(fill="x", pady=(4, 0))

        self.yaw_pid_var = tk.BooleanVar(value=bool(self.cfg["yaw_pid"]))
        tk.Checkbutton(
            pid_r2, text="Stabilizacja kursu (Yaw PID)", variable=self.yaw_pid_var,
            command=self.send_yaw_toggle, bg="#1b1b1b", fg="#4ade80",
            selectcolor="#111111", activebackground="#1b1b1b", font=("Consolas", 9, "bold")
        ).pack(side=tk.LEFT)

        self.pid_status_label = tk.Label(
            pid_r2, text="ESP PID: oczekiwanie...", bg="#1b1b1b", fg="#a1a1aa", font=("Consolas", 8)
        )
        self.pid_status_label.pack(side=tk.RIGHT)

        # Balans kol + mapowanie
        cal_frame = tk.LabelFrame(
            right_col, text="BALANS KÓŁ (TRIM %) I MAPOWANIE", bg="#1b1b1b", fg="#facc15",
            font=("Consolas", 9, "bold"), padx=8, pady=6
        )
        cal_frame.pack(fill="x", pady=(0, 6))
        cal_frame.columnconfigure(0, weight=1)
        cal_frame.columnconfigure(1, weight=1)

        self.slider_lp = self.make_trim_slider(cal_frame, "LP [%]:", self.cfg["trim_lp"], 0, 0)
        self.slider_pp = self.make_trim_slider(cal_frame, "PP [%]:", self.cfg["trim_pp"], 0, 1)
        self.slider_lt = self.make_trim_slider(cal_frame, "LT [%]:", self.cfg["trim_lt"], 1, 0)
        self.slider_pt = self.make_trim_slider(cal_frame, "PT [%]:", self.cfg["trim_pt"], 1, 1)

        map_row = tk.Frame(cal_frame, bg="#1b1b1b")
        map_row.grid(row=2, column=0, columnspan=2, sticky="ew", pady=(4, 0))
        self.swap_mode = tk.StringVar(value=self.cfg["swap_mode"])
        for val, lbl in (
            ("normal", "Standard"),
            ("swap_left", "Zamień LP ↔ LT"),
            ("swap_right", "Zamień PP ↔ PT"),
        ):
            tk.Radiobutton(
                map_row, text=lbl, variable=self.swap_mode, value=val,
                command=self.calculate_kinematics,
                bg="#1b1b1b", fg="#e5e7eb", selectcolor="#111111", activebackground="#1b1b1b",
                font=("Consolas", 8, "bold")
            ).pack(side=tk.LEFT, padx=6)

        # Testy kanalow RAW
        self.test_frame = tk.LabelFrame(
            right_col, text="TESTY KANAŁÓW RAW (TRZYMAJ PRZYCISK)", bg="#1b1b1b", fg="#facc15",
            font=("Consolas", 9, "bold"), padx=8, pady=6
        )
        self.test_frame.pack(fill="x")
        self.test_frame.columnconfigure(0, weight=1)
        self.test_frame.columnconfigure(1, weight=1)

        dir_row = tk.Frame(self.test_frame, bg="#1b1b1b")
        dir_row.grid(row=0, column=0, columnspan=2, pady=(0, 3))
        self.test_dir = tk.IntVar(value=1)
        tk.Radiobutton(
            dir_row, text="PRZÓD (+)", variable=self.test_dir, value=1,
            bg="#1b1b1b", fg="#4ade80", selectcolor="#111111", activebackground="#1b1b1b",
            font=("Consolas", 8, "bold")
        ).pack(side=tk.LEFT, padx=8)
        tk.Radiobutton(
            dir_row, text="TYŁ (-)", variable=self.test_dir, value=-1,
            bg="#1b1b1b", fg="#f87171", selectcolor="#111111", activebackground="#1b1b1b",
            font=("Consolas", 8, "bold")
        ).pack(side=tk.LEFT, padx=8)

        self.test_lp = False
        self.test_pp = False
        self.test_lt = False
        self.test_pt = False
        self.test_bok_a = False
        self.test_bok_b = False
        self.seq_wheel = None
        self.seq_after_ids = []

        self.make_test_btn("TEST LP", "test_lp", 1, 0)
        self.make_test_btn("TEST PP", "test_pp", 1, 1)
        self.make_test_btn("TEST LT", "test_lt", 2, 0)
        self.make_test_btn("TEST PT", "test_pt", 2, 1)
        self.make_test_btn("BOK A (-, +, +, -)", "test_bok_a", 3, 0, bg="#3f6212")
        self.make_test_btn("BOK B (-, +, -, +)", "test_bok_b", 3, 1, bg="#92400e")

        self.seq_btn = tk.Button(
            self.test_frame, text="TEST PO KOLEI (LP → PP → LT → PT po 1.2s)",
            bg="#7c2d12", fg="white", relief="flat", font=("Consolas", 8, "bold"), pady=3,
            command=self.start_sequential_test
        )
        self.seq_btn.grid(row=4, column=0, columnspan=2, padx=4, pady=(4, 0), sticky="ew")

        # --- KLAWIATURA ---
        self.keys_pressed = set()
        root.bind("<KeyPress>", self.on_key_down)
        root.bind("<KeyRelease>", self.on_key_up)

        # --- ZMIENNE STANU ---
        self.joy_x, self.joy_y, self.joy_z = 0.0, 0.0, 0.0
        self.input_x, self.input_y, self.input_z = 0.0, 0.0, 0.0
        self.target_lp, self.target_lt, self.target_pp, self.target_pt = 0, 0, 0, 0
        self.cur_lp, self.cur_lt, self.cur_pp, self.cur_pt = 0, 0, 0, 0
        self.is_raw_test = False
        self.was_moving = False
        self.last_send_time = 0.0

        self.telemetry_lock = threading.Lock()
        self.odo_x, self.odo_y, self.odo_theta = 0.0, 0.0, 0.0
        self.fg_ticks = [0, 0, 0, 0]
        self.esp_pid = None
        self.esp_yaw = None
        self.pid_synced = False
        self.detected_ip = None
        self.last_telemetry_time = 0.0
        self.last_ui_update = 0.0
        self.running = True

        self.log_lock = threading.Lock()
        self.log_start = time.time()
        log_name = time.strftime("drive_log_%Y%m%d_%H%M%S.csv")
        self.log_path = os.path.join(LOG_DIR, log_name)
        self.log_file = open(self.log_path, "w", encoding="utf-8", buffering=1)
        self.log_file.write(
            "t_sec,x_m,y_m,theta_deg,cmd_lp,cmd_lt,cmd_pp,cmd_pt,fg_lp,fg_lt,fg_pp,fg_pt,speed_pct,swap_mode,event\n"
        )
        print(f"[LOG] zapisuje przejazd do: {self.log_path}")
        self.log_event = ""

        self.root.protocol("WM_DELETE_WINDOW", self.on_close)
        threading.Thread(target=self.udp_reader_thread, daemon=True).start()
        self.init_ok = True
        self.update_loop()

    def on_close(self):
        self.running = False
        try:
            self.send_udp(0, 0, 0, 0)
        except Exception:
            pass
        try:
            self.listen_sock.close()
        except Exception:
            pass
        with self.log_lock:
            try:
                self.log_file.close()
            except Exception:
                pass
        self.root.destroy()

    def save_current_trims(self):
        try:
            kp = float(self.kp_entry.get().replace(",", "."))
            ki = float(self.ki_entry.get().replace(",", "."))
            kd = float(self.kd_entry.get().replace(",", "."))
        except ValueError:
            kp = float(self.cfg["pid_kp"])
            ki = float(self.cfg["pid_ki"])
            kd = float(self.cfg["pid_kd"])
        data = {
            "trim_lp": self.slider_lp.get(),
            "trim_lt": self.slider_lt.get(),
            "trim_pp": self.slider_pp.get(),
            "trim_pt": self.slider_pt.get(),
            "speed_pct": self.speed_slider.get(),
            "swap_mode": self.swap_mode.get(),
            "pid_kp": kp,
            "pid_ki": ki,
            "pid_kd": kd,
            "yaw_pid": bool(self.yaw_pid_var.get()),
        }
        save_trims(data)
        self.log_event = "SAVE_TRIM"
        print(f"[KALIBRACJA ZAPISANA] -> {TRIM_FILE}: {data}")

    def on_key_down(self, event):
        if self.root.focus_get() in (self.ip_entry, self.kp_entry, self.ki_entry, self.kd_entry):
            return
        k = event.keysym.lower()
        if k == "space":
            self.emergency_stop()
        else:
            self.keys_pressed.add(k)

    def on_key_up(self, event):
        k = event.keysym.lower()
        self.keys_pressed.discard(k)

    def emergency_stop(self):
        self.cancel_sequential_test()
        self.keys_pressed.clear()
        self.joy_x = self.joy_y = self.joy_z = 0.0
        self.input_x = self.input_y = self.input_z = 0.0
        self.cur_lp = self.cur_lt = self.cur_pp = self.cur_pt = 0
        self.target_lp = self.target_lt = self.target_pp = self.target_pt = 0
        self.was_moving = False
        for _ in range(2):
            self.send_udp(0, 0, 0, 0)
        self.cmd_label.config(text="WYSYŁANE [LP, LT, PP, PT]: 0, 0, 0, 0")
        self.log_event = "EMERGENCY_STOP"

    def write_log_row(self, x, y, theta, fg, sent_cmds, event=""):
        try:
            t = time.time() - self.log_start
            with self.log_lock:
                self.log_file.write(
                    f"{t:.3f},{x:.4f},{y:.4f},{math.degrees(theta):.2f},"
                    f"{sent_cmds[0]},{sent_cmds[1]},{sent_cmds[2]},{sent_cmds[3]},"
                    f"{fg[0]},{fg[1]},{fg[2]},{fg[3]},"
                    f"{self.speed_slider.get()},{self.swap_mode.get()},{event}\n"
                )
        except Exception:
            pass

    def cancel_sequential_test(self):
        for aid in self.seq_after_ids:
            try:
                self.root.after_cancel(aid)
            except Exception:
                pass
        self.seq_after_ids = []
        self.seq_wheel = None
        self.seq_btn.config(text="TEST PO KOLEI (LP → PP → LT → PT po 1.2s)", bg="#7c2d12")

    def make_test_btn(self, text, var_name, row, col, bg="#1d4ed8"):
        btn = tk.Button(
            self.test_frame, text=text, bg=bg, fg="white", relief="flat",
            font=("Consolas", 8, "bold"), pady=3
        )
        btn.grid(row=row, column=col, padx=4, pady=2, sticky="ew")
        btn.bind("<ButtonPress-1>", lambda e, v=var_name: self.set_test(v, True))
        btn.bind("<ButtonRelease-1>", lambda e, v=var_name: self.set_test(v, False))

    def set_test(self, var_name, state):
        if state:
            self.cancel_sequential_test()
        setattr(self, var_name, state)
        self.calculate_kinematics()

    def start_sequential_test(self):
        self.cancel_sequential_test()
        order = [
            ("lp", "TEST: LEWY PRZÓD"),
            ("pp", "TEST: PRAWY PRZÓD"),
            ("lt", "TEST: LEWY TYŁ"),
            ("pt", "TEST: PRAWY TYŁ"),
        ]
        for idx, (wheel, label) in enumerate(order):
            aid = self.root.after(idx * 1200, lambda w=wheel, l=label: self._set_seq_step(w, l))
            self.seq_after_ids.append(aid)
        end_aid = self.root.after(
            len(order) * 1200,
            lambda: self._set_seq_step(None, "TEST PO KOLEI (LP → PP → LT → PT po 1.2s)")
        )
        self.seq_after_ids.append(end_aid)

    def _set_seq_step(self, wheel, label):
        self.seq_wheel = wheel
        self.seq_btn.config(text=label, bg="#b45309" if wheel else "#7c2d12")

    def make_trim_slider(self, parent, label, val, row, col):
        s = tk.Scale(
            parent, from_=50, to=120, orient=tk.HORIZONTAL, bg="#1b1b1b", fg="#38bdf8",
            troughcolor="#2a2a2a", highlightthickness=0, label=label,
            length=180, font=("Consolas", 8, "bold")
        )
        s.set(val)
        s.grid(row=row, column=col, padx=4, pady=1, sticky="ew")
        return s

    def send_raw_cmd(self, text: str):
        ip = self.ip_entry.get().strip()
        target = ip if (ip and ip != "Oczekuję...") else "255.255.255.255"
        try:
            sock.sendto(text.encode("utf-8"), (target, UDP_PORT))
        except Exception:
            pass

    def send_pid_gains(self, silent=False):
        try:
            kp = float(self.kp_entry.get().replace(",", "."))
            ki = float(self.ki_entry.get().replace(",", "."))
            kd = float(self.kd_entry.get().replace(",", "."))
        except ValueError:
            if not silent:
                messagebox.showerror("Błąd PID", "Wpisz poprawne liczby dla Kp, Ki i Kd.")
            return
        if not (0.0 <= kp <= 5.0 and 0.0 <= ki <= 20.0 and 0.0 <= kd <= 1.0):
            if not silent:
                messagebox.showerror("Zakres PID", "Dozwolone zakresy: Kp [0..5], Ki [0..20], Kd [0..1].")
            return
        cmd = f"PID,{kp:.3f},{ki:.3f},{kd:.4f}"
        self.send_raw_cmd(cmd)
        self.log_event = "SET_PID"
        print(f"[PID] wyslano -> {cmd}")

    def reset_pid_defaults(self):
        self.kp_entry.delete(0, tk.END)
        self.kp_entry.insert(0, "0.180")
        self.ki_entry.delete(0, tk.END)
        self.ki_entry.insert(0, "0.900")
        self.kd_entry.delete(0, tk.END)
        self.kd_entry.insert(0, "0.0120")
        self.send_pid_gains()

    def send_yaw_toggle(self):
        en = 1 if self.yaw_pid_var.get() else 0
        self.send_raw_cmd(f"YAW,{en}")
        self.log_event = "SET_YAW"
        print(f"[YAW] wyslano -> YAW,{en}")

    def send_udp(self, lp, lt, pp, pt):
        ip = self.ip_entry.get().strip()
        wiadomosc = f"{lp},{lt},{pp},{pt}".encode()
        try:
            if ip and ip != "Oczekuję...":
                sock.sendto(wiadomosc, (ip, UDP_PORT))
            else:
                sock.sendto(wiadomosc, ("255.255.255.255", UDP_PORT))
        except Exception:
            pass

    def on_move(self, x, y):
        self.joy_x = x
        self.joy_y = y
        self.calculate_kinematics()

    def on_rotate(self, x, y):
        self.joy_z = x
        self.calculate_kinematics()

    def _poll_keyboard(self):
        kx, ky, kz = 0.0, 0.0, 0.0
        if "w" in self.keys_pressed or "up" in self.keys_pressed:
            ky += 1.0
        if "s" in self.keys_pressed or "down" in self.keys_pressed:
            ky -= 1.0
        if "d" in self.keys_pressed or "right" in self.keys_pressed:
            kx += 1.0
        if "a" in self.keys_pressed or "left" in self.keys_pressed:
            kx -= 1.0
        if "e" in self.keys_pressed:
            kz += 1.0
        if "q" in self.keys_pressed:
            kz -= 1.0

        if kx != 0.0 or ky != 0.0 or kz != 0.0:
            self.input_x, self.input_y, self.input_z = kx, ky, kz
        else:
            self.input_x, self.input_y, self.input_z = self.joy_x, self.joy_y, self.joy_z

    def _remap_channels(self, lp: int, lt: int, pp: int, pt: int):
        if self.is_raw_test:
            return lp, lt, pp, pt
        mode = self.swap_mode.get()
        if mode == "swap_left":
            return lt, lp, pp, pt
        if mode == "swap_right":
            return lp, lt, pt, pp
        return lp, lt, pp, pt

    def calculate_kinematics(self):
        self._poll_keyboard()
        is_single = (
            self.test_lp or self.test_lt or self.test_pp or self.test_pt or (self.seq_wheel is not None)
        )
        is_strafe_test = self.test_bok_a or self.test_bok_b
        self.is_raw_test = is_single or is_strafe_test

        factor = (self.speed_slider.get() / 100.0) * 255.0

        if is_single:
            d = float(self.test_dir.get())
            lp = d if (self.test_lp or self.seq_wheel == "lp") else 0.0
            lt = d if (self.test_lt or self.seq_wheel == "lt") else 0.0
            pp = d if (self.test_pp or self.seq_wheel == "pp") else 0.0
            pt = d if (self.test_pt or self.seq_wheel == "pt") else 0.0
            self.target_lp = int(round(lp * factor))
            self.target_lt = int(round(lt * factor))
            self.target_pp = int(round(pp * factor))
            self.target_pt = int(round(pt * factor))
            return

        if is_strafe_test:
            if self.test_bok_a:
                lp, lt, pp, pt = -1.0, 1.0, 1.0, -1.0
            else:
                lp, lt, pp, pt = -1.0, 1.0, -1.0, 1.0
            self.target_lp = int(round(lp * factor))
            self.target_lt = int(round(lt * factor))
            self.target_pp = int(round(pp * factor))
            self.target_pt = int(round(pt * factor))
            return

        lp = self.input_y + self.input_x + self.input_z
        pp = self.input_y - self.input_x - self.input_z
        lt = self.input_y - self.input_x + self.input_z
        pt = self.input_y + self.input_x - self.input_z

        max_val = max(abs(lp), abs(pp), abs(lt), abs(pt), 1.0)
        lp /= max_val
        pp /= max_val
        lt /= max_val
        pt /= max_val

        t_lp = self.slider_lp.get() / 100.0
        t_lt = self.slider_lt.get() / 100.0
        t_pp = self.slider_pp.get() / 100.0
        t_pt = self.slider_pt.get() / 100.0

        def scale_wheel(u, trim):
            return max(-255, min(255, int(round(u * factor * trim))))

        self.target_lp = scale_wheel(lp, t_lp)
        self.target_lt = scale_wheel(lt, t_lt)
        self.target_pp = scale_wheel(pp, t_pp)
        self.target_pt = scale_wheel(pt, t_pt)

    def update_loop(self):
        if not self.running:
            return

        self.calculate_kinematics()

        with self.telemetry_lock:
            det_ip = self.detected_ip
            last_telem = self.last_telemetry_time
            odo_x = self.odo_x
            odo_y = self.odo_y
            odo_theta = self.odo_theta
            fg = list(self.fg_ticks)
            esp_pid = list(self.esp_pid) if self.esp_pid else None
            esp_yaw = self.esp_yaw

        now = time.time()
        link_ok = (last_telem > 0.0) and ((now - last_telem) <= TELEMETRY_STALE_SEC)
        if link_ok:
            self.link_label.config(text="LINK: ONLINE", fg="#4ade80")
        else:
            self.link_label.config(text="LINK: BRAK", fg="#f87171")

        if det_ip and self.ip_entry.get().strip() == "Oczekuję...":
            self.ip_entry.delete(0, tk.END)
            self.ip_entry.insert(0, det_ip)
            self.ip_entry.config(bg="#14532d", fg="#4ade80")

        if det_ip and not self.pid_synced:
            self.pid_synced = True
            self.send_pid_gains(silent=True)
            self.send_yaw_toggle()

        want_move = (
            self.target_lp != 0
            or self.target_lt != 0
            or self.target_pp != 0
            or self.target_pt != 0
        )
        just_stopped = (not want_move) and self.was_moving
        self.was_moving = want_move

        if not want_move:
            self.cur_lp = 0
            self.cur_lt = 0
            self.cur_pp = 0
            self.cur_pt = 0
        else:
            step = 32

            def app(c, t, st):
                return min(c + st, t) if c < t else max(c - st, t) if c > t else c

            self.cur_lp = app(self.cur_lp, self.target_lp, step)
            self.cur_lt = app(self.cur_lt, self.target_lt, step)
            self.cur_pp = app(self.cur_pp, self.target_pp, step)
            self.cur_pt = app(self.cur_pt, self.target_pt, step)

        sent = self._remap_channels(
            int(self.cur_lp), int(self.cur_lt), int(self.cur_pp), int(self.cur_pt)
        )

        send_interval = 0.035 if want_move else 0.20
        if just_stopped or (now - self.last_send_time >= send_interval):
            if just_stopped:
                self.send_udp(0, 0, 0, 0)
                self.send_udp(0, 0, 0, 0)
                sent = (0, 0, 0, 0)
            else:
                self.send_udp(*sent)
            self.cmd_label.config(
                text=f"WYSYŁANE [LP, LT, PP, PT]: {sent[0]}, {sent[1]}, {sent[2]}, {sent[3]}"
            )
            self.last_send_time = now

        if now - self.last_ui_update > 0.1:
            if esp_pid is not None:
                yaw_txt = "ON" if esp_yaw else "OFF"
                self.pid_status_label.config(
                    text=f"ESP: Kp={esp_pid[0]:.2f} Ki={esp_pid[1]:.2f} Kd={esp_pid[2]:.3f} | YAW={yaw_txt}",
                    fg="#4ade80"
                )
            self.write_log_row(odo_x, odo_y, odo_theta, fg, sent, self.log_event)
            self.log_event = ""
            self.last_ui_update = now

        self.root.after(20, self.update_loop)

    def udp_reader_thread(self):
        while self.running:
            try:
                data, addr = self.listen_sock.recvfrom(1024)
                line = data.decode("utf-8").strip()
                if line.startswith("{") and line.endswith("}"):
                    telemetry = json.loads(line)
                    ticks = telemetry.get("t")
                    pid = telemetry.get("pid")
                    yaw = telemetry.get("yaw")
                    recv_ts = time.time()
                    with self.telemetry_lock:
                        self.detected_ip = addr[0]
                        self.last_telemetry_time = recv_ts
                        self.odo_x = float(telemetry.get("x", 0.0))
                        self.odo_y = float(telemetry.get("y", 0.0))
                        self.odo_theta = float(telemetry.get("theta", self.odo_theta))
                        if isinstance(ticks, list) and len(ticks) == 4:
                            self.fg_ticks = [int(v) for v in ticks]
                        if isinstance(pid, list) and len(pid) == 3:
                            self.esp_pid = [float(v) for v in pid]
                        if yaw is not None:
                            self.esp_yaw = int(yaw)
            except socket.timeout:
                continue
            except Exception:
                pass


if __name__ == "__main__":
    root = tk.Tk()
    app = AGVCommander(root)
    if app.init_ok:
        root.mainloop()