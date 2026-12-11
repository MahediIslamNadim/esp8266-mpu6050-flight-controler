#!/usr/bin/env python3
"""MPFC Studio - Windows ground-station for the ESP8266 + MPU6050 brushed quad.

Features
  * esptool / PlatformIO firmware flashing with live log + progress bar
  * live OTA PID/filter/battery/trim tuning over UDP (25 params, bounds checked)
  * 20 Hz telemetry strip charts, arming diagnostics, link quality, CSV logging
  * JSON tuning profiles, persistent settings, built-in hardware-free Demo Mode

Runs on Python 3.10+ with tkinter only (no third-party GUI dependency).
  start.bat                    launch on Windows
  python mpfc_studio.py --demo  try everything without a drone
  python mpfc_studio.py --self-test   headless protocol/integration checks
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import queue
import sys
import threading
import time
from collections import deque
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import mpfc_core as core  # noqa: E402  (local module, also bundled by PyInstaller)

# tkinter is imported lazily in main() so --self-test works on a headless host.
tk = ttk = filedialog = messagebox = None

BG = "#0d1420"
PANEL = "#152132"
CARD = "#1b2a3e"
LINE = "#2b3e57"
TEXT = "#e6edf6"
MUTED = "#90a4bd"
ACCENT = "#29c7e0"
GOOD = "#43d9a3"
WARN = "#f5b942"
BAD = "#f87070"
MOTOR_COLORS = ("#f87070", "#f5b942", "#43d9a3", "#7aa2ff")
SERIES_COLORS = (ACCENT, WARN)


# ---------------------------------------------------------------------------
# Small reusable widgets
# ---------------------------------------------------------------------------
class StripChart:
    """Lightweight tk.Canvas strip chart (no matplotlib dependency)."""

    def __init__(self, parent, title, series, ymin, ymax, unit="", height=160):
        self.title = title
        self.series = tuple(series)          # ((name, colour), ...)
        self.ymin, self.ymax = float(ymin), float(ymax)
        self.unit = unit
        self.max_points = 300
        self.data = {name: deque(maxlen=self.max_points) for name, _ in self.series}
        self.canvas = tk.Canvas(parent, height=height, bg=PANEL,
                                highlightthickness=1, highlightbackground=LINE)
        self.canvas.bind("<Configure>", lambda _e: self.draw())

    def push(self, values: dict):
        for name, _ in self.series:
            if name in values:
                self.data[name].append(float(values[name]))

    def draw(self):
        c = self.canvas
        w, h = c.winfo_width(), c.winfo_height()
        if w < 60 or h < 50:
            return
        c.delete("all")
        left, right, top, bottom = 52, 10, 26, 22
        pw, ph = w - left - right, h - top - bottom
        c.create_text(10, 12, anchor="w", fill=TEXT, text=self.title,
                      font=("Segoe UI", 10, "bold"))
        for i in range(5):
            y = top + ph * i / 4.0
            val = self.ymax - (self.ymax - self.ymin) * i / 4.0
            c.create_line(left, y, left + pw, y, fill=LINE, dash=(2, 4))
            c.create_text(left - 6, y, anchor="e", fill=MUTED,
                          text=f"{val:g}", font=("Segoe UI", 8))
        if self.ymin < 0 < self.ymax:
            y0 = top + ph * self.ymax / (self.ymax - self.ymin)
            c.create_line(left, y0, left + pw, y0, fill="#4d6480")
        c.create_text(left + pw, h - 10, anchor="e", fill=MUTED,
                      text=self.unit, font=("Segoe UI", 8))
        for name, colour in self.series:
            pts = self.data[name]
            n = len(pts)
            if n < 2:
                continue
            coords = []
            for i, v in enumerate(pts):
                x = left + pw - (n - 1 - i) * pw / (self.max_points - 1)
                y = top + ph * (self.ymax - max(self.ymin, min(self.ymax, v))) / (self.ymax - self.ymin)
                coords.extend((x, y))
            c.create_line(*coords, fill=colour, width=2)
        lx = left + 6
        for name, colour in self.series:
            c.create_rectangle(lx, top + 4, lx + 9, top + 13, fill=colour, outline="")
            c.create_text(lx + 14, top + 3, anchor="nw", fill=MUTED, text=name,
                          font=("Segoe UI", 8))
            lx += 22 + 8 * len(name)


class Tooltip:
    def __init__(self, widget, text):
        self.widget, self.text, self.tip = widget, text, None
        widget.bind("<Enter>", self._show)
        widget.bind("<Leave>", self._hide)

    def _show(self, _e=None):
        if self.tip:
            return
        x = self.widget.winfo_rootx() + 12
        y = self.widget.winfo_rooty() + self.widget.winfo_height() + 4
        self.tip = tk.Toplevel(self.widget)
        self.tip.wm_overrideredirect(True)
        self.tip.wm_geometry(f"+{x}+{y}")
        tk.Label(self.tip, text=self.text, bg=CARD, fg=TEXT, wraplength=380,
                 justify="left", padx=8, pady=6, relief="solid", bd=1,
                 font=("Segoe UI", 9)).pack()

    def _hide(self, _e=None):
        if self.tip:
            self.tip.destroy()
            self.tip = None


# ---------------------------------------------------------------------------
# Main application
# ---------------------------------------------------------------------------
class StudioApp:
    def __init__(self, args):
        self.args = args
        self.settings = core.load_settings()
        self.demo = bool(args.demo)
        if self.demo:
            self.settings["host"] = "127.0.0.1"
            self.settings["param_port"] = core.DEFAULT_PORT
            self.settings["telem_port"] = 14551
        if args.host:
            self.settings["host"] = args.host
        if args.param_port:
            self.settings["param_port"] = args.param_port
        if args.telem_port:
            self.settings["telem_port"] = args.telem_port

        self.log_q = queue.Queue()
        self.telem_q = queue.Queue()
        self.job_q = queue.Queue()
        self.rx = None
        self.demo_fw = None
        self.csv_file = None
        self.csv_writer = None
        self.csv_rows = 0
        self.rate_hist = deque()
        self.last_state = None
        self.last_telem = None
        self.device_values = {}
        self.edited = set()
        self.param_rows = {}
        self.param_busy = False
        self.flash_busy = False
        self.cancel_flash = threading.Event()
        self.charts = []
        self.chart_dirty = False
        self.last_chart_draw = 0.0
        self._updating_row = False
        self.tune_buttons = []
        self._log_lines = 0

        self.root = tk.Tk()
        self.root.title(f"{core.APP_NAME} {core.VERSION} — ESP8266 MPU6050 Flight Controller")
        self.root.geometry("1200x800")
        self.root.minsize(1040, 700)
        self.root.configure(bg=BG)
        self._setup_style()
        self._setup_vars()
        self._build_ui()
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)
        self.root.bind("<F5>", lambda _e: self.refresh_ports())
        self.root.after(60, self._poll)
        self.log("info", f"{core.APP_NAME} {core.VERSION} started")
        self.log("warn", "SAFETY: remove propellers for all bench flashing and tuning.")
        if self.demo:
            self.demo_fw = core.DemoFirmware(
                self.v_param_port.get(), self.v_telem_port.get(),
                on_error=lambda msg: self.log_q.put(("err", f"Demo firmware: {msg}")))
            self.demo_fw.start()
            self.log("ok", "Demo Mode: simulated firmware running on 127.0.0.1 "
                           f"(params :{self.v_param_port.get()}, telemetry :{self.v_telem_port.get()})")
            self.start_listening()
            self.root.after(400, self.read_all)
        else:
            self.log("info", "Flash the firmware, then connect the PC to SoftAP "
                             "'MPFC-DRONE' / 'mpfc1234' for tuning and telemetry.")

    # -- setup -------------------------------------------------------------
    def _setup_style(self):
        s = ttk.Style()
        try:
            s.theme_use("clam")
        except tk.TclError:
            pass
        s.configure(".", background=BG, foreground=TEXT, fieldbackground=PANEL,
                    font=("Segoe UI", 10))
        s.configure("TFrame", background=BG)
        s.configure("Card.TFrame", background=PANEL)
        s.configure("TLabel", background=BG, foreground=TEXT)
        s.configure("Card.TLabel", background=PANEL, foreground=TEXT)
        s.configure("Muted.TLabel", background=PANEL, foreground=MUTED)
        s.configure("Title.TLabel", background=BG, foreground=TEXT, font=("Segoe UI", 16, "bold"))
        s.configure("Sub.TLabel", background=BG, foreground=MUTED, font=("Segoe UI", 9))
        s.configure("Pill.TLabel", background=CARD, foreground=GOOD,
                    font=("Segoe UI", 9, "bold"), padding=(10, 4))
        s.configure("Card.TLabelframe", background=PANEL, bordercolor=LINE, relief="solid")
        s.configure("Card.TLabelframe.Label", background=PANEL, foreground=ACCENT,
                    font=("Segoe UI", 10, "bold"))
        s.configure("TButton", background=CARD, foreground=TEXT, bordercolor=LINE,
                    padding=(10, 6), relief="flat")
        s.map("TButton", background=[("active", LINE), ("disabled", PANEL)],
              foreground=[("disabled", MUTED)])
        s.configure("Accent.TButton", background=ACCENT, foreground="#07131c",
                    font=("Segoe UI", 10, "bold"))
        s.map("Accent.TButton", background=[("active", "#6be3f2"), ("disabled", "#24505c")])
        s.configure("Danger.TButton", background="#572631", foreground=TEXT)
        s.map("Danger.TButton", background=[("active", BAD), ("disabled", PANEL)])
        s.configure("TNotebook", background=BG, borderwidth=0)
        s.configure("TNotebook.Tab", background=CARD, foreground=MUTED,
                    padding=(18, 8), font=("Segoe UI", 10))
        s.map("TNotebook.Tab", background=[("selected", PANEL)],
              foreground=[("selected", ACCENT)])
        s.configure("TEntry", fieldbackground=CARD, foreground=TEXT,
                    insertcolor=TEXT, bordercolor=LINE)
        s.configure("TCombobox", fieldbackground=CARD, foreground=TEXT,
                    background=CARD, arrowcolor=ACCENT, bordercolor=LINE)
        s.map("TCombobox", fieldbackground=[("readonly", CARD)])
        s.configure("TCheckbutton", background=PANEL, foreground=TEXT)
        s.map("TCheckbutton", indicatorcolor=[("selected", ACCENT)])
        s.configure("TProgressbar", background=ACCENT, troughcolor=CARD,
                    bordercolor=LINE, thickness=14)
        self.style = s

    def _setup_vars(self):
        st = self.settings
        self.v_host = tk.StringVar(value=st["host"])
        self.v_param_port = tk.StringVar(value=str(st["param_port"]))
        self.v_telem_port = tk.StringVar(value=str(st["telem_port"]))
        self.v_com = tk.StringVar(value=st["com_port"])
        self.v_baud = tk.StringVar(value=str(st["baud"]))
        self.v_firmware = tk.StringVar(value=st["firmware"])
        self.v_erase = tk.BooleanVar(value=bool(st["erase_flash"]))
        self.v_flash_size = tk.StringVar(value="4MB")
        self.v_after = tk.StringVar(value="hard_reset")
        self.v_status = tk.StringVar(value="DISCONNECTED")
        self.v_rate = tk.StringVar(value="0 Hz")
        self.v_progress = tk.StringVar(value="Idle")
        self.v_banner = tk.StringVar(value="")
        self.v_csv = tk.BooleanVar(value=False)
        self.v_csv_path = tk.StringVar(value=str(Path.home() / "mpfc_flight_log.csv"))
        self.v_firmware.trace_add("write", lambda *_: self.update_firmware_info())

    def _build_ui(self):
        header = ttk.Frame(self.root, padding=(16, 12))
        header.pack(fill="x")
        ttk.Label(header, text="MPFC  STUDIO", style="Title.TLabel").pack(side="left")
        ttk.Label(header, text="ESP8266 / MPU6050 brushed-quad  ·  flasher + PID tuner + telemetry",
                  style="Sub.TLabel").pack(side="left", padx=(16, 0), pady=(6, 0))
        self.status_pill = ttk.Label(header, text="● OFFLINE", style="Pill.TLabel")
        self.status_pill.pack(side="right")
        if self.demo:
            ttk.Label(header, text="DEMO MODE", style="Sub.TLabel").pack(side="right", padx=10)

        self.nb = ttk.Notebook(self.root)
        self.nb.pack(fill="both", expand=True, padx=12, pady=(0, 6))
        self.nb.add(self._build_flash_tab(), text="  ⬇  Flash Firmware  ")
        self.nb.add(self._build_tune_tab(), text="  ◎  PID Tuning  ")
        self.nb.add(self._build_telem_tab(), text="  ∿  Live Telemetry  ")
        self.nb.add(self._build_log_tab(), text="  ☰  Console / Log  ")

        footer = ttk.Frame(self.root, padding=(14, 8))
        footer.pack(fill="x")
        ttk.Label(footer, textvariable=self.v_status, foreground=MUTED).pack(side="left")
        ttk.Label(footer, textvariable=self.v_rate, foreground=MUTED).pack(side="right")
        ttk.Label(footer, text=f"{core.APP_NAME} {core.VERSION}  ·  UDP 14550  ·  ESP-NOW Ch1",
                  foreground=MUTED).pack(side="right", padx=14)

    # -- flash tab ---------------------------------------------------------
    def _build_flash_tab(self):
        f = ttk.Frame(self.nb, padding=12)
        f.columnconfigure(0, weight=1)
        f.columnconfigure(1, weight=1)
        f.rowconfigure(1, weight=1)

        conn = ttk.LabelFrame(f, text="1 · Serial connection", style="Card.TLabelframe", padding=12)
        conn.grid(row=0, column=0, sticky="nsew", padx=(0, 6), pady=(0, 8))
        conn.columnconfigure(1, weight=1)
        ttk.Label(conn, text="COM port", style="Card.TLabel").grid(row=0, column=0, sticky="w")
        self.cmb_com = ttk.Combobox(conn, textvariable=self.v_com, width=28)
        self.cmb_com.grid(row=0, column=1, sticky="ew", padx=6, pady=4)
        ttk.Button(conn, text="↻ Refresh", command=self.refresh_ports).grid(row=0, column=2)
        ttk.Label(conn, text="Baud", style="Card.TLabel").grid(row=1, column=0, sticky="w")
        ttk.Combobox(conn, textvariable=self.v_baud, width=14, state="readonly",
                     values=("115200", "230400", "460800", "921600")).grid(
                         row=1, column=1, sticky="w", padx=6, pady=4)
        ttk.Button(conn, text="Detect chip", command=self.detect_chip).grid(
            row=1, column=2, sticky="ew")
        self.lbl_chip = ttk.Label(conn, text="No chip probed yet", style="Muted.TLabel",
                                  wraplength=400)
        self.lbl_chip.grid(row=2, column=0, columnspan=3, sticky="w", pady=(8, 0))

        image = ttk.LabelFrame(f, text="2 · Firmware image", style="Card.TLabelframe", padding=12)
        image.grid(row=0, column=1, sticky="nsew", padx=(6, 0), pady=(0, 8))
        image.columnconfigure(0, weight=1)
        ttk.Entry(image, textvariable=self.v_firmware).grid(row=0, column=0, sticky="ew", pady=4)
        ttk.Button(image, text="Browse…", command=self.browse_firmware).grid(row=0, column=1, padx=6)
        ttk.Button(image, text="Build with PlatformIO", command=self.build_firmware).grid(
            row=1, column=0, sticky="w", pady=4)
        self.lbl_image = ttk.Label(image, text="", style="Muted.TLabel", wraplength=440)
        self.lbl_image.grid(row=2, column=0, columnspan=2, sticky="w", pady=(6, 0))

        opt = ttk.LabelFrame(f, text="3 · Flash options", style="Card.TLabelframe", padding=12)
        opt.grid(row=1, column=0, sticky="nsew", padx=(0, 6))
        ttk.Checkbutton(opt, text="Erase whole flash first (clears EEPROM params)",
                        variable=self.v_erase).grid(row=0, column=0, columnspan=2, sticky="w")
        ttk.Label(opt, text="Flash size", style="Card.TLabel").grid(row=1, column=0, sticky="w", pady=6)
        ttk.Combobox(opt, textvariable=self.v_flash_size, width=12, state="readonly",
                     values=("4MB", "2MB", "1MB", "8MB", "detect")).grid(row=1, column=1, sticky="w")
        ttk.Label(opt, text="After flash", style="Card.TLabel").grid(row=2, column=0, sticky="w")
        ttk.Combobox(opt, textvariable=self.v_after, width=14, state="readonly",
                     values=("hard_reset", "soft_reset", "no_reset")).grid(row=2, column=1, sticky="w")

        guide = ttk.LabelFrame(f, text="Pre-flight checklist", style="Card.TLabelframe", padding=12)
        guide.grid(row=1, column=1, sticky="nsew", padx=(6, 0))
        ttk.Label(guide, style="Muted.TLabel", justify="left", wraplength=460, text=(
            "1. Remove ALL propellers.\n"
            "2. Install CH340 / CP210x USB-UART driver; check Device Manager.\n"
            "3. ESP-12E bare module: hold GPIO0 LOW during reset to enter flash boot\n"
            "   (GPIO15 LOW, GPIO2 HIGH, CH_PD HIGH). NodeMCU/D1 mini = auto.\n"
            "4. Flash esptool (pip install esptool) or PlatformIO must be installed.\n"
            "5. After flashing, connect WiFi 'MPFC-DRONE' / 'mpfc1234' for tuning."
        )).pack(anchor="w")

        actions = ttk.Frame(f, padding=(0, 10))
        actions.grid(row=2, column=0, columnspan=2, sticky="ew")
        actions.columnconfigure(2, weight=1)
        self.btn_flash = ttk.Button(actions, text="⬇  FLASH FIRMWARE", style="Accent.TButton",
                                    command=self.do_flash)
        self.btn_flash.grid(row=0, column=0, sticky="w")
        self.btn_cancel = ttk.Button(actions, text="Cancel", style="Danger.TButton",
                                     command=self.cancel_flash_job, state="disabled")
        self.btn_cancel.grid(row=0, column=1, padx=8)
        self.progress = ttk.Progressbar(actions, mode="determinate", maximum=100)
        self.progress.grid(row=0, column=2, sticky="ew", padx=8)
        ttk.Label(actions, textvariable=self.v_progress, style="Muted.TLabel", width=18).grid(
            row=0, column=3)
        self.refresh_ports()
        self.update_firmware_info()
        return f

    # -- tuning tab --------------------------------------------------------
    def _build_tune_tab(self):
        f = ttk.Frame(self.nb, padding=12)
        top = ttk.LabelFrame(f, text="Link & profile", style="Card.TLabelframe", padding=10)
        top.pack(fill="x")
        ttk.Label(top, text="Drone IP", style="Card.TLabel").grid(row=0, column=0)
        ttk.Entry(top, textvariable=self.v_host, width=16).grid(row=0, column=1, padx=5)
        ttk.Label(top, text="Param port", style="Card.TLabel").grid(row=0, column=2)
        ttk.Entry(top, textvariable=self.v_param_port, width=7).grid(row=0, column=3, padx=5)
        self._tune_button(top, "↻  READ ALL", self.read_all, 0, 4, accent=True)
        self._tune_button(top, "↑  WRITE CHANGED", self.write_changed, 0, 5)
        self.btn_save = self._tune_button(top, "💾  SAVE TO EEPROM", self.save_eeprom, 0, 6)
        self._tune_button(top, "Export JSON", self.export_profile, 1, 0)
        self._tune_button(top, "Import JSON", self.import_profile, 1, 1)
        self._tune_button(top, "Restore defaults", self.restore_defaults, 1, 2)
        ttk.Label(top, text="SET and SAVE require DISARMED state; GET is always available.",
                  style="Muted.TLabel").grid(row=1, column=3, columnspan=4, sticky="w", padx=8)

        self.banner = ttk.Label(f, textvariable=self.v_banner, style="Muted.TLabel",
                                padding=(10, 6), anchor="w")
        self.banner.pack(fill="x", pady=(8, 4))
        self._update_safety_banner()

        groups = ttk.Notebook(f)
        groups.pack(fill="both", expand=True)
        for group in core.GROUPS:
            frame = ttk.Frame(groups, padding=(6, 4))
            canvas = tk.Canvas(frame, bg=BG, highlightthickness=0)
            sb = ttk.Scrollbar(frame, orient="vertical", command=canvas.yview)
            inner = ttk.Frame(canvas, style="Card.TFrame", padding=8)
            inner.bind("<Configure>", lambda _e, c=canvas: c.configure(scrollregion=c.bbox("all")))
            canvas.create_window((0, 0), window=inner, anchor="nw")
            canvas.configure(yscrollcommand=sb.set)
            canvas.pack(side="left", fill="both", expand=True)
            sb.pack(side="right", fill="y")
            inner.columnconfigure(1, weight=1)
            for row, spec in enumerate(p for p in core.PARAMS if p.group == group):
                self._add_param_row(inner, row, spec)
            groups.add(frame, text=f"  {group}  ")
        ttk.Label(f, text="Hover a parameter name for its meaning. Orange = edited, "
                         "not written to the drone yet.", style="Muted.TLabel").pack(anchor="w")
        return f

    def _tune_button(self, parent, text, command, row, col, accent=False):
        b = ttk.Button(parent, text=text, command=command,
                       style="Accent.TButton" if accent else "TButton")
        b.grid(row=row, column=col, padx=3, pady=3, sticky="w")
        self.tune_buttons.append(b)
        return b

    def _add_param_row(self, parent, row, spec):
        scale_var = tk.DoubleVar(value=spec.default)
        entry_var = tk.StringVar(value=self._fmt(spec.default))
        name = ttk.Label(parent, text=spec.label, style="Card.TLabel", width=24, anchor="w")
        name.grid(row=row, column=0, sticky="w", padx=(4, 8), pady=3)
        Tooltip(name, f"{spec.name} (ID {spec.pid}) — allowed {spec.minimum:g}..{spec.maximum:g} "
                      f"{spec.unit}\n{spec.hint}")
        scale = ttk.Scale(parent, from_=spec.minimum, to=spec.maximum, orient="horizontal",
                          variable=scale_var,
                          command=lambda v, s=spec: self._on_scale(s, v))
        scale.grid(row=row, column=1, sticky="ew", padx=4)
        entry = tk.Entry(parent, textvariable=entry_var, width=10, bg=CARD, fg=TEXT,
                         insertbackground=TEXT, relief="flat", highlightthickness=1,
                         highlightbackground=LINE, justify="right", font=("Segoe UI", 10))
        entry.grid(row=row, column=2, padx=4)
        entry_var.trace_add("write", lambda *_a, s=spec: self._on_entry(s))
        ttk.Label(parent, text=spec.unit, style="Muted.TLabel", width=7).grid(
            row=row, column=3, sticky="w")
        ttk.Button(parent, text="Read", width=6,
                   command=lambda s=spec: self.read_one(s)).grid(row=row, column=4, padx=3)
        ttk.Button(parent, text="Apply", width=7,
                   command=lambda s=spec: self.write_one(s)).grid(row=row, column=5, padx=3)
        ttk.Label(parent, text=f"ID {spec.pid}", style="Muted.TLabel", width=6).grid(
            row=row, column=6, padx=4)
        self.param_rows[spec.pid] = {"spec": spec, "scale": scale_var, "entry": entry_var,
                                    "widget": entry}

    @staticmethod
    def _fmt(value):
        v = float(value)
        return f"{int(round(v))}" if v.is_integer() else f"{v:.3f}".rstrip("0").rstrip(".")

    def _row_value(self, pid):
        try:
            return core.validate_value(self.param_rows[pid]["spec"],
                                      self.param_rows[pid]["entry"].get())
        except ValueError:
            return None

    def _set_row(self, pid, value, from_device=False):
        r = self.param_rows[pid]
        spec = r["spec"]
        value = core.validate_value(spec, value)
        self._updating_row = True
        try:
            r["scale"].set(value)
            r["entry"].set(self._fmt(value))
        finally:
            self._updating_row = False
        if from_device:
            self.device_values[spec.name] = value
        self._mark_edited(pid)

    def _mark_edited(self, pid):
        r = self.param_rows[pid]
        spec = r["spec"]
        val = self._row_value(pid)
        device = self.device_values.get(spec.name, spec.default)
        changed = val is not None and spec.name in self.device_values and abs(val - device) > 1e-6
        if changed:
            self.edited.add(pid)
            r["widget"].configure(fg=WARN, highlightbackground=WARN)
        else:
            self.edited.discard(pid)
            r["widget"].configure(fg=TEXT, highlightbackground=LINE)

    def _on_scale(self, spec, raw):
        if self._updating_row:
            return
        try:
            val = core.quantize(spec, float(raw))
        except ValueError:
            return
        r = self.param_rows[spec.pid]
        self._updating_row = True
        try:
            r["entry"].set(self._fmt(val))
        finally:
            self._updating_row = False
        self._mark_edited(spec.pid)

    def _on_entry(self, spec):
        if self._updating_row:
            return
        r = self.param_rows[spec.pid]
        try:
            val = core.validate_value(spec, r["entry"].get())
        except ValueError:
            r["widget"].configure(fg=BAD, highlightbackground=BAD)
            self.edited.discard(spec.pid)
            return
        self._updating_row = True
        try:
            r["scale"].set(val)
        finally:
            self._updating_row = False
        self._mark_edited(spec.pid)

    # -- telemetry tab -----------------------------------------------------
    def _build_telem_tab(self):
        f = ttk.Frame(self.nb, padding=12)
        top = ttk.LabelFrame(f, text="Telemetry link", style="Card.TLabelframe", padding=10)
        top.pack(fill="x")
        ttk.Label(top, text="Listen UDP port", style="Card.TLabel").grid(row=0, column=0)
        ttk.Entry(top, textvariable=self.v_telem_port, width=7).grid(row=0, column=1, padx=5)
        self.btn_listen = ttk.Button(top, text="▶  START LISTENING", style="Accent.TButton",
                                     command=self.toggle_listening)
        self.btn_listen.grid(row=0, column=2, padx=6)
        ttk.Checkbutton(top, text="CSV log", variable=self.v_csv,
                        command=self._csv_toggle).grid(row=0, column=3, padx=8)
        ttk.Entry(top, textvariable=self.v_csv_path, width=38).grid(row=0, column=4, sticky="ew")
        ttk.Button(top, text="Browse…", command=self.browse_csv).grid(row=0, column=5, padx=5)
        top.columnconfigure(4, weight=1)

        cards = ttk.Frame(f, padding=(0, 10))
        cards.pack(fill="x")
        self.telem_labels = {}
        fields = ("STATE", "ARM CHECKS", "LINK QUALITY", "RSSI", "BATTERY",
                  "LOOP TIME", "SEQ / RATE", "MOTORS M1..M4")
        for i, key in enumerate(fields):
            cell = ttk.LabelFrame(cards, text=key, style="Card.TLabelframe", padding=8, width=140)
            cell.grid(row=0, column=i, sticky="nsew", padx=3)
            cards.columnconfigure(i, weight=1)
            lab = ttk.Label(cell, text="—", style="Card.TLabel", font=("Segoe UI", 11, "bold"))
            lab.pack(anchor="w")
            self.telem_labels[key] = lab

        charts = ttk.Frame(f)
        charts.pack(fill="both", expand=True, pady=(10, 0))
        specs = (
            ("Attitude (deg)", (("roll", SERIES_COLORS[0]), ("pitch", SERIES_COLORS[1])), -45, 45, "last 15 s"),
            ("Motor duty (0..1000)",
             tuple((f"M{i+1}", MOTOR_COLORS[i]) for i in range(4)), 0, 1000, "last 15 s"),
            ("Battery (V)", (("batt", GOOD),), 2.8, 4.3, "last 15 s"),
        )
        for i, (title, series, lo, hi, unit) in enumerate(specs):
            box = ttk.LabelFrame(charts, text=title, style="Card.TLabelframe", padding=4)
            box.grid(row=0, column=i, sticky="nsew", padx=3)
            charts.columnconfigure(i, weight=1)
            ch = StripChart(box, title, series, lo, hi, unit)
            ch.canvas.pack(fill="both", expand=True)
            self.charts.append(ch)
        return f

    # -- log tab -----------------------------------------------------------
    def _build_log_tab(self):
        f = ttk.Frame(self.nb, padding=12)
        bar = ttk.Frame(f)
        bar.pack(fill="x", pady=(0, 8))
        ttk.Button(bar, text="Clear", command=self.clear_log).pack(side="left")
        ttk.Button(bar, text="Save log…", command=self.save_log).pack(side="left", padx=6)
        ttk.Label(bar, text="esptool output, UDP transactions and diagnostics",
                  style="Sub.TLabel").pack(side="left", padx=12)
        self.txt_log = tk.Text(f, bg="#0a101a", fg=TEXT, relief="flat", wrap="none",
                               font=("Consolas", 10), insertbackground=TEXT,
                               padx=10, pady=8)
        sb = ttk.Scrollbar(f, orient="vertical", command=self.txt_log.yview)
        self.txt_log.configure(yscrollcommand=sb.set)
        sb.pack(side="right", fill="y")
        self.txt_log.pack(fill="both", expand=True, side="left")
        for level, colour in (("info", TEXT), ("ok", GOOD), ("warn", WARN), ("err", BAD),
                              ("tool", MUTED)):
            self.txt_log.tag_configure(level, foreground=colour)
        return f

    # -- logging -----------------------------------------------------------
    def log(self, level, text):
        self.log_q.put((level, str(text)))

    def _append_log(self, level, text):
        stamp = time.strftime("%H:%M:%S")
        self.txt_log.insert("end", f"[{stamp}] {text}\n", level if level in
                            ("info", "ok", "warn", "err", "tool") else "info")
        self._log_lines += 1
        if self._log_lines > 3000:
            self.txt_log.delete("1.0", "1000.0")
            self._log_lines -= 1000
        self.txt_log.see("end")
        if level in ("warn", "err"):
            self.v_status.set(text[:130])

    def clear_log(self):
        self.txt_log.delete("1.0", "end")
        self._log_lines = 0

    def save_log(self):
        path = filedialog.asksaveasfilename(defaultextension=".log",
                                            filetypes=[("Log", "*.log"), ("Text", "*.txt")])
        if path:
            Path(path).write_text(self.txt_log.get("1.0", "end"), encoding="utf-8")
            self.log("ok", f"Log saved: {path}")

    # -- queue drain -------------------------------------------------------
    def _poll(self):
        for _ in range(200):
            try:
                level, text = self.log_q.get_nowait()
            except queue.Empty:
                break
            self._append_log(level, text)
        for _ in range(200):
            try:
                row = self.telem_q.get_nowait()
            except queue.Empty:
                break
            self._consume_telem(row)
        while True:
            try:
                job = self.job_q.get_nowait()
            except queue.Empty:
                break
            self._handle_job(job)
        now = time.monotonic()
        if self.chart_dirty and now - self.last_chart_draw > 0.1:
            for ch in self.charts:
                ch.draw()
            self.chart_dirty = False
            self.last_chart_draw = now
        self.root.after(50, self._poll)

    def _handle_job(self, job):
        kind = job[0]
        if kind == "progress":
            self.progress["value"] = job[1]
            self.v_progress.set(f"{job[1]:.0f} %")
        elif kind == "flash_done":
            self.flash_busy = False
            self.btn_flash.configure(state="normal")
            self.btn_cancel.configure(state="disabled")
            self.progress["value"] = 100 if job[1] else 0
            self.v_progress.set("Done" if job[1] else "Failed")
            self.log("ok" if job[1] else "err",
                     "Flash complete — remove the USB-UART, reboot and check Serial @115200"
                     if job[1] else "Flash failed. See the Console / Log tab.")
        elif kind == "build_done":
            self.flash_busy = False
            self.btn_flash.configure(state="normal")
            self.log("ok" if job[1] else "err", job[2])
            if job[1]:
                self.v_firmware.set(str(core.DEFAULT_FIRMWARE))
                self.update_firmware_info()
        elif kind == "chip_done":
            self.lbl_chip.configure(text=job[1])
            self.log("ok" if job[1].startswith("Chip") else "err", job[1])
        elif kind == "param_value":
            self._set_row(job[1], job[2], from_device=True)
        elif kind == "param_done":
            self.param_busy = False
            self._set_tune_buttons(True)
            self.log("ok", f"{job[1]} finished · {len(self.edited)} unwritten change(s)")
        elif kind == "listen_started":
            self.btn_listen.configure(text="■  STOP LISTENING")
            self.status_pill.configure(text="● TELEMETRY LIVE")
            self.log("ok", f"Listening for 20 Hz telemetry on UDP :{job[1]}")
        elif kind == "listen_error":
            self.btn_listen.configure(text="▶  START LISTENING")
            self.log("err", job[1])
        elif kind == "listen_stopped":
            self.btn_listen.configure(text="▶  START LISTENING")
            self.status_pill.configure(text="● OFFLINE")

    def _set_tune_buttons(self, enabled):
        state = "normal" if enabled else "disabled"
        for b in self.tune_buttons:
            b.configure(state=state)
        self._update_safety_banner()

    def _update_safety_banner(self):
        state = self.last_state
        if self.demo:
            text = "DEMO MODE — simulated firmware, no hardware connected."
            colour = ACCENT
        elif state == "ARMED":
            text = "⚠ ARMED — parameter SET and EEPROM SAVE are blocked. Disarm before tuning."
            colour = BAD
        elif state == "FAILSAFE":
            text = "⚠ FAILSAFE — disarm and cycle the ARM switch before saving parameters."
            colour = BAD
        elif state == "DISARMED":
            text = "✓ DISARMED — safe to write parameters and commit them to EEPROM."
            colour = GOOD
        else:
            text = "Link status unknown — start telemetry listening and confirm DISARMED before writing."
            colour = WARN
        self.v_banner.set(text)
        self.banner.configure(foreground=colour, background=PANEL)
        if hasattr(self, "btn_save") and self.btn_save.winfo_exists():
            allowed = bool(self.demo or state == "DISARMED")
            self.btn_save.configure(state="normal" if (allowed and not self.param_busy) else "disabled")

    # -- flash actions -----------------------------------------------------
    def refresh_ports(self):
        ports = core.list_serial_ports()
        values = [p[0] for p in ports]
        self.cmb_com.configure(values=values)
        if self.v_com.get() and self.v_com.get() not in values:
            pass  # keep user-entered / remembered port visible in the text field
        self.log("info", f"Serial ports: {', '.join(values) if values else 'none detected'} "
                         f"({len(ports)} found)")
        return ports

    def update_firmware_info(self):
        try:
            p, size = core.validate_firmware(self.v_firmware.get())
            digest = hashlib.sha256(p.read_bytes()).hexdigest()[:16]
            text = f"{size:,} bytes  ·  SHA256 {digest}…  ·  {p.name}"
            self.lbl_image.configure(text=text, foreground=GOOD)
        except (ValueError, OSError) as exc:
            self.lbl_image.configure(text=str(exc), foreground=WARN)

    def browse_firmware(self):
        path = filedialog.askopenfilename(
            title="Select ESP8266 firmware.bin",
            initialdir=str(Path(self.v_firmware.get()).parent),
            filetypes=[("Firmware binary", "*.bin"), ("All files", "*.*")])
        if path:
            self.v_firmware.set(path)

    def _tool(self):
        tool = core.find_esptool()
        if not tool:
            self.log("err", "esptool not found. Install with 'pip install esptool' "
                            "or install PlatformIO (pio).")
            self.v_status.set("esptool / PlatformIO not installed")
        return tool

    def _baud(self):
        try:
            return int(self.v_baud.get())
        except ValueError:
            return 460800

    def detect_chip(self):
        if self.flash_busy:
            return
        tool = self._tool()
        port = self.v_com.get().strip()
        if not tool or not port:
            self.log("err", "Select a COM port first.")
            return
        cmd = core.build_info_command(tool, port, 115200)
        self.log("info", f"Probing {port} …")

        def work():
            ok = core.run_commands([cmd], on_output=lambda s: self.log_q.put(("tool", s)))
            text = ("Chip detected — check the log for flash ID / MAC"
                    if ok else "Chip probe failed — check wiring, drivers and flash-boot mode")
            self.job_q.put(("chip_done", text))

        threading.Thread(target=work, daemon=True).start()

    def build_firmware(self):
        if self.flash_busy:
            return
        pio = core.find_platformio()
        if not pio or not core.FIRMWARE_DIR.is_dir():
            self.log("err", "PlatformIO 'pio' or the firmware checkout not found. "
                            "Install PlatformIO Core and keep the .exe inside the repo "
                            "(or use Browse… to select a prebuilt firmware.bin).")
            return
        self.flash_busy = True
        self.btn_flash.configure(state="disabled")
        self.log("info", "Building firmware with PlatformIO (env esp12e, 160 MHz) …")

        def work():
            ok = core.run_commands([core.build_project_command(pio)],
                                   on_output=lambda s: self.log_q.put(("tool", s)))
            self.job_q.put(("build_done", ok,
                            "Build OK — firmware.bin ready to flash" if ok
                            else "PlatformIO build failed, see log"))

        threading.Thread(target=work, daemon=True).start()

    def do_flash(self):
        if self.flash_busy:
            return
        tool = self._tool()
        port = self.v_com.get().strip()
        if not tool or not port:
            self.log("err", "Select a COM port and make sure esptool is installed.")
            return
        try:
            core.validate_firmware(self.v_firmware.get())
            cmds = core.build_flash_commands(
                tool, port, self.v_firmware.get(), baud=self._baud(),
                flash_size=self.v_flash_size.get(), erase=self.v_erase.get(),
                after=self.v_after.get())
        except ValueError as exc:
            self.log("err", str(exc))
            return
        if not messagebox.askyesno(
                "Confirm flash", f"Flash {Path(self.v_firmware.get()).name} to {port}?\n\n"
                                 "Props OFF, USB-UART connected, ESP8266 in flash-boot mode.\n"
                                 + ("EEPROM parameters will be ERASED.\n" if self.v_erase.get() else "")
                                 + "\nThe drone will be reset afterwards."):
            return
        self.cancel_flash.clear()
        self.flash_busy = True
        self.btn_flash.configure(state="disabled")
        self.btn_cancel.configure(state="normal")
        self.progress["value"] = 0
        self.v_progress.set("0 %")
        self.log("info", f"Flashing {port} @ {self._baud()} baud …")

        def work():
            ok = core.run_commands(cmds,
                                   on_output=lambda s: self.log_q.put(("tool", s)),
                                   on_progress=lambda pct: self.job_q.put(("progress", pct)),
                                   cancel=self.cancel_flash.is_set)
            self.job_q.put(("flash_done", ok))

        threading.Thread(target=work, daemon=True).start()

    def cancel_flash_job(self):
        self.cancel_flash.set()
        self.log("warn", "Flash cancellation requested …")

    # -- parameter actions -------------------------------------------------
    def _client(self):
        try:
            return core.ParamClient(self.v_host.get().strip(), int(self.v_param_port.get()))
        except ValueError:
            raise core.ParamError("Invalid drone IP / port")

    def _run_param_job(self, label, work):
        if self.param_busy:
            self.log("warn", "A parameter job is already running.")
            return
        # Create the client in the GUI thread: Tk variables are not thread-safe.
        try:
            client = self._client()
        except (core.ParamError, ValueError) as exc:
            self.log("err", f"{label}: {exc}")
            return
        self.param_busy = True
        self._set_tune_buttons(False)

        def runner():
            try:
                work(client)
            except (core.ParamError, ValueError) as exc:
                self.log_q.put(("err", f"{label}: {exc}"))
            except Exception as exc:  # keep the GUI alive on unexpected errors
                self.log_q.put(("err", f"{label}: unexpected {type(exc).__name__}: {exc}"))
            finally:
                self.job_q.put(("param_done", label))

        threading.Thread(target=runner, daemon=True).start()

    def read_all(self):
        self.log("info", "Reading all 25 parameters from the drone …")

        def work(client):
            for spec in core.PARAMS:
                val = client.get(spec)
                self.job_q.put(("param_value", spec.pid, val))
            self.log_q.put(("ok", "READ ALL complete — sliders now match the drone"))

        self._run_param_job("READ ALL", work)

    def read_one(self, spec):
        self._run_param_job(
            f"read {spec.name}",
            lambda c: (self.job_q.put(("param_value", spec.pid, c.get(spec))),
                       self.log_q.put(("ok", f"{spec.name} read"))))

    def _param_write_allowed(self):
        if self.demo or self.last_state == "DISARMED":
            return True
        self.log("err", "WRITE blocked: telemetry must confirm DISARMED before changing parameters.")
        return False

    def write_one(self, spec):
        if not self._param_write_allowed():
            return
        val = self._row_value(spec.pid)
        if val is None:
            self.log("err", f"{spec.name}: invalid value ({spec.minimum:g}..{spec.maximum:g})")
            return

        def work(client):
            actual = client.set(spec, val)
            self.job_q.put(("param_value", spec.pid, actual))
            self.log_q.put(("ok", f"{spec.name} = {actual:g} {spec.unit} (live)"))

        self._run_param_job(f"write {spec.name}", work)

    def write_changed(self):
        if not self._param_write_allowed():
            return
        pids = sorted(self.edited)
        if not pids:
            self.log("warn", "Nothing to write — edit a slider/value first.")
            return
        self.log("info", "Props off: apply one small change at a time and re-check control directions.")
        pairs = [(pid, self._row_value(pid)) for pid in pids]
        if any(v is None for _, v in pairs):
            self.log("err", "Some edited values are invalid; fix them before writing.")
            return

        def work(client):
            for pid, val in pairs:
                spec = core.PARAM_BY_ID[pid]
                actual = client.set(spec, val)
                self.job_q.put(("param_value", pid, actual))
                self.log_q.put(("ok", f"{spec.name} = {actual:g} {spec.unit} (live)"))

        self._run_param_job("WRITE CHANGED", work)

    def save_eeprom(self):
        if not (self.demo or self.last_state == "DISARMED"):
            self.log("err", "SAVE blocked: telemetry must show DISARMED (flash write stalls CPU).")
            return
        if not messagebox.askyesno("Commit to EEPROM",
                                   "Write the current live parameters to EEPROM?\n"
                                   "The drone must stay disarmed; this erases/writes flash."):
            return

        def work(client):
            client.save()
            self.log_q.put(("ok", "EEPROM SAVE acknowledged — parameters persist across reboot"))

        self._run_param_job("SAVE TO EEPROM", work)

    def _current_values(self):
        values = {}
        for pid, r in self.param_rows.items():
            val = self._row_value(pid)
            values[r["spec"].name] = val if val is not None else r["spec"].default
        return values

    def export_profile(self):
        path = filedialog.asksaveasfilename(defaultextension=".json",
                                            initialfile="mpfc_tune.json",
                                            filetypes=[("MPFC tuning profile", "*.json")])
        if not path:
            return
        try:
            core.save_profile(path, self._current_values())
            self.log("ok", f"Profile exported: {path}")
        except (ValueError, OSError) as exc:
            self.log("err", f"Export failed: {exc}")

    def import_profile(self):
        path = filedialog.askopenfilename(filetypes=[("MPFC tuning profile", "*.json")])
        if not path:
            return
        try:
            values = core.load_profile(path)
        except (ValueError, OSError, json.JSONDecodeError) as exc:
            self.log("err", f"Import failed: {exc}")
            return
        for name, val in values.items():
            self._set_row(core.PARAM_BY_NAME[name].pid, val)
        self.log("ok", f"Imported {len(values)} values from {Path(path).name} — "
                       "review, then click WRITE CHANGED")

    def restore_defaults(self):
        if not messagebox.askyesno("Restore defaults",
                                   "Load firmware defaults into the editor?\n"
                                   "Nothing is sent to the drone until WRITE CHANGED."):
            return
        for name, val in core.defaults_dict().items():
            self._set_row(core.PARAM_BY_NAME[name].pid, val)
        self.log("ok", "Firmware defaults loaded into the editor (not yet written)")

    # -- telemetry actions -------------------------------------------------
    def toggle_listening(self):
        if self.rx and self.rx.is_alive():
            self.stop_listening()
        else:
            self.start_listening()

    def start_listening(self):
        try:
            port = int(self.v_telem_port.get())
        except ValueError:
            self.log("err", "Invalid telemetry listen port")
            return
        if self.rx and self.rx.is_alive():
            return
        self.rx = core.TelemetryReceiver(port, on_packet=self.telem_q.put,
                                         on_error=lambda msg: self.job_q.put(("listen_error", msg)))
        self.rx.start()
        self.job_q.put(("listen_started", port))

    def stop_listening(self):
        if self.rx:
            self.rx.stop()
            self.rx = None
        self._csv_close()
        self.job_q.put(("listen_stopped",))

    def _csv_toggle(self):
        if not self.v_csv.get():
            self._csv_close()
        else:
            self.log("info", f"CSV logging to {self.v_csv_path.get()} (starts with next packet)")

    def browse_csv(self):
        path = filedialog.asksaveasfilename(defaultextension=".csv",
                                            filetypes=[("CSV log", "*.csv")])
        if path:
            self.v_csv_path.set(path)

    def _csv_write(self, row):
        if self.csv_writer is None:
            try:
                self.csv_file = open(self.v_csv_path.get(), "w", newline="", encoding="utf-8")
                self.csv_writer = csv.DictWriter(self.csv_file,
                                                 fieldnames=list(row.keys()), extrasaction="ignore")
                self.csv_writer.writeheader()
                self.log("ok", f"CSV log started: {self.v_csv_path.get()}")
            except OSError as exc:
                self.log("err", f"CSV log failed: {exc}")
                self.v_csv.set(False)
                return
        self.csv_writer.writerow(row)
        self.csv_rows += 1
        if self.csv_rows % 20 == 0:
            self.csv_file.flush()

    def _csv_close(self):
        if self.csv_file:
            try:
                self.csv_file.close()
            except OSError:
                pass
            self.log("ok", f"CSV log closed ({self.csv_rows} rows)")
        self.csv_file = self.csv_writer = None
        self.csv_rows = 0

    def _consume_telem(self, row):
        self.last_telem = row
        state = row["state"]
        if state != self.last_state:
            self.last_state = state
            self._update_safety_banner()
            self.status_pill.configure(text=f"● {state}",
                                       foreground=GOOD if state == "DISARMED" else BAD)
            self.log("info", f"Flight state → {state}")
        now = time.monotonic()
        self.rate_hist.append(now)
        while self.rate_hist and now - self.rate_hist[0] > 1.0:
            self.rate_hist.popleft()
        self.v_rate.set(f"{len(self.rate_hist)} pkt/s  ·  {row['src']}")
        labels = self.telem_labels
        labels["STATE"].configure(text=state, foreground=(BAD if state == "ARMED" or
                                                          state == "FAILSAFE" else GOOD))
        flags = core.decode_arm_flags(row["arm_flags"])
        labels["ARM CHECKS"].configure(text=flags if flags != "READY" else "READY",
                                       foreground=GOOD if flags == "READY" else WARN)
        labels["LINK QUALITY"].configure(text=f"{row['lq']} %",
                                         foreground=GOOD if row["lq"] > 80 else WARN)
        labels["RSSI"].configure(text=f"{row['rssi_dbm']} dBm")
        labels["BATTERY"].configure(text=f"{row['batt_v']:.2f} V",
                                    foreground=GOOD if row["batt_v"] > 3.5 else BAD)
        labels["LOOP TIME"].configure(text=f"{row['loop_us']} µs")
        labels["SEQ / RATE"].configure(text=f"#{row['seq']:3d} / {len(self.rate_hist)} Hz")
        labels["MOTORS M1..M4"].configure(
            text=f"{row['m1']:3d} {row['m2']:3d} {row['m3']:3d} {row['m4']:3d}")
        self.charts[0].push({"roll": row["roll_deg"], "pitch": row["pitch_deg"]})
        self.charts[1].push({"M1": row["m1"], "M2": row["m2"],
                             "M3": row["m3"], "M4": row["m4"]})
        self.charts[2].push({"batt": row["batt_v"]})
        self.chart_dirty = True
        if self.v_csv.get():
            self._csv_write(row)

    # -- lifecycle ---------------------------------------------------------
    def on_close(self):
        self.stop_listening()
        if self.demo_fw:
            self.demo_fw.stop()
        st = self.settings
        st.update({
            "host": self.v_host.get().strip(),
            "param_port": self.v_param_port.get(),
            "telem_port": self.v_telem_port.get(),
            "com_port": self.v_com.get().strip(),
            "baud": self._baud(),
            "firmware": self.v_firmware.get(),
            "erase_flash": self.v_erase.get(),
        })
        core.save_settings(st)
        self.root.destroy()


def main(argv=None):
    ap = argparse.ArgumentParser(description=f"{core.APP_NAME} — flasher & PID tuner")
    ap.add_argument("--demo", action="store_true", help="Run built-in simulated firmware")
    ap.add_argument("--host", help="Drone IP for parameter commands (default 192.168.4.1)")
    ap.add_argument("--param-port", type=int, help="UDP parameter port (default 14550)")
    ap.add_argument("--telem-port", type=int, help="UDP telemetry listen port (default 14550)")
    ap.add_argument("--self-test", action="store_true", help="Run headless self-tests and exit")
    ap.add_argument("--version", action="version", version=f"{core.APP_NAME} {core.VERSION}")
    args = ap.parse_args(argv)

    if args.self_test:
        # Frozen (PyInstaller) builds carry test_studio/telemetry as bundled
        # source in sys._MEIPASS; plain runs import them from the repo tree.
        meipass = getattr(sys, "_MEIPASS", None)
        if meipass and meipass not in sys.path:
            sys.path.insert(0, meipass)
        import test_studio
        return test_studio.run_self_tests()

    global tk, ttk, filedialog, messagebox
    try:
        import tkinter as _tk
        from tkinter import ttk as _ttk, filedialog as _fd, messagebox as _mb
    except ImportError:
        print("ERROR: tkinter is required for the GUI. On Windows install Python from\n"
              "       python.org with the 'tcl/tk and IDLE' option enabled.\n"
              "       Headless checks: python mpfc_studio.py --self-test", file=sys.stderr)
        return 1
    tk, ttk, filedialog, messagebox = _tk, _ttk, _fd, _mb
    app = StudioApp(args)
    app.root.mainloop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
