"""
gui.py — Tkinter control panel: joint sliders, live telemetry, keyframe
timeline with easing, and transport controls.

Runs on the main thread. It never touches moteus directly — every read and
write goes through SharedState, which the control thread polls at 50 Hz.
"""

from __future__ import annotations

import math
import tkinter as tk
from tkinter import filedialog, messagebox
from typing import Optional

from config import JOINT_DEFS, MANUAL_HOME_MOTOR_ID, position_range
from keyframes import EaseType, record_keyframe_from_state
from models import InputMode, SharedState


class CineWaveGUI:
    BG = "#0d1117"
    BG_CARD = "#161b22"
    BG_TIMELINE = "#0d1117"
    FG = "#c9d1d9"
    FG_DIM = "#484f58"
    ACCENT = "#58a6ff"
    RED = "#f85149"
    GREEN = "#3fb950"
    ORANGE = "#d29922"
    PURPLE = "#bc8cff"
    YELLOW = "#e3b341"
    CYAN = "#39d2c0"

    # Per-joint track colors for the timeline
    TRACK_COLORS = {
        1: "#58a6ff", 2: "#3fb950", 3: "#bc8cff",
        4: "#e3b341", 5: "#39d2c0", 6: "#f85149",
    }

    FONT = ("Consolas", 11)
    FONT_SM = ("Consolas", 9)
    FONT_LG = ("Consolas", 14, "bold")
    FONT_TITLE = ("Consolas", 18, "bold")
    FONT_XS = ("Consolas", 8)

    # Timeline geometry
    TL_TRACK_H = 28        # height per joint track
    TL_HEADER_H = 24       # header row with time labels
    TL_PAD_LEFT = 72       # space for joint labels
    TL_PAD_RIGHT = 16
    TL_DOT_R = 6           # keyframe dot radius
    TL_PIXELS_PER_SEC = 80  # zoom level

    def __init__(self, state: SharedState):
        self.state = state
        self.root = tk.Tk()
        self.root.title("CineWave Control")
        self.root.configure(bg=self.BG)
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self.root.minsize(900, 740)

        self.sliders: dict[int, tk.Scale] = {}
        self.readouts: dict[int, dict[str, tk.Label]] = {}
        self.status_label: Optional[tk.Label] = None
        self.estop_btn: Optional[tk.Button] = None
        self.mode_btn: Optional[tk.Button] = None
        self.manual_home_btn: Optional[tk.Button] = None
        self.gamepad_indicator: Optional[tk.Label] = None
        self.speed_label: Optional[tk.Label] = None
        self.axis_bars: dict[str, tk.Canvas] = {}

        # Timeline state
        self.tl_canvas: Optional[tk.Canvas] = None
        self.tl_selected_kf: Optional[int] = None
        self.tl_drag_kf: Optional[int] = None
        self.tl_drag_start_x: float = 0
        self.tl_drag_start_time: float = 0
        self.tl_scroll_offset: float = 0.0  # horizontal scroll in seconds

        # Keyframe editor widgets
        self.kf_time_var = tk.StringVar(value="")
        self.kf_ease_var = tk.StringVar(value=EaseType.EASE_IN_OUT.value)
        self.kf_pos_vars: dict[int, tk.StringVar] = {}
        self.kf_editor_frame: Optional[tk.Frame] = None

        self.play_btn: Optional[tk.Button] = None
        self.loop_var = tk.BooleanVar(value=False)

        self._build_ui()
        self._poll_state()

    # ── UI Construction ──────────────────────────────────────────────────

    def _build_ui(self):
        root = self.root

        # ── Header ──
        header = tk.Frame(root, bg=self.BG)
        header.pack(fill="x", padx=20, pady=(16, 4))

        tk.Label(
            header, text="CineWave", font=self.FONT_TITLE,
            bg=self.BG, fg=self.ACCENT,
        ).pack(side="left")
        tk.Label(
            header, text="  Arm Control", font=("Consolas", 14),
            bg=self.BG, fg=self.FG_DIM,
        ).pack(side="left", pady=(4, 0))

        btn_frame = tk.Frame(header, bg=self.BG)
        btn_frame.pack(side="right")

        self.estop_btn = tk.Button(
            btn_frame, text="E-STOP", font=("Consolas", 12, "bold"),
            bg=self.RED, fg="#ffffff", activebackground="#da3633",
            relief="flat", padx=16, pady=4, command=self._toggle_estop,
        )
        self.estop_btn.pack(side="right", padx=(8, 0))

        self.mode_btn = tk.Button(
            btn_frame, text="Mode: SLIDERS", font=self.FONT,
            bg=self.BG_CARD, fg=self.ACCENT, activebackground="#21262d",
            relief="flat", padx=12, pady=4, command=self._toggle_mode,
        )
        self.mode_btn.pack(side="right", padx=(8, 0))

        tk.Button(
            btn_frame, text="Zero All", font=self.FONT,
            bg=self.BG_CARD, fg=self.FG, activebackground="#21262d",
            relief="flat", padx=12, pady=4, command=self._zero_all,
        ).pack(side="right")

        # Startup handshake: the control loop parks here until J3 is placed
        # by hand and confirmed, because J3 has no hard stop to home against.
        self.manual_home_btn = tk.Button(
            btn_frame, text=f"Confirm J{MANUAL_HOME_MOTOR_ID}", font=self.FONT,
            bg=self.ORANGE, fg="#000000", activebackground="#b8860b",
            relief="flat", padx=12, pady=4, command=self._confirm_manual_home,
        )
        self.manual_home_btn.pack(side="right", padx=(0, 8))

        # ── Status bar ──
        status_frame = tk.Frame(root, bg=self.BG)
        status_frame.pack(fill="x", padx=24, pady=(4, 2))
        self.status_label = tk.Label(
            status_frame, text="Initializing...", font=self.FONT_SM,
            bg=self.BG, fg=self.ORANGE, anchor="w",
        )
        self.status_label.pack(side="left")

        # ── Gamepad info bar ──
        gamepad_frame = tk.Frame(root, bg=self.BG)
        gamepad_frame.pack(fill="x", padx=24, pady=(0, 8))
        self.gamepad_indicator = tk.Label(
            gamepad_frame, text="Gamepad: searching...", font=self.FONT_SM,
            bg=self.BG, fg=self.FG_DIM, anchor="w",
        )
        self.gamepad_indicator.pack(side="left")
        self.speed_label = tk.Label(
            gamepad_frame, text="Speed: 1.0x", font=self.FONT_SM,
            bg=self.BG, fg=self.FG_DIM, anchor="w",
        )
        self.speed_label.pack(side="left", padx=(20, 0))
        for axis_name in ("LX", "LY", "RX", "RY"):
            tk.Label(
                gamepad_frame, text=f" {axis_name}:", font=self.FONT_SM,
                bg=self.BG, fg=self.FG_DIM,
            ).pack(side="left", padx=(12, 0))
            canvas = tk.Canvas(gamepad_frame, width=60, height=12,
                               bg="#21262d", highlightthickness=0)
            canvas.pack(side="left", padx=(2, 0))
            self.axis_bars[axis_name] = canvas

        # ── Joint cards ──
        slider_frame = tk.Frame(root, bg=self.BG)
        slider_frame.pack(fill="x", padx=20, pady=(0, 4))

        for jdef in JOINT_DEFS:
            motor_id = jdef["motor_id"]
            position_min, position_max = position_range(jdef)

            card = tk.Frame(slider_frame, bg=self.BG_CARD,
                            highlightthickness=1, highlightbackground="#21262d")
            card.pack(fill="x", pady=3)

            left = tk.Frame(card, bg=self.BG_CARD, width=200)
            left.pack(side="left", fill="y", padx=(12, 0), pady=6)
            left.pack_propagate(False)

            tk.Label(left, text=jdef["label"], font=self.FONT_LG,
                     bg=self.BG_CARD, fg=self.ACCENT).pack(anchor="w")

            if jdef.get("needs_homing", False):
                offset = jdef.get("hard_stop_to_center", "unset")
                tk.Label(left, text=f"offset: {offset} rev", font=self.FONT_SM,
                         bg=self.BG_CARD, fg=self.FG_DIM).pack(anchor="w")

            readouts = {}
            for key, lbl in [("pos", "Pos"), ("vel", "Vel"),
                             ("torque", "Trq"), ("target", "Tgt")]:
                row = tk.Frame(left, bg=self.BG_CARD)
                row.pack(anchor="w", pady=1)
                tk.Label(row, text=f"{lbl}:", font=self.FONT_SM,
                         bg=self.BG_CARD, fg=self.FG_DIM,
                         width=4, anchor="e").pack(side="left")
                val_label = tk.Label(row, text="---", font=self.FONT_SM,
                                     bg=self.BG_CARD, fg=self.FG, anchor="w")
                val_label.pack(side="left", padx=(4, 0))
                readouts[key] = val_label
            self.readouts[motor_id] = readouts

            slider = tk.Scale(
                card, from_=position_min, to=position_max, orient="horizontal",
                resolution=0.01, length=380, sliderlength=20,
                font=self.FONT_SM, bg=self.BG_CARD, fg=self.FG,
                troughcolor="#21262d", activebackground=self.ACCENT,
                highlightthickness=0, borderwidth=0, label="motor rev",
                command=lambda val, m=motor_id: self._on_slider(m, float(val)),
            )
            slider.set(max(position_min, min(position_max, 0.0)))
            slider.pack(side="right", fill="x", expand=True, padx=(8, 12), pady=6)
            self.sliders[motor_id] = slider

        # ── Keyframe Transport & Timeline ────────────────────────────────

        tk.Frame(root, bg="#21262d", height=1).pack(
            fill="x", padx=20, pady=(6, 0))

        tl_header = tk.Frame(root, bg=self.BG)
        tl_header.pack(fill="x", padx=20, pady=(8, 2))

        tk.Label(tl_header, text="Keyframe Timeline", font=self.FONT_LG,
                 bg=self.BG, fg=self.YELLOW).pack(side="left")

        transport = tk.Frame(tl_header, bg=self.BG)
        transport.pack(side="right")

        tk.Button(transport, text="Load", font=self.FONT_SM,
                  bg=self.BG_CARD, fg=self.FG, relief="flat", padx=8,
                  command=self._load_keyframes).pack(side="right", padx=2)
        tk.Button(transport, text="Save", font=self.FONT_SM,
                  bg=self.BG_CARD, fg=self.FG, relief="flat", padx=8,
                  command=self._save_keyframes).pack(side="right", padx=2)
        tk.Button(transport, text="Clear", font=self.FONT_SM,
                  bg=self.BG_CARD, fg=self.RED, relief="flat", padx=8,
                  command=self._clear_keyframes).pack(side="right", padx=2)
        tk.Button(transport, text="Delete KF", font=self.FONT_SM,
                  bg=self.BG_CARD, fg=self.ORANGE, relief="flat", padx=8,
                  command=self._delete_selected_kf).pack(side="right", padx=2)

        tk.Checkbutton(transport, text="Loop", font=self.FONT_SM,
                       bg=self.BG, fg=self.FG, selectcolor=self.BG_CARD,
                       activebackground=self.BG, activeforeground=self.FG,
                       variable=self.loop_var,
                       command=self._on_loop_toggle).pack(side="right", padx=6)

        self.play_btn = tk.Button(
            transport, text="▶ Play", font=("Consolas", 11, "bold"),
            bg=self.GREEN, fg="#000000", relief="flat", padx=14,
            command=self._toggle_playback,
        )
        self.play_btn.pack(side="right", padx=(0, 8))

        tk.Button(transport, text="⏺ Record", font=self.FONT,
                  bg=self.BG_CARD, fg=self.RED, activebackground="#21262d",
                  relief="flat", padx=10,
                  command=self._record_keyframe).pack(side="right", padx=2)

        # ── Timeline canvas ──
        tl_container = tk.Frame(root, bg=self.BG_TIMELINE)
        tl_container.pack(fill="both", expand=True, padx=20, pady=(0, 2))

        tl_h = self.TL_HEADER_H + len(JOINT_DEFS) * self.TL_TRACK_H + 8
        self.tl_canvas = tk.Canvas(
            tl_container, bg=self.BG_TIMELINE, highlightthickness=0, height=tl_h,
        )
        self.tl_canvas.pack(fill="both", expand=True)

        self.tl_canvas.bind("<Button-1>", self._tl_click)
        self.tl_canvas.bind("<B1-Motion>", self._tl_drag)
        self.tl_canvas.bind("<ButtonRelease-1>", self._tl_release)
        self.tl_canvas.bind("<Button-3>", self._tl_right_click)
        self.tl_canvas.bind("<MouseWheel>", self._tl_scroll)
        self.tl_canvas.bind("<Button-4>", self._tl_scroll)
        self.tl_canvas.bind("<Button-5>", self._tl_scroll)

        # ── Keyframe Editor (below timeline) ──
        self.kf_editor_frame = tk.Frame(root, bg=self.BG_CARD)
        self.kf_editor_frame.pack(fill="x", padx=20, pady=(2, 4))
        self._build_kf_editor()

        # ── Legend ──
        legend = tk.Frame(root, bg=self.BG)
        legend.pack(fill="x", padx=24, pady=(0, 10))
        tk.Label(
            legend,
            text=("Keyboard: Esc=E-Stop  Space=Zero  Tab=Mode  R=Record KF  P=Play   |   "
                  "Gamepad: A=Mode  B=E-Stop  X=Zero  Y=Record KF  D-pad=Speed   |   "
                  "Timeline: Click=Select  Drag=Move  Right-Click=Delete  Scroll=Pan"),
            font=("Consolas", 8), bg=self.BG, fg=self.FG_DIM,
        ).pack(anchor="w")

        # ── Keyboard shortcuts ──
        root.bind("<Escape>", lambda e: self._toggle_estop())
        root.bind("<space>", lambda e: self._zero_all())
        root.bind("<Tab>", lambda e: self._toggle_mode())
        root.bind("r", lambda e: self._record_keyframe())
        root.bind("R", lambda e: self._record_keyframe())
        root.bind("p", lambda e: self._toggle_playback())
        root.bind("P", lambda e: self._toggle_playback())

    def _build_kf_editor(self):
        """Build the keyframe property editor row."""
        f = self.kf_editor_frame
        for w in f.winfo_children():
            w.destroy()

        tk.Label(f, text="Selected KF:", font=self.FONT_SM,
                 bg=self.BG_CARD, fg=self.FG_DIM).pack(side="left", padx=(8, 4))

        tk.Label(f, text="t=", font=self.FONT_SM,
                 bg=self.BG_CARD, fg=self.FG_DIM).pack(side="left")
        time_entry = tk.Entry(f, textvariable=self.kf_time_var, width=6,
                              font=self.FONT_SM, bg="#21262d", fg=self.FG,
                              insertbackground=self.FG, relief="flat")
        time_entry.pack(side="left", padx=(0, 8))
        time_entry.bind("<Return>", self._on_kf_time_edit)

        tk.Label(f, text="Ease:", font=self.FONT_SM,
                 bg=self.BG_CARD, fg=self.FG_DIM).pack(side="left", padx=(4, 2))

        ease_menu = tk.OptionMenu(
            f, self.kf_ease_var, *[e.value for e in EaseType],
            command=self._on_kf_ease_change,
        )
        ease_menu.configure(font=self.FONT_XS, bg="#21262d", fg=self.FG,
                            activebackground="#30363d", highlightthickness=0,
                            relief="flat")
        ease_menu["menu"].configure(font=self.FONT_XS, bg="#21262d", fg=self.FG)
        ease_menu.pack(side="left", padx=(0, 12))

        # Per-joint position entries
        for jdef in JOINT_DEFS:
            motor_id = jdef["motor_id"]
            color = self.TRACK_COLORS.get(motor_id, self.FG)
            if motor_id not in self.kf_pos_vars:
                self.kf_pos_vars[motor_id] = tk.StringVar(value="")

            tk.Label(f, text=f"J{motor_id}:", font=self.FONT_SM,
                     bg=self.BG_CARD, fg=color).pack(side="left", padx=(4, 0))
            ent = tk.Entry(f, textvariable=self.kf_pos_vars[motor_id], width=7,
                           font=self.FONT_SM, bg="#21262d", fg=self.FG,
                           insertbackground=self.FG, relief="flat")
            ent.pack(side="left", padx=(0, 6))
            ent.bind("<Return>", lambda e, m=motor_id: self._on_kf_pos_edit(m))

    # ── Keyframe Actions ─────────────────────────────────────────────────

    def _record_keyframe(self):
        record_keyframe_from_state(self.state)
        # Recording always appends at the end of the timeline
        self.tl_selected_kf = self.state.keyframes.count() - 1
        self._update_kf_editor()

    def _toggle_playback(self):
        store = self.state.keyframes
        if store.is_playing():
            store.stop_playback()
        elif store.count() >= 2:
            store.looping = self.loop_var.get()
            store.start_playback(from_time=0.0)

    def _on_loop_toggle(self):
        self.state.keyframes.looping = self.loop_var.get()

    def _clear_keyframes(self):
        self.state.keyframes.clear()
        self.tl_selected_kf = None
        self._update_kf_editor()

    def _delete_selected_kf(self):
        if self.tl_selected_kf is not None:
            self.state.keyframes.remove(self.tl_selected_kf)
            self.tl_selected_kf = None
            self._update_kf_editor()

    def _save_keyframes(self):
        path = filedialog.asksaveasfilename(
            defaultextension=".json", filetypes=[("JSON", "*.json")],
            title="Save Keyframes",
        )
        if path:
            self.state.keyframes.save_to_file(path)

    def _load_keyframes(self):
        path = filedialog.askopenfilename(
            filetypes=[("JSON", "*.json")], title="Load Keyframes",
        )
        if path:
            try:
                self.state.keyframes.load_from_file(path)
                self.tl_selected_kf = None
                self._update_kf_editor()
            except Exception as e:
                messagebox.showerror("Load Error", str(e))

    # ── Keyframe Editor Callbacks ────────────────────────────────────────

    def _update_kf_editor(self):
        """Sync editor fields to the currently selected keyframe."""
        kfs = self.state.keyframes.get_all()
        idx = self.tl_selected_kf
        if idx is None or idx < 0 or idx >= len(kfs):
            self.kf_time_var.set("")
            self.kf_ease_var.set(EaseType.EASE_IN_OUT.value)
            for v in self.kf_pos_vars.values():
                v.set("")
            return

        kf = kfs[idx]
        self.kf_time_var.set(f"{kf.time:.2f}")
        self.kf_ease_var.set(kf.ease_type.value)
        for jdef in JOINT_DEFS:
            motor_id = jdef["motor_id"]
            self.kf_pos_vars[motor_id].set(f"{kf.positions.get(motor_id, 0.0):.3f}")

    def _reselect_after_sort(self, new_t: float):
        """Keyframes re-sort on any time edit — follow the moved one by time."""
        for i, kf in enumerate(self.state.keyframes.get_all()):
            if abs(kf.time - new_t) < 1e-3:
                self.tl_selected_kf = i
                return i
        return None

    def _on_kf_time_edit(self, event=None):
        idx = self.tl_selected_kf
        if idx is None:
            return
        try:
            new_t = max(0.0, float(self.kf_time_var.get()))
        except ValueError:
            return
        self.state.keyframes.update_keyframe_time(idx, new_t)
        self._reselect_after_sort(new_t)
        self._update_kf_editor()

    def _on_kf_ease_change(self, value):
        idx = self.tl_selected_kf
        if idx is None:
            return
        for et in EaseType:
            if et.value == value:
                self.state.keyframes.update_keyframe_ease(idx, et)
                break

    def _on_kf_pos_edit(self, motor_id: int, event=None):
        idx = self.tl_selected_kf
        if idx is None:
            return
        try:
            val = float(self.kf_pos_vars[motor_id].get())
        except ValueError:
            return
        # Clamp to the joint's travel so playback can't command past a limit
        jdef = next((j for j in JOINT_DEFS if j["motor_id"] == motor_id), None)
        if jdef is not None:
            position_min, position_max = position_range(jdef)
            val = max(position_min, min(position_max, val))
            self.kf_pos_vars[motor_id].set(f"{val:.3f}")
        self.state.keyframes.update_keyframe_position(idx, motor_id, val)

    # ── Timeline Canvas Drawing ──────────────────────────────────────────

    def _time_to_x(self, t: float) -> float:
        return self.TL_PAD_LEFT + (t - self.tl_scroll_offset) * self.TL_PIXELS_PER_SEC

    def _x_to_time(self, x: float) -> float:
        return (x - self.TL_PAD_LEFT) / self.TL_PIXELS_PER_SEC + self.tl_scroll_offset

    def _draw_timeline(self):
        c = self.tl_canvas
        c.delete("all")
        w = c.winfo_width()
        h = c.winfo_height()
        if w < 10:
            return

        kfs = self.state.keyframes.get_all()
        header_y = self.TL_HEADER_H
        track_h = self.TL_TRACK_H

        t_min = self.tl_scroll_offset
        t_max = self._x_to_time(w)

        # ── Time ruler: ticks every 0.5 s, labels every 1 s ──
        t = max(0.0, math.floor(t_min * 2) / 2)
        while t <= t_max + 0.5:
            x = self._time_to_x(t)
            if self.TL_PAD_LEFT <= x <= w:
                is_major = abs(t - round(t)) < 0.01
                tick_h = header_y - 4 if is_major else 8
                c.create_line(x, header_y - tick_h, x, header_y,
                              fill=self.FG_DIM if is_major else "#30363d", width=1)
                if is_major:
                    c.create_text(x, 4, text=f"{t:.0f}s", anchor="n",
                                  fill=self.FG_DIM, font=self.FONT_XS)
            t += 0.5

        # ── Track backgrounds & labels ──
        for i, jdef in enumerate(JOINT_DEFS):
            motor_id = jdef["motor_id"]
            y0 = header_y + i * track_h
            ymid = y0 + track_h / 2

            c.create_rectangle(0, y0, w, y0 + track_h,
                               fill="#0f1319" if i % 2 == 0 else "#12171e",
                               outline="")
            c.create_text(8, ymid, text=f"J{motor_id}", anchor="w",
                          fill=self.TRACK_COLORS.get(motor_id, self.FG), font=self.FONT_SM)
            c.create_line(self.TL_PAD_LEFT, ymid, w, ymid,
                          fill="#21262d", width=1, dash=(2, 4))

        # ── Keyframe dots & connecting segments ──
        for i, jdef in enumerate(JOINT_DEFS):
            motor_id = jdef["motor_id"]
            ymid = header_y + i * track_h + track_h / 2
            color = self.TRACK_COLORS.get(motor_id, self.FG)

            prev_x = None
            for ki, kf in enumerate(kfs):
                if motor_id not in kf.positions:
                    continue
                x = self._time_to_x(kf.time)

                if prev_x is not None and self.TL_PAD_LEFT <= x:
                    # Dashed segment = eased, solid = linear
                    dash = () if kf.ease_type == EaseType.LINEAR else (4, 2)
                    c.create_line(prev_x, ymid, x, ymid,
                                  fill="#21262d", width=1, dash=dash)
                prev_x = x

                if x < self.TL_PAD_LEFT - 10 or x > w + 10:
                    continue

                r = self.TL_DOT_R
                is_selected = (ki == self.tl_selected_kf)
                c.create_oval(x - r, ymid - r, x + r, ymid + r, fill=color,
                              outline=self.YELLOW if is_selected else "",
                              width=2 if is_selected else 0, tags=f"kf_{ki}")

        # ── Playback cursor ──
        if self.state.keyframes.is_playing():
            px = self._time_to_x(self.state.keyframes.get_playback_time())
            if self.TL_PAD_LEFT <= px <= w:
                c.create_line(px, 0, px, h, fill=self.RED, width=2)

        # ── Selection marker ──
        if self.tl_selected_kf is not None and 0 <= self.tl_selected_kf < len(kfs):
            sx = self._time_to_x(kfs[self.tl_selected_kf].time)
            c.create_line(sx, 0, sx, h, fill=self.YELLOW, width=1, dash=(3, 3))

    # ── Timeline Mouse Events ────────────────────────────────────────────

    def _find_kf_at(self, x: float, y: float) -> Optional[int]:
        """Return index of the keyframe near (x, y), or None."""
        hit_r = self.TL_DOT_R + 4
        for ki, kf in enumerate(self.state.keyframes.get_all()):
            kx = self._time_to_x(kf.time)
            if abs(x - kx) >= hit_r:
                continue
            for i, jdef in enumerate(JOINT_DEFS):
                if jdef["motor_id"] not in kf.positions:
                    continue
                ymid = self.TL_HEADER_H + i * self.TL_TRACK_H + self.TL_TRACK_H / 2
                if abs(y - ymid) < hit_r:
                    return ki
        return None

    def _tl_click(self, event):
        idx = self._find_kf_at(event.x, event.y)
        if idx is not None:
            kfs = self.state.keyframes.get_all()
            self.tl_selected_kf = idx
            self.tl_drag_kf = idx
            self.tl_drag_start_x = event.x
            self.tl_drag_start_time = kfs[idx].time
        else:
            self.tl_selected_kf = None
            self.tl_drag_kf = None
        self._update_kf_editor()

    def _tl_drag(self, event):
        if self.tl_drag_kf is None:
            return
        dt = (event.x - self.tl_drag_start_x) / self.TL_PIXELS_PER_SEC
        new_t = max(0.0, self.tl_drag_start_time + dt)
        self.state.keyframes.update_keyframe_time(self.tl_drag_kf, new_t)
        found = self._reselect_after_sort(new_t)
        if found is not None:
            self.tl_drag_kf = found
        self._update_kf_editor()

    def _tl_release(self, event):
        self.tl_drag_kf = None

    def _tl_right_click(self, event):
        idx = self._find_kf_at(event.x, event.y)
        if idx is None:
            return
        self.state.keyframes.remove(idx)
        if self.tl_selected_kf == idx:
            self.tl_selected_kf = None
        elif self.tl_selected_kf is not None and self.tl_selected_kf > idx:
            self.tl_selected_kf -= 1
        self._update_kf_editor()

    def _tl_scroll(self, event):
        # Horizontal pan. Button-4/5 (X11) carry no .delta, so check .num first.
        up = getattr(event, "num", 0) == 4 or getattr(event, "delta", 0) > 0
        self.tl_scroll_offset = max(0.0, self.tl_scroll_offset + (-0.5 if up else 0.5))

    # ── Slider / Mode Callbacks ──────────────────────────────────────────

    def _on_slider(self, motor_id: int, value: float):
        # Ignore programmatic .set() during gamepad/playback — those write the
        # target themselves, and echoing it back would fight the control loop.
        if (self.state.get_mode() == InputMode.SLIDERS
                and not self.state.keyframes.is_playing()):
            self.state.set_target(motor_id, value)

    def _sync_sliders(self):
        """Pull slider positions from state (gamepad, playback, fault re-sync)."""
        snapshot = self.state.get_joint_snapshot()
        for motor_id, slider in self.sliders.items():
            joint = snapshot.get(motor_id)
            if joint is not None and abs(slider.get() - joint.target_rev) > 1e-3:
                slider.set(joint.target_rev)

    def _zero_all(self):
        for motor_id, slider in self.sliders.items():
            slider.set(0.0)
            self.state.set_target(motor_id, 0.0)

    def _confirm_manual_home(self):
        self.state.confirm_manual_home()

    def _toggle_estop(self):
        # Targets are deliberately left alone: the control loop re-syncs every
        # target to the motor's actual position while E-Stop is active, so the
        # arm does not lurch when it clears.
        if self.state.is_estopped():
            self.state.clear_estop()
        else:
            self.state.trigger_estop()

    def _toggle_mode(self):
        if self.state.toggle_mode() == InputMode.SLIDERS:
            self._sync_sliders()

    def _draw_axis_bar(self, canvas: tk.Canvas, value: float):
        canvas.delete("all")
        w = int(canvas.cget("width"))
        h = int(canvas.cget("height"))
        center_x = w // 2
        canvas.create_line(center_x, 0, center_x, h, fill="#484f58", width=1)
        if abs(value) > 0.01:
            bar_w = int(abs(value) * (w // 2))
            x0, x1 = ((center_x, center_x + bar_w) if value > 0
                      else (center_x - bar_w, center_x))
            canvas.create_rectangle(x0, 1, x1, h - 1, fill=self.ACCENT, outline="")

    # ── Poll Loop ────────────────────────────────────────────────────────

    def _poll_state(self):
        snapshot = self.state.get_joint_snapshot()
        mode = self.state.get_mode()
        gamepad = self.state.get_gamepad()
        speed = self.state.get_speed()
        is_playing = self.state.keyframes.is_playing()
        estopped = self.state.is_estopped()

        for motor_id, labels in self.readouts.items():
            joint = snapshot.get(motor_id)
            if joint is None:
                continue
            labels["pos"].configure(text=f"{joint.actual_rev:+.3f} rev",
                                    fg=self.GREEN if joint.enabled else self.RED)
            labels["vel"].configure(text=f"{joint.actual_vel:+.3f} rev/s")
            labels["torque"].configure(text=f"{joint.actual_torque:+.3f} Nm")
            labels["target"].configure(
                text=f"{joint.target_rev:+.3f} rev",
                fg=self.RED if is_playing
                else (self.PURPLE if mode == InputMode.GAMEPAD else self.FG))

        # Anything that moves targets behind the slider's back: gamepad,
        # playback, and the E-Stop / fault re-sync in the control loop.
        if mode == InputMode.GAMEPAD or is_playing or estopped:
            self._sync_sliders()

        if mode == InputMode.GAMEPAD:
            self.mode_btn.configure(text="Mode: GAMEPAD", fg=self.PURPLE)
        else:
            self.mode_btn.configure(text="Mode: SLIDERS", fg=self.ACCENT)

        if gamepad.connected:
            self.gamepad_indicator.configure(
                text=f"Gamepad: {gamepad.device_name}", fg=self.GREEN)
        else:
            self.gamepad_indicator.configure(
                text="Gamepad: searching...", fg=self.FG_DIM)

        self.speed_label.configure(text=f"Speed: {speed:.1f}x")

        self._draw_axis_bar(self.axis_bars["LX"], gamepad.left_x)
        self._draw_axis_bar(self.axis_bars["LY"], gamepad.left_y)
        self._draw_axis_bar(self.axis_bars["RX"], gamepad.right_x)
        self._draw_axis_bar(self.axis_bars["RY"], gamepad.right_y)

        status = self.state.get_status()
        if estopped:
            color = self.RED
        elif is_playing:
            color = self.CYAN
        elif "Ready" in status:
            color = self.GREEN
        elif "Homing" in status or "Initializing" in status:
            color = self.ORANGE
        else:
            color = self.FG
        self.status_label.configure(text=status, fg=color)

        if estopped:
            self.estop_btn.configure(text="RESET", bg=self.ORANGE)
        else:
            self.estop_btn.configure(text="E-STOP", bg=self.RED)

        # The confirm button only matters until the handshake is done
        if self.state.is_manual_home_confirmed():
            self.manual_home_btn.configure(text=f"J{MANUAL_HOME_MOTOR_ID} ✓", bg=self.BG_CARD,
                                  fg=self.GREEN, state="disabled")

        if is_playing:
            self.play_btn.configure(text="⏹ Stop", bg=self.RED)
        else:
            self.play_btn.configure(text="▶ Play", bg=self.GREEN)

        self._draw_timeline()
        self.root.after(40, self._poll_state)

    def _on_close(self):
        self.state.keyframes.stop_playback()
        self.state.request_shutdown()
        self.root.after(300, self.root.destroy)

    def run(self):
        self.root.mainloop()
