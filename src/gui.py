"""
gui.py — Tkinter control panel: joint sliders, live telemetry, keyframe
timeline with easing, and transport controls.

Runs on the main thread. It never touches moteus directly — every read and
write goes through SharedState, which the control thread polls at 50 Hz.

Layout is three bands: a header carrying the identity and the four global
actions, a body split into a joint column and a timeline column, and a status
bar. The split is the point — telemetry and the timeline are watched at the
same time while blocking a shot, and stacking them meant scrolling between two
things you need to see together.

Look and feel lives in theme.py (tokens) and widgets.py (canvas-drawn
controls). Nothing in this file should contain a raw hex color or font name.
"""

from __future__ import annotations

import math
import tkinter as tk
from tkinter import filedialog, messagebox
from typing import Optional

import demo
import theme as t
import widgets as w
from config import (
    JOINT_DEFS,
    MANUAL_HOME_MOTOR_ID,
    joint_torque_limit,
    position_range,
)
from keyframes import EaseType, record_keyframe_from_state
from models import InputMode, SharedState
from sim import is_active as sim_active


class CineWaveGUI:

    # ── Timeline geometry ────────────────────────────────────────────────
    TL_GUTTER = 58          # left column holding the track labels
    TL_RULER_H = 24         # time ruler across the top
    TL_TRACK_MIN_H = 34     # tracks share the panel height evenly, never less
    TL_TRACK_PAD = 9        # headroom above/below a track's curve
    TL_CURVE_STEP = 4       # px between motion-curve samples
    TL_DOT_R = 5            # keyframe marker half-diagonal
    TL_ZOOM_DEFAULT = 80    # pixels per second
    TL_ZOOM_MIN = 12
    TL_ZOOM_MAX = 400

    RAIL_LANE = 8           # px reserved beside the joint cards for the rail

    POLL_MS = 40

    def __init__(self, state: SharedState, demo_move: bool = False,
                 autoplay: bool = False):
        self.state = state
        self.simulated = sim_active()

        # Load the canned move onto the timeline. See demo.py; main.py decides
        # when to ask.
        self._demo_load = demo_move

        # ...and, separately, whether to START it the moment the control loop
        # reports Ready. In simulation that is the whole point — the panel
        # demonstrates itself instead of opening on an empty inset, and nothing
        # moves either way.
        #
        # SPLIT FROM THE ABOVE 2026-08-16, when `main.py --demo` made this
        # reachable on the hardware. Auto-play on a real arm means the six axes
        # begin a looping move seconds after homing finishes, with the operator
        # having confirmed nothing since Confirm J3 and no opportunity to look
        # at the pose the arm actually came up in. The move is bounded, but
        # "bounded" is not the same as "expected", and the first thing anybody
        # does with a new arm pose is look at it.
        #
        # So on hardware the timeline arrives loaded, Loop armed, playhead at
        # zero, and Play is the operator's.
        self._demo_pending = demo_move and autoplay

        self.root = tk.Tk()
        self.root.title("CineWave Control — SIMULATION"
                        if self.simulated else "CineWave Control")
        self.root.configure(bg=t.BG_APP)
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self.root.minsize(1060, 680)
        self.root.geometry("1320x820")

        # Must precede every widget: the token module resolves its font
        # families by asking a live interpreter what is installed.
        t.init(self.root)

        # Joint column: the cards ride on a canvas so six of them can scroll
        self.joint_canvas: Optional[tk.Canvas] = None
        self._joint_window: Optional[int] = None
        self._joint_content_h: float = 0.0

        # Joint widgets, keyed by motor id
        self.sliders: dict[int, w.Slider] = {}
        self.readouts: dict[int, dict[str, tk.Label]] = {}
        self.joint_dots: dict[int, w.Dot] = {}
        self.joint_states: dict[int, tk.Label] = {}
        self.torque_meters: dict[int, w.Meter] = {}

        # Header / status widgets
        self.status_dot: Optional[w.Dot] = None
        self.status_label: Optional[tk.Label] = None
        self.estop_btn: Optional[w.Button] = None
        self.mode_btn: Optional[w.Button] = None
        self.manual_home_btn: Optional[w.Button] = None
        self.gamepad_dot: Optional[w.Dot] = None
        self.gamepad_indicator: Optional[tk.Label] = None
        self.speed_label: Optional[tk.Label] = None
        self.axis_bars: dict[str, w.AxisBar] = {}

        # Timeline state
        self.tl_canvas: Optional[tk.Canvas] = None
        self.tl_selected_kf: Optional[int] = None
        self.tl_drag_kf: Optional[int] = None
        self.tl_drag_start_x: float = 0
        self.tl_drag_start_time: float = 0
        self.tl_scroll_offset: float = 0.0   # horizontal pan, in seconds
        self.tl_zoom: float = self.TL_ZOOM_DEFAULT
        self._tl_track_h: float = self.TL_TRACK_MIN_H   # set by each redraw
        self._tl_signature: tuple = ()                  # redraw-skip key
        self._curve_key: tuple = ()                     # motion-curve cache
        self._curve_points: dict[int, list[float]] = {}

        # Keyframe editor widgets
        self.kf_time_var = tk.StringVar(value="")
        self.kf_pos_vars: dict[int, tk.StringVar] = {}
        self.kf_ease: Optional[w.Dropdown] = None
        self.kf_fields: Optional[tk.Frame] = None
        self._kf_fields_shown = False
        self.kf_hint: Optional[tk.Label] = None
        self.kf_count_label: Optional[tk.Label] = None

        self.play_btn: Optional[w.Button] = None
        self.loop_btn: Optional[w.ToggleButton] = None

        self._build_ui()
        if self._demo_load:
            self._load_demo_move()
        self._poll_state()

    # ── UI Construction ──────────────────────────────────────────────────

    def _build_ui(self):
        root = self.root
        root.grid_rowconfigure(1, weight=1)
        root.grid_columnconfigure(0, weight=1)

        self._build_header().grid(row=0, column=0, sticky="ew")

        body = tk.Frame(root, bg=t.BG_APP)
        body.grid(row=1, column=0, sticky="nsew")
        body.grid_rowconfigure(0, weight=1)
        body.grid_columnconfigure(0, weight=0, minsize=470)
        body.grid_columnconfigure(1, weight=1)

        self._build_joint_panel(body).grid(row=0, column=0, sticky="nsew")
        self._build_timeline_panel(body).grid(row=0, column=1, sticky="nsew")

        self._build_status_bar().grid(row=2, column=0, sticky="ew")
        self._bind_keys()

    # ── Header ───────────────────────────────────────────────────────────

    def _build_header(self) -> tk.Frame:
        wrap = tk.Frame(self.root, bg=t.BG_PANEL)
        bar = tk.Frame(wrap, bg=t.BG_PANEL)
        bar.pack(fill="x", padx=t.PAD_LG, pady=t.PAD_MD)
        w.hairline(wrap).pack(fill="x", side="bottom")

        tk.Label(bar, text="CineWave", font=t.ui(t.SIZE_TITLE, "bold"),
                 bg=t.BG_PANEL, fg=t.TEXT).pack(side="left")
        tk.Label(bar, text="Arm Control", font=t.ui(t.SIZE_MD),
                 bg=t.BG_PANEL, fg=t.TEXT_DIM).pack(side="left",
                                                    padx=(t.PAD_MD, 0), pady=(6, 0))

        # Loud on purpose: every readout below is fabricated in sim mode, and
        # mistaking one for a live arm is exactly the mistake worth preventing.
        if self.simulated:
            badge = tk.Frame(bar, bg=t.tint(t.VIOLET, t.BG_PANEL, 0.3))
            badge.pack(side="left", padx=(t.PAD_MD, 0), pady=(5, 0))
            tk.Label(badge, text="SIMULATION", font=t.ui(t.SIZE_XS, "bold"),
                     bg=t.tint(t.VIOLET, t.BG_PANEL, 0.3), fg=t.VIOLET,
                     padx=t.PAD_SM, pady=3).pack()

        # Right-hand actions, packed right-to-left so E-Stop owns the corner.
        self.estop_btn = w.Button(
            bar, "E-STOP", self._toggle_estop, variant="danger",
            font=t.ui(t.SIZE_MD, "bold"), height=t.BUTTON_H_LG,
            pad=t.PAD_LG, surface=t.BG_PANEL)
        self.estop_btn.pack(side="right")

        self.mode_btn = w.Button(
            bar, "Mode: SLIDERS", self._toggle_mode, height=t.BUTTON_H_LG,
            surface=t.BG_PANEL, accent=t.ACCENT)
        self.mode_btn.pack(side="right", padx=(0, t.PAD_SM))

        w.Button(bar, "Zero All", self._zero_all, height=t.BUTTON_H_LG,
                 surface=t.BG_PANEL).pack(side="right", padx=(0, t.PAD_SM))

        # Startup handshake: the control loop parks here until J3 is placed
        # by hand and confirmed, because J3 has no hard stop to home against.
        self.manual_home_btn = w.Button(
            bar, f"Confirm J{MANUAL_HOME_MOTOR_ID}", self._confirm_manual_home,
            variant="warn", height=t.BUTTON_H_LG, surface=t.BG_PANEL)
        self.manual_home_btn.pack(side="right", padx=(0, t.PAD_SM))

        return wrap

    # ── Joint panel ──────────────────────────────────────────────────────

    def _build_joint_panel(self, master) -> tk.Frame:
        """The joint column, scrolled.

        Six cards do not fit the minimum window height, and a clipped card is
        the worst outcome available: the readouts it hides are live telemetry,
        and nothing on screen says they exist. So the cards live on a canvas
        that scrolls, with a rail down the right edge whenever there is more
        below. Four joints fill it exactly and it never scrolls at all.
        """
        panel = tk.Frame(master, bg=t.BG_APP)
        w.hairline(panel, horizontal=False).pack(side="right", fill="y")

        outer = tk.Frame(panel, bg=t.BG_APP)
        outer.pack(fill="both", expand=True, padx=t.PAD_LG, pady=t.PAD_LG)

        self._section_label(outer, "JOINTS",
                            f"{len(JOINT_DEFS)} active").pack(fill="x",
                                                              pady=(0, t.PAD_SM))

        self.joint_canvas = tk.Canvas(outer, bg=t.BG_APP, highlightthickness=0,
                                      bd=0, takefocus=0)
        self.joint_canvas.pack(fill="both", expand=True)

        inner = tk.Frame(self.joint_canvas, bg=t.BG_APP)
        self._joint_window = self.joint_canvas.create_window(
            (0, 0), window=inner, anchor="nw")

        for jdef in JOINT_DEFS:
            self._build_joint_card(inner, jdef).pack(fill="x", pady=(0, t.PAD_SM))

        inner.bind("<Configure>", self._on_joint_content_resize)
        self.joint_canvas.bind("<Configure>", self._on_joint_canvas_resize)
        # Wheel events go to the widget under the pointer and do not bubble to
        # its parents, so every card and label needs the binding too — without
        # this the column only scrolls in the gaps between cards.
        self._bind_wheel(self.joint_canvas)
        return panel

    def _bind_wheel(self, widget):
        for sequence in ("<MouseWheel>", "<Button-4>", "<Button-5>"):
            widget.bind(sequence, self._joint_scroll)
        for child in widget.winfo_children():
            self._bind_wheel(child)

    def _on_joint_content_resize(self, event):
        self._joint_content_h = event.height
        self.joint_canvas.configure(scrollregion=(0, 0, event.width, event.height))
        # Deferred: during the first layout pass the canvas has not been given
        # its height yet, and a rail sized against that answer is drawn for a
        # viewport that is about to change.
        self.joint_canvas.after(50, self._draw_joint_rail)

    def _on_joint_canvas_resize(self, event):
        # The cards are packed inside a canvas window, which has no width of
        # its own — without this they collapse to their requested width and
        # stop tracking the column. Short of the full width by the rail's lane:
        # an embedded window sits above every drawn item on a Tk canvas no
        # matter the stacking order, so a full-width card would bury the rail.
        self.joint_canvas.itemconfigure(
            self._joint_window, width=max(1, event.width - self.RAIL_LANE))
        self._clamp_joint_scroll()
        self.joint_canvas.after(50, self._draw_joint_rail)

    def _joint_scroll(self, event):
        up = getattr(event, "num", 0) == 4 or getattr(event, "delta", 0) > 0
        self.joint_canvas.yview_scroll(-1 if up else 1, "units")
        self._clamp_joint_scroll()
        return "break"

    def _clamp_joint_scroll(self):
        """Keep the view inside the content — Tk will happily scroll past it."""
        canvas = self.joint_canvas
        overflow = self._joint_content_h - canvas.winfo_height()
        if overflow <= 0:
            canvas.yview_moveto(0.0)
        elif canvas.canvasy(0) > overflow:
            canvas.yview_moveto(overflow / max(1, self._joint_content_h))
        self._draw_joint_rail()

    def _draw_joint_rail(self):
        """A thumb on the right edge sized to the visible fraction."""
        canvas = self.joint_canvas
        canvas.delete("rail")
        height = canvas.winfo_height()
        content = self._joint_content_h
        if content <= height or height < 10:
            return

        # Canvas items scroll with the content, so the rail is drawn relative
        # to the top of the current view rather than to the content's origin.
        view_top = canvas.canvasy(0)
        x = canvas.winfo_width() - self.RAIL_LANE / 2
        visible = height / content
        top = min(max(view_top / content, 0.0), 1.0 - visible)
        canvas.create_line(x, view_top + top * height,
                           x, view_top + (top + visible) * height,
                           fill=t.BORDER_FOCUS, width=3, capstyle="round",
                           tags="rail")

    def _build_joint_card(self, master, jdef: dict) -> tk.Frame:
        motor_id = jdef["motor_id"]
        color = t.joint_color(motor_id)
        position_min, position_max = position_range(jdef)

        card = tk.Frame(master, bg=t.BG_CARD, highlightthickness=1,
                        highlightbackground=t.BORDER, highlightcolor=t.BORDER)
        pad = tk.Frame(card, bg=t.BG_CARD)
        pad.pack(fill="x", padx=t.PAD_MD, pady=t.PAD_SM + 2)

        # A color bar tying the card to its timeline track.
        tk.Frame(card, bg=color, width=3).place(x=0, y=0, relheight=1.0)

        # ── Row 0: name, live state, measured position ──
        top = tk.Frame(pad, bg=t.BG_CARD)
        top.pack(fill="x")

        tk.Label(top, text=jdef["label"], font=t.ui(t.SIZE_MD, "bold"),
                 bg=t.BG_CARD, fg=color).pack(side="left")

        dot = w.Dot(top, surface=t.BG_CARD, color=t.TEXT_DIM)
        dot.pack(side="left", padx=(t.PAD_SM, t.PAD_XS), pady=(3, 0))
        self.joint_dots[motor_id] = dot

        state_label = tk.Label(top, text="idle", font=t.ui(t.SIZE_XS),
                               bg=t.BG_CARD, fg=t.TEXT_DIM)
        state_label.pack(side="left")
        self.joint_states[motor_id] = state_label

        readouts: dict[str, tk.Label] = {}
        tk.Label(top, text="joint rev", font=t.ui(t.SIZE_XS), bg=t.BG_CARD,
                 fg=t.TEXT_DIM).pack(side="right", pady=(3, 0))
        readouts["pos"] = tk.Label(top, text="+0.000",
                                   font=t.mono(t.SIZE_MD, "bold"),
                                   bg=t.BG_CARD, fg=t.TEXT)
        readouts["pos"].pack(side="right", padx=(0, t.PAD_XS))

        # ── Row 1: the slider ──
        slider = w.Slider(
            pad, minimum=position_min, maximum=position_max, color=color,
            surface=t.BG_CARD,
            command=lambda value, m=motor_id: self._on_slider(m, value))
        slider.set(max(position_min, min(position_max, 0.0)))
        slider.pack(fill="x", pady=(t.PAD_XS, 0))
        self.sliders[motor_id] = slider

        # ── Row 2: the numbers the slider cannot show ──
        stats = tk.Frame(pad, bg=t.BG_CARD)
        stats.pack(fill="x")

        readouts["target"] = self._stat(stats, "tgt")
        readouts["vel"] = self._stat(stats, "vel")
        readouts["torque"] = self._stat(stats, "trq")

        meter = w.Meter(stats, surface=t.BG_CARD)
        meter.pack(side="left", padx=(t.PAD_XS, 0), pady=(5, 0))
        self.torque_meters[motor_id] = meter

        tk.Label(stats, text=f"{position_min:+.4f} … {position_max:+.4f}",
                 font=t.mono(t.SIZE_XS), bg=t.BG_CARD,
                 fg=t.TEXT_DIM).pack(side="right", pady=(2, 0))

        self.readouts[motor_id] = readouts
        return card

    def _stat(self, master, label: str) -> tk.Label:
        """One `label value` pair in a joint card's stat row."""
        group = tk.Frame(master, bg=t.BG_CARD)
        group.pack(side="left", padx=(0, t.PAD_MD))
        tk.Label(group, text=label, font=t.ui(t.SIZE_XS), bg=t.BG_CARD,
                 fg=t.TEXT_DIM).pack(side="left", padx=(0, t.PAD_XS))
        value = tk.Label(group, text="+0.000", font=t.mono(t.SIZE_SM),
                         bg=t.BG_CARD, fg=t.TEXT_MUTED)
        value.pack(side="left")
        return value

    # ── Timeline panel ───────────────────────────────────────────────────

    def _build_timeline_panel(self, master) -> tk.Frame:
        panel = tk.Frame(master, bg=t.BG_APP)
        inner = tk.Frame(panel, bg=t.BG_APP)
        inner.pack(fill="both", expand=True, padx=t.PAD_LG, pady=t.PAD_LG)
        inner.grid_rowconfigure(2, weight=1)
        inner.grid_columnconfigure(0, weight=1)

        # ── Section header + file actions ──
        head = self._section_label(inner, "KEYFRAME TIMELINE")
        head.grid(row=0, column=0, sticky="ew", pady=(0, t.PAD_SM))

        self.kf_count_label = tk.Label(
            head, text="no keyframes", font=t.ui(t.SIZE_XS), bg=t.BG_APP,
            fg=t.TEXT_DIM)
        self.kf_count_label.pack(side="left", padx=(t.PAD_SM, 0))

        for text, command, variant in (("Load", self._load_keyframes, "ghost"),
                                       ("Save", self._save_keyframes, "ghost"),
                                       ("Clear", self._clear_keyframes, "ghost")):
            w.Button(head, text, command, variant=variant, font=t.ui(t.SIZE_SM),
                     height=22, pad=t.PAD_SM, surface=t.BG_APP,
                     accent=t.DANGER if text == "Clear" else None
                     ).pack(side="right", padx=(t.PAD_XS, 0))

        # ── Transport ──
        self._build_transport(inner).grid(row=1, column=0, sticky="ew",
                                          pady=(0, t.PAD_SM))

        # ── Canvas ──
        frame = tk.Frame(inner, bg=t.BG_INSET, highlightthickness=1,
                         highlightbackground=t.BORDER)
        frame.grid(row=2, column=0, sticky="nsew")
        self.tl_canvas = tk.Canvas(frame, bg=t.BG_INSET, highlightthickness=0,
                                   bd=0, takefocus=0)
        self.tl_canvas.pack(fill="both", expand=True)

        self.tl_canvas.bind("<Button-1>", self._tl_click)
        self.tl_canvas.bind("<B1-Motion>", self._tl_drag)
        self.tl_canvas.bind("<ButtonRelease-1>", self._tl_release)
        self.tl_canvas.bind("<Button-3>", self._tl_right_click)
        self.tl_canvas.bind("<MouseWheel>", self._tl_scroll)
        self.tl_canvas.bind("<Button-4>", self._tl_scroll)
        self.tl_canvas.bind("<Button-5>", self._tl_scroll)

        # ── Inspector ──
        self._build_kf_editor(inner).grid(row=3, column=0, sticky="ew",
                                          pady=(t.PAD_SM, 0))
        return panel

    def _build_transport(self, master) -> tk.Frame:
        bar = tk.Frame(master, bg=t.BG_PANEL, highlightthickness=1,
                       highlightbackground=t.BORDER)
        inner = tk.Frame(bar, bg=t.BG_PANEL)
        inner.pack(fill="x", padx=t.PAD_SM, pady=t.PAD_SM)

        w.Button(inner, "⏺  Record", self._record_keyframe, surface=t.BG_PANEL,
                 accent=t.DANGER).pack(side="left")

        self.play_btn = w.Button(inner, "▶  Play", self._toggle_playback,
                                 variant="success", surface=t.BG_PANEL)
        self.play_btn.pack(side="left", padx=(t.PAD_SM, 0))

        self.loop_btn = w.ToggleButton(inner, "⟲  Loop", self._on_loop_toggle,
                                       surface=t.BG_PANEL)
        self.loop_btn.pack(side="left", padx=(t.PAD_SM, 0))

        w.hairline(inner, horizontal=False).pack(side="left", fill="y",
                                                 padx=t.PAD_MD, pady=4)

        w.Button(inner, "Delete Keyframe", self._delete_selected_kf,
                 surface=t.BG_PANEL, accent=t.WARN).pack(side="left")

        w.Button(inner, "＋", self._zoom_in, surface=t.BG_PANEL, width=26,
                 font=t.ui(t.SIZE_SM)).pack(side="right")
        w.Button(inner, "－", self._zoom_out, surface=t.BG_PANEL, width=26,
                 font=t.ui(t.SIZE_SM)).pack(side="right", padx=(0, t.PAD_XS))
        tk.Label(inner, text="zoom", font=t.ui(t.SIZE_XS), bg=t.BG_PANEL,
                 fg=t.TEXT_DIM).pack(side="right", padx=(0, t.PAD_SM))
        return bar

    def _build_kf_editor(self, master) -> tk.Frame:
        card = tk.Frame(master, bg=t.BG_CARD, highlightthickness=1,
                        highlightbackground=t.BORDER)
        f = tk.Frame(card, bg=t.BG_CARD)
        f.pack(fill="x", padx=t.PAD_MD, pady=t.PAD_SM + 2)

        tk.Label(f, text="KEYFRAME", font=t.ui(t.SIZE_XS, "bold"),
                 bg=t.BG_CARD, fg=t.TEXT_DIM).pack(side="left",
                                                   padx=(0, t.PAD_MD))

        # Shown instead of the fields' values when nothing is selected, so an
        # empty row reads as "nothing picked" rather than "no data".
        self.kf_hint = tk.Label(f, text="select a keyframe on the timeline",
                                font=t.ui(t.SIZE_SM), bg=t.BG_CARD,
                                fg=t.TEXT_DIM)
        self.kf_hint.pack(side="left")

        self.kf_fields = tk.Frame(f, bg=t.BG_CARD)

        tk.Label(self.kf_fields, text="time", font=t.ui(t.SIZE_XS),
                 bg=t.BG_CARD, fg=t.TEXT_DIM).pack(side="left",
                                                   padx=(0, t.PAD_XS))
        time_entry = w.entry(self.kf_fields, self.kf_time_var, width=6)
        time_entry.pack(side="left")
        time_entry.bind("<Return>", self._on_kf_time_edit)
        time_entry.bind("<FocusOut>", self._on_kf_time_edit)
        tk.Label(self.kf_fields, text="s", font=t.ui(t.SIZE_XS), bg=t.BG_CARD,
                 fg=t.TEXT_DIM).pack(side="left", padx=(2, t.PAD_MD))

        tk.Label(self.kf_fields, text="ease", font=t.ui(t.SIZE_XS),
                 bg=t.BG_CARD, fg=t.TEXT_DIM).pack(side="left",
                                                   padx=(0, t.PAD_XS))
        self.kf_ease = w.Dropdown(
            self.kf_fields, [e.value for e in EaseType],
            value=EaseType.EASE_IN_OUT.value, command=self._on_kf_ease_change,
            surface=t.BG_CARD, height=22)
        self.kf_ease.pack(side="left", padx=(0, t.PAD_MD))

        for jdef in JOINT_DEFS:
            motor_id = jdef["motor_id"]
            self.kf_pos_vars.setdefault(motor_id, tk.StringVar(value=""))
            tk.Label(self.kf_fields, text=f"J{motor_id}", font=t.ui(t.SIZE_XS),
                     bg=t.BG_CARD, fg=t.joint_color(motor_id)).pack(
                         side="left", padx=(0, t.PAD_XS))
            field = w.entry(self.kf_fields, self.kf_pos_vars[motor_id], width=7)
            field.pack(side="left", padx=(0, t.PAD_SM))
            field.bind("<Return>", lambda e, m=motor_id: self._on_kf_pos_edit(m))
            field.bind("<FocusOut>", lambda e, m=motor_id: self._on_kf_pos_edit(m))

        return card

    # ── Status bar ───────────────────────────────────────────────────────

    def _build_status_bar(self) -> tk.Frame:
        wrap = tk.Frame(self.root, bg=t.BG_PANEL)
        w.hairline(wrap).pack(fill="x")

        bar = tk.Frame(wrap, bg=t.BG_PANEL)
        bar.pack(fill="x", padx=t.PAD_LG, pady=t.PAD_SM)

        self.status_dot = w.Dot(bar, surface=t.BG_PANEL, color=t.WARN)
        self.status_dot.pack(side="left", pady=(2, 0))
        self.status_label = tk.Label(bar, text="Initializing…",
                                     font=t.ui(t.SIZE_SM), bg=t.BG_PANEL,
                                     fg=t.WARN, anchor="w")
        self.status_label.pack(side="left", padx=(t.PAD_SM, 0))

        # Gamepad block sits at the right, where it is glanceable but never
        # competes with the status message for the eye.
        for axis in ("RY", "RX", "LY", "LX"):
            self.axis_bars[axis] = w.AxisBar(bar, surface=t.BG_PANEL)
            self.axis_bars[axis].pack(side="right", padx=(t.PAD_XS, t.PAD_SM))
            tk.Label(bar, text=axis, font=t.mono(t.SIZE_XS), bg=t.BG_PANEL,
                     fg=t.TEXT_DIM).pack(side="right")

        self.speed_label = tk.Label(bar, text="1.0×", font=t.mono(t.SIZE_SM),
                                    bg=t.BG_PANEL, fg=t.TEXT_MUTED)
        self.speed_label.pack(side="right", padx=(0, t.PAD_MD))
        tk.Label(bar, text="speed", font=t.ui(t.SIZE_XS), bg=t.BG_PANEL,
                 fg=t.TEXT_DIM).pack(side="right", padx=(t.PAD_LG, t.PAD_XS))

        self.gamepad_indicator = tk.Label(bar, text="searching…",
                                          font=t.ui(t.SIZE_SM), bg=t.BG_PANEL,
                                          fg=t.TEXT_DIM)
        self.gamepad_indicator.pack(side="right")
        self.gamepad_dot = w.Dot(bar, surface=t.BG_PANEL, color=t.TEXT_DIM)
        self.gamepad_dot.pack(side="right", padx=(t.PAD_LG, t.PAD_SM),
                              pady=(2, 0))

        # ── Shortcut strip ──
        hints = tk.Frame(wrap, bg=t.BG_APP)
        hints.pack(fill="x")
        tk.Label(
            hints,
            text=("Esc E-Stop   ·   Space Zero   ·   Tab Mode   ·   R Record   "
                  "·   P Play        Gamepad  A Mode · B E-Stop · X Zero · "
                  "Y Record · D-pad Speed        Timeline  click select · "
                  "drag move · right-click delete · scroll pan · ctrl-scroll zoom"),
            font=t.ui(t.SIZE_XS), bg=t.BG_APP, fg=t.TEXT_DIM,
        ).pack(anchor="w", padx=t.PAD_LG, pady=(5, 6))
        return wrap

    # ── Shared chrome ────────────────────────────────────────────────────

    def _section_label(self, master, title: str,
                       note: Optional[str] = None) -> tk.Frame:
        row = tk.Frame(master, bg=t.BG_APP)
        tk.Label(row, text=title, font=t.ui(t.SIZE_XS, "bold"), bg=t.BG_APP,
                 fg=t.TEXT_MUTED).pack(side="left")
        if note:
            tk.Label(row, text=note, font=t.ui(t.SIZE_XS), bg=t.BG_APP,
                     fg=t.TEXT_DIM).pack(side="left", padx=(t.PAD_SM, 0))
        return row

    def _bind_keys(self):
        root = self.root
        # Escape stays unguarded. Every other shortcut is suppressed while a
        # text field has focus, or typing "1.5" into a keyframe time box would
        # also toggle the mode and fire off a Zero All.
        root.bind("<Escape>", lambda e: self._toggle_estop())
        for sequence, action in (("<space>", self._zero_all),
                                 ("<Tab>", self._toggle_mode),
                                 ("r", self._record_keyframe),
                                 ("R", self._record_keyframe),
                                 ("p", self._toggle_playback),
                                 ("P", self._toggle_playback)):
            root.bind(sequence, self._shortcut(action))

    def _shortcut(self, action):
        def handler(_event=None):
            if isinstance(self.root.focus_get(), tk.Entry):
                return None
            action()
            return "break"
        return handler

    # ── Keyframe Actions ─────────────────────────────────────────────────

    def _record_keyframe(self):
        record_keyframe_from_state(self.state)
        # Recording always appends at the end of the timeline
        self.tl_selected_kf = self.state.keyframes.count() - 1
        self._update_kf_editor()

    def _toggle_playback(self):
        """Play / Stop, from the button or the P key.

        REFUSES TO START BEFORE THE ARM IS UP, added 2026-08-16. Play was
        reachable from the moment the panel opened, and pressing it during
        startup is a trap with no bottom: phase 3 is the only thing that reads
        playback targets and it is not running yet, so the playhead sweeps, the
        curves animate, nothing on the arm moves — and `_poll_state` syncs the
        sliders on `is_playing`, so every dial locks for the duration too.
        Playing against joints nobody is commanding is not a thing to do
        quietly.

        `_start_demo_move` already waits for `is_homing_complete()`, so autoplay
        never had this problem; only the operator could reach it.

        The refusal names what is actually being waited on, because during
        phase 0 that is a specific thing the operator has to go and do, and
        "not ready" would send them looking at the arm instead of at the
        button. Safe to write here: the control loop does not rewrite the
        status line until phase 3.
        """
        store = self.state.keyframes
        if store.is_playing():
            store.stop_playback()
            return
        if not self.state.is_homing_complete():
            self.state.set_status(
                "Playback needs the arm up — "
                + ("still homing..." if self.state.is_manual_home_confirmed()
                   else f"click Confirm J{MANUAL_HOME_MOTOR_ID} first"))
            return
        if store.count() >= 2:
            store.looping = self.loop_btn.get()
            store.start_playback(from_time=0.0)

    def _on_loop_toggle(self):
        self.state.keyframes.looping = self.loop_btn.get()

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

    # ── Demo Move ────────────────────────────────────────────────────────

    def _load_demo_move(self):
        """Put demo.py's canned move on the timeline and arm Loop for it."""
        count = demo.load(self.state)
        self.tl_selected_kf = None
        self._update_kf_editor()
        self.loop_btn.set(True)
        self._on_loop_toggle()
        # "press Play when the arm is Ready" was the last thing the console
        # said before startup parked on the Confirm gate, and it names the
        # wrong button: Play cannot do anything until phase 3 exists, and
        # phase 3 is on the far side of a handshake this line never mentioned.
        # Six launches in a row were closed at that gate on 2026-08-16 with the
        # terminal reading like the arm was ready and waiting on Play.
        print(f"[DEMO] Loaded {count} keyframes over "
              f"{demo.DEMO_DURATION:.0f}s — "
              + ("plays once the arm reports Ready."
                 if self._demo_pending else
                 f"Loop is armed. Confirm J{MANUAL_HOME_MOTOR_ID} FIRST, wait "
                 f"for homing, then press Play."))

    def _start_demo_move(self) -> bool:
        """Start the demo once the control loop is past homing.

        Returns True once it has fired, so the caller can stop asking. Deferred
        rather than started at build time because until Phase 2 finishes there
        is nothing to command: the joints are unhomed and the control loop
        ignores playback targets for them.
        """
        if self.state.is_estopped() or not self.state.is_homing_complete():
            return False
        # An operator who hit Play during startup has already started it —
        # firing here would read as the button stopping playback by itself.
        if (not self.state.keyframes.is_playing()
                and self.state.keyframes.count() >= 2):
            self._toggle_playback()
        return True

    # ── Keyframe Editor Callbacks ────────────────────────────────────────

    def _update_kf_editor(self):
        """Sync editor fields to the currently selected keyframe."""
        kfs = self.state.keyframes.get_all()
        idx = self.tl_selected_kf
        selected = idx is not None and 0 <= idx < len(kfs)

        # Swap the whole field group for a hint rather than showing empty
        # boxes that look editable but write to nothing. Tracked with a flag,
        # not winfo_ismapped(), which does not update until the next idle pass
        # and so would report the previous frame's answer.
        if selected != self._kf_fields_shown:
            self._kf_fields_shown = selected
            if selected:
                self.kf_hint.pack_forget()
                self.kf_fields.pack(side="left")
            else:
                self.kf_fields.pack_forget()
                self.kf_hint.pack(side="left")

        if not selected:
            self.kf_time_var.set("")
            for var in self.kf_pos_vars.values():
                var.set("")
            return

        kf = kfs[idx]
        self.kf_time_var.set(f"{kf.time:.2f}")
        self.kf_ease.set(kf.ease_type.value)
        for jdef in JOINT_DEFS:
            motor_id = jdef["motor_id"]
            self.kf_pos_vars[motor_id].set(
                f"{kf.positions.get(motor_id, 0.0):.5f}")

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
            self.kf_pos_vars[motor_id].set(f"{val:.5f}")
        self.state.keyframes.update_keyframe_position(idx, motor_id, val)

    # ── Timeline Canvas Drawing ──────────────────────────────────────────

    def _time_to_x(self, time_s: float) -> float:
        return self.TL_GUTTER + (time_s - self.tl_scroll_offset) * self.tl_zoom

    def _x_to_time(self, x: float) -> float:
        return (x - self.TL_GUTTER) / self.tl_zoom + self.tl_scroll_offset

    def _track_y(self, index: int) -> float:
        """Vertical center of the track for the index'th joint."""
        return self.TL_RULER_H + index * self._tl_track_h + self._tl_track_h / 2

    def _value_y(self, index: int, jdef: dict, value: float) -> float:
        """Where a joint position sits inside its track, high value = high up.

        Each track is scaled to its own joint's travel, so a track that looks
        near the top means near that joint's limit — not near some shared
        maximum that would make the small-travel joints unreadable.
        """
        low, high = position_range(jdef)
        span = high - low
        y_top = self.TL_RULER_H + index * self._tl_track_h + self.TL_TRACK_PAD
        y_bottom = (self.TL_RULER_H + (index + 1) * self._tl_track_h
                    - self.TL_TRACK_PAD)
        if span <= 0:
            return (y_top + y_bottom) / 2
        fraction = max(0.0, min(1.0, (value - low) / span))
        return y_bottom - fraction * (y_bottom - y_top)

    @staticmethod
    def _ruler_step(zoom: float) -> float:
        """Seconds between labelled ticks: the smallest step from a 1-2-5 ramp
        that leaves room for its own label.

        The old ruler stepped a float by 0.5 and labelled whenever the value
        landed near an integer, so accumulated error eventually printed two
        neighbouring ticks as the same second.
        """
        for step in (0.1, 0.25, 0.5, 1, 2, 5, 10, 30, 60):
            if step * zoom >= 56:
                return float(step)
        return 120.0

    def _draw_timeline(self):
        c = self.tl_canvas
        width = c.winfo_width()
        height = c.winfo_height()
        if width < 10 or height < 10:
            return

        kfs = self.state.keyframes.get_all()
        playing = self.state.keyframes.is_playing()
        play_t = self.state.keyframes.get_playback_time() if playing else None

        # Redrawing four tracks 25 times a second is most of this GUI's CPU
        # cost on a Pi, and nearly every frame is identical to the last one.
        signature = (
            width, height, self.tl_zoom, round(self.tl_scroll_offset, 3),
            self.tl_selected_kf, round(play_t, 3) if playing else None,
            tuple((round(k.time, 4), k.ease_type,
                   tuple(sorted(k.positions.items()))) for k in kfs),
        )
        if signature == self._tl_signature:
            return
        self._tl_signature = signature

        c.delete("all")
        n = len(JOINT_DEFS)
        # Tracks divide the panel evenly. Capping the height instead would
        # leave a band of empty inset below them that reads as broken layout.
        self._tl_track_h = max(self.TL_TRACK_MIN_H,
                               (height - self.TL_RULER_H) / max(1, n))
        tracks_bottom = self.TL_RULER_H + n * self._tl_track_h

        self._draw_tracks(c, width, tracks_bottom, height)
        self._draw_ruler(c, width, tracks_bottom)
        self._draw_curves(c, width, kfs, signature)
        self._draw_keyframes(c, width, kfs)

        if not kfs:
            c.create_text(
                (self.TL_GUTTER + width) / 2, self.TL_RULER_H + (
                    tracks_bottom - self.TL_RULER_H) / 2,
                text="Press ⏺ Record to capture the current pose",
                fill=t.TEXT_DIM, font=t.ui(t.SIZE_SM), anchor="center")

        # ── Selection marker, then playhead on top of everything ──
        if self.tl_selected_kf is not None and 0 <= self.tl_selected_kf < len(kfs):
            sx = self._time_to_x(kfs[self.tl_selected_kf].time)
            if self.TL_GUTTER <= sx <= width:
                c.create_line(sx, self.TL_RULER_H, sx, tracks_bottom,
                              fill=t.mix(t.BG_INSET, t.TEXT, 0.35), width=1,
                              dash=(3, 3))
        if playing:
            self._draw_playhead(c, width, play_t, tracks_bottom)

    def _draw_tracks(self, c, width, tracks_bottom, height):
        for i, jdef in enumerate(JOINT_DEFS):
            motor_id = jdef["motor_id"]
            color = t.joint_color(motor_id)
            y0 = self.TL_RULER_H + i * self._tl_track_h
            y1 = y0 + self._tl_track_h

            c.create_rectangle(0, y0, width, y1, outline="",
                               fill=t.BG_SUNKEN if i % 2 == 0 else t.BG_INSET)
            # Baseline at the joint's rest pose, so the sign of a move is
            # readable off the curve without checking the numbers.
            low, high = position_range(jdef)
            rest = 0.0 if low <= 0.0 <= high else low
            c.create_line(self.TL_GUTTER, self._value_y(i, jdef, rest),
                          width, self._value_y(i, jdef, rest),
                          fill=t.mix(t.BG_INSET, color, 0.18), width=1)
            c.create_line(self.TL_GUTTER, y1, width, y1,
                          fill=t.BORDER_SOFT, width=1)

        # The gutter is painted last so tracks cannot bleed under the labels.
        c.create_rectangle(0, self.TL_RULER_H, self.TL_GUTTER, tracks_bottom,
                           fill=t.BG_PANEL, outline="")
        for i, jdef in enumerate(JOINT_DEFS):
            motor_id = jdef["motor_id"]
            ymid = self._track_y(i)
            color = t.joint_color(motor_id)
            c.create_rectangle(t.PAD_MD, ymid - 5, t.PAD_MD + 3, ymid + 5,
                               fill=color, outline="")
            c.create_text(t.PAD_MD + 9, ymid, text=f"J{motor_id}", anchor="w",
                          fill=t.TEXT_MUTED, font=t.ui(t.SIZE_SM))
        c.create_line(self.TL_GUTTER, self.TL_RULER_H, self.TL_GUTTER,
                      tracks_bottom, fill=t.BORDER, width=1)
        if tracks_bottom < height:
            c.create_line(0, tracks_bottom, width, tracks_bottom,
                          fill=t.BORDER_SOFT, width=1)

    def _draw_ruler(self, c, width, tracks_bottom):
        c.create_rectangle(0, 0, width, self.TL_RULER_H, fill=t.BG_PANEL,
                           outline="")
        step = self._ruler_step(self.tl_zoom)
        minor = step / 5.0
        t_min = self._x_to_time(self.TL_GUTTER)
        t_max = self._x_to_time(width)

        first = int(math.floor(max(0.0, t_min) / minor))
        last = int(math.ceil(t_max / minor))
        for k in range(first, last + 1):
            time_s = k * minor
            if time_s < 0:
                continue
            x = self._time_to_x(time_s)
            if not (self.TL_GUTTER <= x <= width):
                continue
            # Integer arithmetic on the tick index, so "is this a major tick"
            # never depends on how much float error has accumulated.
            major = k % 5 == 0
            c.create_line(x, self.TL_RULER_H - (8 if major else 4),
                          x, self.TL_RULER_H,
                          fill=t.TEXT_DIM if major else t.BORDER, width=1)
            if major:
                c.create_text(
                    x + 4, 5,
                    text=f"{time_s:g}s" if step < 1 else f"{time_s:.0f}s",
                    anchor="nw", fill=t.TEXT_DIM, font=t.mono(t.SIZE_XS))
                c.create_line(x, self.TL_RULER_H, x, tracks_bottom,
                              fill=t.mix(t.BG_INSET, t.TEXT, 0.06), width=1)

        c.create_line(0, self.TL_RULER_H, width, self.TL_RULER_H,
                      fill=t.BORDER, width=1)

    def _curves(self, width, kfs, signature) -> dict[int, list[float]]:
        """Polyline points per joint for the interpolated motion, cached.

        Sampling the store once per 4 px is the expensive part of a redraw, and
        it only changes when the keyframes or the view do — not when the
        playhead moves. Caching on the geometry alone keeps playback, which
        redraws every frame, from re-interpolating the whole timeline 25 times
        a second.
        """
        width_sig, _height, zoom, scroll, _sel, _play, kf_sig = signature
        key = (width_sig, zoom, scroll, kf_sig, self._tl_track_h)
        if key == self._curve_key:
            return self._curve_points
        self._curve_key = key

        points: dict[int, list[float]] = {}
        if len(kfs) >= 2:
            x_from = max(self.TL_GUTTER, self._time_to_x(kfs[0].time))
            x_to = min(width, self._time_to_x(kfs[-1].time))
            if x_to > x_from:
                store = self.state.keyframes
                xs = list(range(int(x_from), int(x_to), self.TL_CURVE_STEP))
                xs.append(x_to)
                for x in xs:
                    # One interpolate() per sample, not one per joint per
                    # sample: it returns every joint's position at that time.
                    at = store.interpolate(self._x_to_time(x))
                    for i, jdef in enumerate(JOINT_DEFS):
                        value = at.get(jdef["motor_id"])
                        if value is not None:
                            points.setdefault(jdef["motor_id"], []).extend(
                                (x, self._value_y(i, jdef, value)))
        self._curve_points = points
        return points

    def _draw_curves(self, c, width, kfs, signature):
        """The interpolated path each joint will actually take.

        This is the whole reason the tracks are tall: a dope sheet of dots on a
        line tells you *when* a joint moves, and nothing about how far or how
        abruptly. The curve shows the easing directly — an Ease In/Out reads as
        an S, a Linear as a straight ramp — which is the thing being tuned.
        """
        for motor_id, pts in self._curves(width, kfs, signature).items():
            if len(pts) >= 4:
                c.create_line(*pts, fill=t.mix(t.BG_INSET,
                                               t.joint_color(motor_id), 0.75),
                              width=2, capstyle="round", joinstyle="round")

    def _draw_keyframes(self, c, width, kfs):
        r = self.TL_DOT_R
        for i, jdef in enumerate(JOINT_DEFS):
            motor_id = jdef["motor_id"]
            color = t.joint_color(motor_id)

            for ki, kf in enumerate(kfs):
                if motor_id not in kf.positions:
                    continue
                x = self._time_to_x(kf.time)
                if x < self.TL_GUTTER - r or x > width + r:
                    continue
                y = self._value_y(i, jdef, kf.positions[motor_id])

                # A diamond, not a circle: it reads as a keyframe, and it is
                # distinguishable from the round slider handles at a glance.
                selected = ki == self.tl_selected_kf
                size = r + (2 if selected else 0)
                c.create_polygon(
                    x, y - size, x + size, y, x, y + size, x - size, y,
                    fill=color, outline=t.TEXT if selected else t.BG_INSET,
                    width=2 if selected else 1, tags=f"kf_{ki}")

    def _draw_playhead(self, c, width, play_t, tracks_bottom):
        px = self._time_to_x(play_t)
        if not (self.TL_GUTTER <= px <= width):
            return
        c.create_line(px, self.TL_RULER_H - 8, px, tracks_bottom,
                      fill=t.DANGER, width=1)
        c.create_polygon(px - 5, self.TL_RULER_H - 8, px + 5,
                         self.TL_RULER_H - 8, px, self.TL_RULER_H,
                         fill=t.DANGER, outline="")

        # An opaque badge, not floating text: the readout sweeps across the
        # ruler's own tick labels, and two numbers overlapping is worse than
        # one of them being covered.
        label = f"{play_t:.2f}s"
        half = 20
        bx = min(max(px + 4, self.TL_GUTTER), width - 2 * half - 2)
        w.round_rect(c, bx, 2, bx + 2 * half, 16, t.RADIUS_SM,
                     fill=t.DANGER, outline="")
        c.create_text(bx + half, 9, text=label, anchor="center",
                      fill=t.TEXT_ON_ACCENT, font=t.mono(t.SIZE_XS, "bold"))

    # ── Timeline Mouse Events ────────────────────────────────────────────

    def _find_kf_at(self, x: float, y: float) -> Optional[int]:
        """Return index of the keyframe near (x, y), or None."""
        hit_r = self.TL_DOT_R + 5
        for ki, kf in enumerate(self.state.keyframes.get_all()):
            kx = self._time_to_x(kf.time)
            if abs(x - kx) >= hit_r:
                continue
            for i, jdef in enumerate(JOINT_DEFS):
                value = kf.positions.get(jdef["motor_id"])
                if value is None:
                    continue
                # Anywhere in the track's row counts, not just on the marker:
                # a diamond riding high on its curve is a small target, and
                # the column is unambiguous once the x test has passed.
                top = self.TL_RULER_H + i * self._tl_track_h
                if top <= y <= top + self._tl_track_h:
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
        dt = (event.x - self.tl_drag_start_x) / self.tl_zoom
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
        # Horizontal pan, or zoom with Ctrl held. Button-4/5 (X11) carry no
        # .delta, so check .num first.
        up = getattr(event, "num", 0) == 4 or getattr(event, "delta", 0) > 0
        if event.state & 0x4:      # Control
            self._zoom(1.15 if up else 1 / 1.15, pivot_x=event.x)
        else:
            self.tl_scroll_offset = max(
                0.0, self.tl_scroll_offset + (-40 if up else 40) / self.tl_zoom)

    def _zoom_in(self):
        self._zoom(1.25)

    def _zoom_out(self):
        self._zoom(1 / 1.25)

    def _zoom(self, factor: float, pivot_x: Optional[float] = None):
        """Scale the timeline, holding the time under `pivot_x` in place."""
        if pivot_x is None:
            pivot_x = self.TL_GUTTER
        anchor_t = self._x_to_time(pivot_x)
        self.tl_zoom = max(self.TL_ZOOM_MIN,
                           min(self.TL_ZOOM_MAX, self.tl_zoom * factor))
        self.tl_scroll_offset = max(
            0.0, anchor_t - (pivot_x - self.TL_GUTTER) / self.tl_zoom)

    # ── Slider / Mode Callbacks ──────────────────────────────────────────

    def _on_slider(self, motor_id: int, value: float):
        """A drag on one joint's handle.

        Only a real pointer event gets here — `Slider.set()` is deliberately
        silent — so reaching this method means an operator has hold of the
        joint.

        PLAYBACK USED TO SWALLOW IT, AND THE SWALLOW WAS INVISIBLE. The guard
        was `not is_playing()`, on the reasoning that echoing a drag back at a
        target the timeline is also writing would fight the control loop. That
        much is true. What it missed is that nothing ends playback on its own:
        `--demo` arms Loop, so the move restarts forever, and control.py takes
        the playback branch ahead of both the gamepad and the slider every
        cycle. The operator drags, `_poll_state` snaps the handle back to the
        playback target 25 times a second, and the joint carries on tracking
        the move — reported from the machine 2026-08-16 as J3 tracking velocity
        but refusing to be centred, with nothing anywhere saying why.

        So a drag now STOPS playback and takes the joint. Nothing else on this
        panel means "I want this joint here, now", and the alternative is
        asking somebody who has already reached for a control to go and find
        the transport while the arm keeps moving.

        GAMEPAD MODE IS STILL IGNORED, for a reason that has not changed: there
        the handle is a readout of the stick rather than an input, `_poll_state`
        drives it every cycle, and a drag on it is not an instruction — so it
        must not be allowed to stop anything.
        """
        if self.state.get_mode() != InputMode.SLIDERS:
            return

        # A joint the control loop is not commanding cannot be driven by
        # writing a target at it, and writing one anyway is worse than doing
        # nothing: `tgt` on the card moves, which is the whole visible signature
        # of a command that landed. During phase 0 that is what an operator
        # reads while the arm is in fact waiting for them to place the elbow and
        # press Confirm — target moving, torque flat at zero, joint still.
        # Snap the handle back instead, and let the card's "place by hand" say
        # why.
        # Stop playback BEFORE the homed check, not after. Both guards are
        # right and the order between them is not free: a timeline can be
        # started before the arm is up (see _toggle_playback), and with the
        # checks the other way round the un-homed return fired first and left
        # the operator dragging at a locked slider that _sync_sliders was
        # snapping back 25 times a second, with no way to reach the take-over.
        if self.state.keyframes.is_playing():
            self.state.keyframes.stop_playback()

        joint = self.state.get_joint_snapshot().get(motor_id)
        if joint is not None and not joint.homed:
            self._sync_sliders()
            return

        self.state.set_target(motor_id, value)

    def _sync_sliders(self):
        """Pull slider positions from state (gamepad, playback, fault re-sync)."""
        snapshot = self.state.get_joint_snapshot()
        for motor_id, slider in self.sliders.items():
            joint = snapshot.get(motor_id)
            if joint is not None and abs(slider.get() - joint.target_rev) > 1e-5:
                slider.set(joint.target_rev)

    def _zero_all(self):
        # Same argument as _on_slider: this is the operator saying where the
        # arm should be, and until 2026-08-16 playback overwrote it inside
        # 20 ms with nothing said. It is the other half of "centre the arm" —
        # the button and Space reach it, the J3 slider reaches the other — so
        # leaving one of the two silently inert would just move the report.
        if self.state.keyframes.is_playing():
            self.state.keyframes.stop_playback()
        for motor_id, slider in self.sliders.items():
            # Clamped, because zero is not inside every joint's travel — an
            # asymmetric or one-directional range need not contain it — and the
            # handle must not claim a pose the control loop will refuse to
            # command. (J3 was the example here while it ran 0.0 … 2.0; it is
            # symmetric about its placed pose now, so zero IS its centre.)
            value = max(slider.minimum, min(slider.maximum, 0.0))
            slider.set(value)
            self.state.set_target(motor_id, value)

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

    # ── Poll Loop ────────────────────────────────────────────────────────

    def _poll_state(self):
        snapshot = self.state.get_joint_snapshot()
        mode = self.state.get_mode()
        gamepad = self.state.get_gamepad()
        speed = self.state.get_speed()
        is_playing = self.state.keyframes.is_playing()
        estopped = self.state.is_estopped()

        if self._demo_pending and self._start_demo_move():
            self._demo_pending = False
            is_playing = self.state.keyframes.is_playing()

        self._update_joints(snapshot, mode, is_playing, estopped)

        # Anything that moves targets behind the slider's back: gamepad,
        # playback, and the E-Stop / fault re-sync in the control loop.
        if mode == InputMode.GAMEPAD or is_playing or estopped:
            self._sync_sliders()

        gamepad_mode = mode == InputMode.GAMEPAD
        self.mode_btn.configure_button(
            text="Mode: GAMEPAD" if gamepad_mode else "Mode: SLIDERS",
            accent=t.VIOLET if gamepad_mode else t.ACCENT)

        self._update_gamepad(gamepad, speed)
        self._update_status(estopped, is_playing)

        self.estop_btn.configure_button(
            text="RESET" if estopped else "E-STOP",
            variant="warn" if estopped else "danger")
        self.play_btn.configure_button(
            text="⏹  Stop" if is_playing else "▶  Play",
            variant="danger" if is_playing else "success")

        # The confirm button only matters until the handshake is done
        if self.state.is_manual_home_confirmed():
            self.manual_home_btn.configure_button(
                text=f"J{MANUAL_HOME_MOTOR_ID} ✓", variant="default",
                accent=t.OK, enabled=False)

        count = self.state.keyframes.count()
        duration = self.state.keyframes.duration()
        self.kf_count_label.configure(
            text="no keyframes" if count == 0
            else f"{count} keyframe{'s' if count != 1 else ''} · {duration:.2f}s")

        self._draw_timeline()
        self.root.after(self.POLL_MS, self._poll_state)

    def _update_joints(self, snapshot, mode, is_playing, estopped):
        for jdef in JOINT_DEFS:
            motor_id = jdef["motor_id"]
            joint = snapshot.get(motor_id)
            labels = self.readouts.get(motor_id)
            if joint is None or labels is None:
                continue

            labels["pos"].configure(text=f"{joint.actual_rev:+.5f}")
            labels["vel"].configure(text=f"{joint.actual_vel:+.5f}")
            labels["torque"].configure(text=f"{joint.actual_torque:+.2f}")
            labels["target"].configure(
                text=f"{joint.target_rev:+.5f}",
                fg=t.DANGER if is_playing
                else (t.VIOLET if mode == InputMode.GAMEPAD else t.TEXT_MUTED))

            self.sliders[motor_id].set_actual(joint.actual_rev)
            limit = joint_torque_limit(jdef)
            self.torque_meters[motor_id].set(
                abs(joint.actual_torque) / limit if limit > 0 else 0.0)

            if estopped:
                dot_color, text = t.DANGER, "e-stop"
            elif not joint.homed:
                # ANY un-homed joint says so. This used to read
                # `needs_homing and not homed`, which excluded exactly the one
                # joint that spends real time un-homed with an operator looking
                # at it: the manual-home elbow does not seek a stop, so
                # needs_homing is False, so during the placement window it fell
                # through to "idle" — the same word a joint shows when it is
                # simply not doing anything. A joint waiting for a hand and a
                # joint that is dead looked identical, and phase 3 skips
                # anything that never reaches homed=True for the whole session.
                #
                # Reported 2026-08-16 as J3 sitting at 0 torque with a target
                # that moved and a joint that did not. It was doing precisely
                # what phase 0 asks of it and there was nowhere to read that.
                dot_color = t.WARN
                text = ("place by hand" if motor_id == MANUAL_HOME_MOTOR_ID
                        else "unhomed")
            elif joint.enabled:
                dot_color, text = t.OK, "live"
            else:
                dot_color, text = t.TEXT_DIM, "idle"
            self.joint_dots[motor_id].set(dot_color)
            self.joint_states[motor_id].configure(text=text, fg=dot_color)

    def _update_gamepad(self, gamepad, speed):
        if gamepad.connected:
            self.gamepad_dot.set(t.OK)
            self.gamepad_indicator.configure(text=gamepad.device_name,
                                             fg=t.TEXT_MUTED)
        else:
            self.gamepad_dot.set(t.TEXT_DIM)
            self.gamepad_indicator.configure(text="searching…", fg=t.TEXT_DIM)

        self.speed_label.configure(text=f"{speed:.1f}×")
        self.axis_bars["LX"].set(gamepad.left_x)
        self.axis_bars["LY"].set(gamepad.left_y)
        self.axis_bars["RX"].set(gamepad.right_x)
        self.axis_bars["RY"].set(gamepad.right_y)

    def _update_status(self, estopped, is_playing):
        status = self.state.get_status()
        if estopped:
            color = t.DANGER
        elif is_playing:
            color = t.INFO
        elif "Ready" in status:
            color = t.OK
        elif "Homing" in status or "Initializing" in status:
            color = t.WARN
        else:
            color = t.TEXT_MUTED
        self.status_dot.set(color)
        self.status_label.configure(text=status, fg=color)

    def _on_close(self):
        self.state.keyframes.stop_playback()
        self.state.request_shutdown()
        self.root.after(300, self.root.destroy)

    def run(self):
        self.root.mainloop()
