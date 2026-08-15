"""
widgets.py — canvas-drawn controls for the CineWave panel.

Tk's stock widgets are the reason a Tk app looks like a Tk app: tk.Button draws
a platform bevel that `relief="flat"` only half removes, and tk.Scale draws a
rectangular handle and a mandatory value label whose position cannot be moved.
Neither can be styled into something modern, so the four controls that carry
this UI — button, slider, meter, axis bar — are drawn on a tk.Canvas instead.

Everything here is generic. Nothing knows about joints, keyframes or moteus.
"""

from __future__ import annotations

import tkinter as tk
import tkinter.font as tkfont
from typing import Callable, Optional

import theme as t


# ─── Rounded rectangle ───────────────────────────────────────────────────────

def round_rect(canvas: tk.Canvas, x0, y0, x1, y1, radius, **kwargs):
    """A rounded rectangle on a Tk canvas.

    Tk has no rounded-rect primitive. A smoothed polygon whose corner points are
    tripled is the standard substitute: the spline pulls tight to the doubled
    corner point and rounds off over `radius`. Cheap enough to redraw at 25 Hz.
    """
    radius = max(0, min(radius, abs(x1 - x0) / 2, abs(y1 - y0) / 2))
    points = [
        x0 + radius, y0, x1 - radius, y0, x1, y0,
        x1, y0 + radius, x1, y1 - radius, x1, y1,
        x1 - radius, y1, x0 + radius, y1, x0, y1,
        x0, y1 - radius, x0, y0 + radius, x0, y0,
        x0 + radius, y0,
    ]
    return canvas.create_polygon(points, smooth=True, splinesteps=12, **kwargs)


# ─── Button ──────────────────────────────────────────────────────────────────

_KEEP = object()   # "argument not supplied", where None is a real value

# fill / text / hover fill / pressed fill / border
_VARIANTS = {
    "default": (t.BG_CARD, t.TEXT, t.BG_HOVER, t.BG_ACTIVE, t.BORDER),
    "ghost": (None, t.TEXT_MUTED, t.BG_HOVER, t.BG_ACTIVE, None),
    "primary": (t.ACCENT, t.TEXT_ON_ACCENT, t.ACCENT_HOVER, t.ACCENT_PRESS, None),
    "danger": (t.DANGER, "#ffffff", t.DANGER_HOVER, t.DANGER_PRESS, None),
    "success": (t.OK, t.TEXT_ON_ACCENT, t.OK_HOVER, t.OK, None),
    "warn": (t.WARN, t.TEXT_ON_ACCENT, t.WARN_HOVER, t.WARN, None),
}


class Button(tk.Canvas):
    """A flat, rounded, hover-aware button.

    Width is measured from the label unless one is given, so a row of buttons
    sizes to its text instead of to a guessed pixel count.
    """

    def __init__(self, master, text: str, command: Optional[Callable] = None, *,
                 variant: str = "default", font=None, width: Optional[int] = None,
                 height: int = t.BUTTON_H, radius: int = t.RADIUS_MD,
                 pad: int = t.PAD_MD, surface: str = t.BG_PANEL,
                 accent: Optional[str] = None):
        self._font = font or t.ui(t.SIZE_BASE)
        self._text = text
        self._variant = variant
        self._accent = accent            # overrides the variant's text color
        self._radius = radius
        self._pad = pad
        self._command = command
        self._state = "normal"           # normal | hover | press | disabled
        self._enabled = True

        super().__init__(master, height=height,
                         width=width or self._measure(text),
                         bg=surface, highlightthickness=0, bd=0,
                         takefocus=0)

        self.bind("<Enter>", self._on_enter)
        self.bind("<Leave>", self._on_leave)
        self.bind("<ButtonPress-1>", self._on_press)
        self.bind("<ButtonRelease-1>", self._on_release)
        self.bind("<Configure>", lambda _e: self._draw())
        self._draw()

    # ── Public API ───────────────────────────────────────────────────────

    def configure_button(self, *, text: Optional[str] = None,
                         variant: Optional[str] = None,
                         accent: str | None = _KEEP,
                         enabled: Optional[bool] = None):
        """Change label / look in one call, and only redraw if something moved.

        The poll loop calls this ~25 times a second for the E-Stop, mode and
        play buttons, most of the time with values identical to the last frame.

        `accent` defaults to a sentinel rather than None so that omitting it
        leaves the current accent alone; passing None explicitly clears it.
        """
        dirty = False
        if text is not None and text != self._text:
            self._text = text
            self.configure(width=self._measure(text))
            dirty = True
        if variant is not None and variant != self._variant:
            self._variant = variant
            dirty = True
        if accent is not _KEEP and accent != self._accent:
            self._accent = accent
            dirty = True
        if enabled is not None and enabled != self._enabled:
            self._enabled = enabled
            self._state = "normal" if enabled else "disabled"
            dirty = True
        if dirty:
            self._draw()

    # ── Events ───────────────────────────────────────────────────────────

    def _on_enter(self, _event):
        if self._enabled:
            self._set_state("hover")

    def _on_leave(self, _event):
        if self._enabled:
            self._set_state("normal")

    def _on_press(self, _event):
        if self._enabled:
            self._set_state("press")

    def _on_release(self, event):
        if not self._enabled:
            return
        inside = (0 <= event.x <= self.winfo_width()
                  and 0 <= event.y <= self.winfo_height())
        self._set_state("hover" if inside else "normal")
        # Releasing outside the button cancels it, the way every other toolkit
        # behaves — a mis-click can be dragged off instead of being committed.
        if inside and self._command is not None:
            self._command()

    def _set_state(self, state: str):
        if state != self._state:
            self._state = state
            self._draw()

    # ── Drawing ──────────────────────────────────────────────────────────

    def _measure(self, text: str) -> int:
        return tkfont.Font(font=self._font).measure(text) + self._pad * 2

    def _draw(self):
        self.delete("all")
        w = self.winfo_width() or int(self["width"])
        h = self.winfo_height() or int(self["height"])
        base, fg, hover, press, border = _VARIANTS.get(
            self._variant, _VARIANTS["default"])

        fill = {"hover": hover, "press": press}.get(self._state, base)
        if self._state == "disabled":
            surface = self["bg"]
            fill = t.mix(surface, base, 0.35) if base else None
            fg = t.mix(surface, fg, 0.4)
        elif self._accent:
            fg = self._accent

        if fill:
            round_rect(self, 0.5, 0.5, w - 0.5, h - 0.5, self._radius,
                       fill=fill, outline=border or fill,
                       width=1 if border else 1)
        elif border:
            round_rect(self, 0.5, 0.5, w - 0.5, h - 0.5, self._radius,
                       fill=self["bg"], outline=border, width=1)

        self.create_text(w / 2, h / 2 + 1, text=self._text, fill=fg,
                         font=self._font, anchor="center")


class ToggleButton(Button):
    """A Button that latches. `on` swaps in an accent-tinted fill so the state
    is visible without a checkbox glyph."""

    def __init__(self, master, text: str, command: Optional[Callable] = None, *,
                 color: str = t.ACCENT, surface: str = t.BG_PANEL, **kwargs):
        self._on = False
        self._color = color
        self._surface = surface
        super().__init__(master, text, command=self._toggled,
                         surface=surface, **kwargs)
        self._user_command = command

    def _toggled(self):
        self._on = not self._on
        self._refresh()
        if self._user_command is not None:
            self._user_command()

    def set(self, value: bool):
        if value != self._on:
            self._on = value
            self._refresh()

    def get(self) -> bool:
        return self._on

    def _refresh(self):
        if self._on:
            _VARIANTS["_toggle_on"] = (
                t.tint(self._color, self._surface, 0.28), self._color,
                t.tint(self._color, self._surface, 0.38),
                t.tint(self._color, self._surface, 0.45),
                t.tint(self._color, self._surface, 0.5))
            self._variant = "_toggle_on"
        else:
            self._variant = "default"
        self._draw()


class Dropdown(Button):
    """A select control: a Button that posts a styled tk.Menu.

    tk.OptionMenu draws a raised bevel and a platform indicator that no amount
    of configuration removes, so the trigger is one of our own buttons and only
    the popup is a real Tk menu.
    """

    def __init__(self, master, values, *, value: Optional[str] = None,
                 command: Optional[Callable] = None, surface: str = t.BG_CARD,
                 font=None, **kwargs):
        self._values = list(values)
        self._value = value if value in self._values else self._values[0]
        self._on_select = command
        font = font or t.ui(t.SIZE_SM)
        super().__init__(master, self._label(self._value), command=self._popup,
                         surface=surface, font=font,
                         # Sized to the longest option, so choosing a shorter
                         # one does not make the row jump.
                         width=max(tkfont.Font(font=font).measure(
                             self._label(v)) for v in self._values) + t.PAD_MD * 2,
                         **kwargs)
        self._menu = tk.Menu(
            self, tearoff=0, font=font, bd=0, relief="flat",
            bg=t.BG_CARD, fg=t.TEXT, activebackground=t.ACCENT,
            activeforeground=t.TEXT_ON_ACCENT, activeborderwidth=0)
        for option in self._values:
            self._menu.add_command(
                label=option, command=lambda o=option: self._choose(o))

    @staticmethod
    def _label(value: str) -> str:
        return f"{value}  ▾"

    def get(self) -> str:
        return self._value

    def set(self, value: str):
        """Select without firing the command — for syncing to external state."""
        if value in self._values and value != self._value:
            self._value = value
            self.configure_button(text=self._label(value))

    def _popup(self):
        self._menu.post(self.winfo_rootx(),
                        self.winfo_rooty() + self.winfo_height())

    def _choose(self, value: str):
        self._value = value
        self.configure_button(text=self._label(value))
        if self._on_select is not None:
            self._on_select(value)


def entry(master, textvariable, *, width: int = 7, font=None,
          surface: str = t.BG_CARD) -> tk.Entry:
    """A flat text field with an accent focus ring.

    highlightthickness is doing the work here: Tk draws that border *outside*
    the widget, which is the only way to get a focus ring without a bevel.
    """
    return tk.Entry(
        master, textvariable=textvariable, width=width,
        font=font or t.mono(t.SIZE_SM), bg=t.BG_INSET, fg=t.TEXT,
        disabledbackground=t.BG_INSET, disabledforeground=t.TEXT_DIM,
        insertbackground=t.ACCENT, selectbackground=t.ACCENT_SOFT,
        selectforeground=t.TEXT, relief="flat", bd=0,
        highlightthickness=1, highlightbackground=t.BORDER,
        highlightcolor=t.ACCENT, justify="center",
    )


# ─── Slider ──────────────────────────────────────────────────────────────────

class Slider(tk.Canvas):
    """Horizontal slider showing commanded target *and* measured position.

    tk.Scale can only show one number. On a robot arm the interesting quantity
    is the gap between the two: the handle is where the joint was told to go,
    the tick is where it actually is, and a visible split means the joint is
    still moving, is being slew-limited, or is stalled against something.
    """

    TRACK_H = 6
    HANDLE_R = 7
    PAD_X = 10

    def __init__(self, master, *, minimum: float, maximum: float,
                 value: float = 0.0, command: Optional[Callable] = None,
                 color: str = t.ACCENT, height: int = 30,
                 surface: str = t.BG_CARD):
        super().__init__(master, height=height, bg=surface,
                         highlightthickness=0, bd=0, takefocus=0)
        self.minimum = minimum
        self.maximum = maximum
        self._value = value
        self._actual: Optional[float] = None
        self._command = command
        self._color = color
        self._surface = surface
        self._hover = False
        self._dragging = False
        self._drawn: tuple = ()

        self.bind("<Configure>", lambda _e: self._draw(force=True))
        self.bind("<Enter>", self._on_enter)
        self.bind("<Leave>", self._on_leave)
        self.bind("<ButtonPress-1>", self._on_press)
        self.bind("<B1-Motion>", self._on_motion)
        self.bind("<ButtonRelease-1>", self._on_release)

    # ── Public API ───────────────────────────────────────────────────────

    def get(self) -> float:
        return self._value

    def set(self, value: float):
        """Move the handle without firing the command — for programmatic
        updates from gamepad, playback and fault re-sync."""
        value = self._clamp(value)
        if abs(value - self._value) > 1e-6:
            self._value = value
            self._draw()

    def set_actual(self, value: Optional[float]):
        if self._actual is None or value is None or abs(value - self._actual) > 1e-4:
            self._actual = value
            self._draw()

    # ── Interaction ──────────────────────────────────────────────────────

    def _on_enter(self, _event):
        self._hover = True
        self._draw()

    def _on_leave(self, _event):
        self._hover = False
        self._draw()

    def _on_press(self, event):
        self._dragging = True
        self._seek(event.x)

    def _on_motion(self, event):
        if self._dragging:
            self._seek(event.x)

    def _on_release(self, _event):
        self._dragging = False
        self._draw()

    def _seek(self, x: float):
        value = self._clamp(self._x_to_value(x))
        if abs(value - self._value) > 1e-9:
            self._value = value
            self._draw()
        if self._command is not None:
            self._command(value)

    # ── Geometry ─────────────────────────────────────────────────────────

    def _span(self) -> float:
        return max(1e-9, self.maximum - self.minimum)

    def _track(self) -> tuple[float, float]:
        w = self.winfo_width()
        return (self.PAD_X + self.HANDLE_R, w - self.PAD_X - self.HANDLE_R)

    def _value_to_x(self, value: float) -> float:
        x0, x1 = self._track()
        return x0 + (self._clamp(value) - self.minimum) / self._span() * (x1 - x0)

    def _x_to_value(self, x: float) -> float:
        x0, x1 = self._track()
        if x1 <= x0:
            return self.minimum
        return self.minimum + (x - x0) / (x1 - x0) * self._span()

    def _clamp(self, value: float) -> float:
        return max(self.minimum, min(self.maximum, value))

    # ── Drawing ──────────────────────────────────────────────────────────

    def _draw(self, force: bool = False):
        w = self.winfo_width()
        if w < 20:
            return
        signature = (w, round(self._value, 4),
                     None if self._actual is None else round(self._actual, 4),
                     self._hover, self._dragging)
        if signature == self._drawn and not force:
            return
        self._drawn = signature

        self.delete("all")
        h = self.winfo_height()
        cy = h / 2
        x0, x1 = self._track()
        half = self.TRACK_H / 2

        # Trough
        round_rect(self, x0 - half, cy - half, x1 + half, cy + half, half,
                   fill=t.BG_INSET, outline=t.BORDER_SOFT, width=1)

        # Fill runs from the natural origin — zero if the joint travels both
        # ways, otherwise the low limit, which is where J3 (0.0 … 2.0) starts.
        origin = 0.0 if self.minimum < 0.0 < self.maximum else self.minimum
        ox = self._value_to_x(origin)
        vx = self._value_to_x(self._value)
        if abs(vx - ox) > 1:
            lo, hi = (ox, vx) if vx > ox else (vx, ox)
            round_rect(self, lo, cy - half, hi, cy + half, half,
                       fill=t.mix(self._surface, self._color, 0.55), outline="")

        # Origin tick, drawn over the fill so the sign of the command is legible
        if self.minimum < 0.0 < self.maximum:
            self.create_line(ox, cy - half - 3, ox, cy + half + 3,
                             fill=t.BORDER_FOCUS, width=1)

        # Measured position: a bright hairline. Deliberately not a second
        # handle — it is an indicator, and nothing about it is draggable.
        if self._actual is not None:
            ax = self._value_to_x(self._actual)
            self.create_line(ax, cy - half - 5, ax, cy + half + 5,
                             fill=t.TEXT, width=2, capstyle="round")

        # Handle
        r = self.HANDLE_R + (1 if (self._hover or self._dragging) else 0)
        ring = t.mix(self._surface, "#ffffff", 0.10)
        self.create_oval(vx - r, cy - r, vx + r, cy + r,
                         fill=self._color if self._dragging
                         else t.mix(self._surface, self._color, 0.92),
                         outline=ring, width=2)


# ─── Meter ───────────────────────────────────────────────────────────────────

class Meter(tk.Canvas):
    """A small 0…1 bar that turns amber then red as it approaches full.

    Used for torque against the joint's rotor limit: the number alone does not
    say whether 0.28 Nm is comfortable or nearly saturated, and the bar does.
    """

    def __init__(self, master, *, width: int = 58, height: int = 6,
                 surface: str = t.BG_CARD):
        super().__init__(master, width=width, height=height, bg=surface,
                         highlightthickness=0, bd=0, takefocus=0)
        self._surface = surface
        self._value = -1.0
        self.set(0.0)

    def set(self, fraction: float):
        fraction = max(0.0, min(1.0, fraction))
        if abs(fraction - self._value) < 0.005:
            return
        self._value = fraction
        self.delete("all")
        w = int(self["width"])
        h = int(self["height"])
        half = h / 2
        round_rect(self, 0.5, 0.5, w - 0.5, h - 0.5, half,
                   fill=t.BG_INSET, outline="")
        if fraction <= 0.001:
            return
        color = (t.DANGER if fraction > 0.85
                 else t.WARN if fraction > 0.6 else t.OK)
        round_rect(self, 0.5, 0.5, max(h, w * fraction), h - 0.5, half,
                   fill=color, outline="")


# ─── Axis bar ────────────────────────────────────────────────────────────────

class AxisBar(tk.Canvas):
    """Center-origin −1…+1 bar for one gamepad stick axis."""

    def __init__(self, master, *, width: int = 46, height: int = 8,
                 surface: str = t.BG_PANEL, color: str = t.ACCENT):
        super().__init__(master, width=width, height=height, bg=surface,
                         highlightthickness=0, bd=0, takefocus=0)
        self._color = color
        self._value = 99.0
        self.set(0.0)

    def set(self, value: float):
        value = max(-1.0, min(1.0, value))
        if abs(value - self._value) < 0.01:
            return
        self._value = value
        self.delete("all")
        w = int(self["width"])
        h = int(self["height"])
        half = h / 2
        round_rect(self, 0.5, 0.5, w - 0.5, h - 0.5, half,
                   fill=t.BG_INSET, outline="")
        cx = w / 2
        self.create_line(cx, 1, cx, h - 1, fill=t.BORDER_FOCUS, width=1)
        if abs(value) > 0.02:
            span = (w / 2 - 1) * abs(value)
            x0, x1 = (cx, cx + span) if value > 0 else (cx - span, cx)
            round_rect(self, x0, 1, x1, h - 1, half - 1,
                       fill=self._color, outline="")


# ─── Small helpers ───────────────────────────────────────────────────────────

def hairline(master, *, color: str = t.BORDER, horizontal: bool = True,
             thickness: int = 1) -> tk.Frame:
    """A 1 px rule. A Frame is the cheapest way to get one in Tk."""
    if horizontal:
        return tk.Frame(master, bg=color, height=thickness)
    return tk.Frame(master, bg=color, width=thickness)


class Dot(tk.Canvas):
    """A status LED. Small, and the only round thing in the status bar, so it
    reads as state at a glance."""

    def __init__(self, master, *, size: int = 9, surface: str = t.BG_PANEL,
                 color: str = t.TEXT_DIM):
        super().__init__(master, width=size, height=size, bg=surface,
                         highlightthickness=0, bd=0, takefocus=0)
        self._size = size
        self._surface = surface
        self._color = None
        self.set(color)

    def set(self, color: str):
        if color == self._color:
            return
        self._color = color
        self.delete("all")
        s = self._size
        # A dim halo of the same hue, so a lit dot has some presence at 9 px.
        self.create_oval(0, 0, s - 1, s - 1,
                         fill=t.mix(self._surface, color, 0.3), outline="")
        self.create_oval(2, 2, s - 3, s - 3, fill=color, outline="")
