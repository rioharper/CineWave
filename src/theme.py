"""
theme.py — design tokens for the control panel: color, type, spacing, radius.

Nothing here knows what a joint is. gui.py and widgets.py import these names so
that a color or a font size is changed in exactly one place, and so that the
palette can be read as a whole instead of being reverse-engineered from a
hundred literal hex strings.

Fonts are resolved at runtime, not hardcoded. The previous panel asked for
Consolas on a Raspberry Pi, which does not have it, so Tk silently substituted
its default and every carefully chosen size landed in the wrong family. init()
picks the first family that actually exists on this machine.
"""

from __future__ import annotations

import tkinter.font as tkfont


# ─── Palette ─────────────────────────────────────────────────────────────────
#
# Cool near-black grounds with a single blue accent. Status colors (ok / warn /
# danger) are reserved for machine state — never for decoration — so that any
# color on screen outside the joint palette means something.

BG_APP = "#0b0e14"        # window ground, the darkest surface
BG_PANEL = "#11151c"      # panel behind a group of cards
BG_CARD = "#161b24"       # a card
BG_INSET = "#0c1015"      # wells that things sit *in*: troughs, the timeline
BG_HOVER = "#1e2531"      # card/button under the cursor
BG_ACTIVE = "#28313f"     # button held down
BG_SUNKEN = "#0f131a"     # alternating timeline track

BORDER = "#232b39"        # default hairline
BORDER_SOFT = "#1a202b"   # barely-there separation between like surfaces
BORDER_FOCUS = "#334358"  # hovered / focused edge

TEXT = "#e4e9f2"          # primary
TEXT_MUTED = "#8d97a8"    # secondary labels
TEXT_DIM = "#59647a"      # tertiary: units, hints, inactive
TEXT_ON_ACCENT = "#08192b"  # dark ink for text sitting on a saturated fill

ACCENT = "#4c9eff"
ACCENT_HOVER = "#68adff"
ACCENT_PRESS = "#3b87e0"
ACCENT_SOFT = "#1b3050"   # accent at ~18% over BG_CARD, for tinted fills

OK = "#3fcf6e"
OK_HOVER = "#57dc82"
WARN = "#e0a234"
WARN_HOVER = "#eeb44b"
DANGER = "#f4574b"
DANGER_HOVER = "#ff6d61"
DANGER_PRESS = "#d63f34"
INFO = "#35d0c0"
VIOLET = "#a98bff"

# Per-joint identity color. Used for the joint name, its slider, and its
# timeline track, so a joint is the same color everywhere it appears.
JOINT_COLORS = {
    1: "#4c9eff",   # blue
    2: "#3fcf6e",   # green
    3: "#a98bff",   # violet
    4: "#e0a234",   # amber
    5: "#35d0c0",   # teal
    6: "#f4574b",   # red
}


def joint_color(motor_id: int) -> str:
    return JOINT_COLORS.get(motor_id, ACCENT)


# ─── Color math ──────────────────────────────────────────────────────────────
#
# Tk has no alpha channel: a canvas item is opaque or it is not drawn. Every
# "translucent" effect in this UI — a tinted fill, a dimmed track line, a
# disabled label — is really an opaque blend computed here against whatever
# surface it sits on.

def mix(color_a: str, color_b: str, amount: float) -> str:
    """Blend two #rrggbb colors. amount=0 returns color_a, 1 returns color_b."""
    amount = max(0.0, min(1.0, amount))
    ar, ag, ab = _rgb(color_a)
    br, bg, bb = _rgb(color_b)
    return "#%02x%02x%02x" % (
        round(ar + (br - ar) * amount),
        round(ag + (bg - ag) * amount),
        round(ab + (bb - ab) * amount),
    )


def tint(color: str, surface: str = BG_CARD, amount: float = 0.22) -> str:
    """`color` laid over `surface` at low strength — a fill that reads as a
    wash of the color rather than the color itself."""
    return mix(surface, color, amount)


def _rgb(color: str) -> tuple[int, int, int]:
    value = color.lstrip("#")
    return (int(value[0:2], 16), int(value[2:4], 16), int(value[4:6], 16))


# ─── Typography ──────────────────────────────────────────────────────────────
#
# Two families, each with a job. Sans carries labels, buttons and headings.
# Mono carries every number, because a telemetry readout that changes 25 times
# a second must not reflow: proportional digits make the whole row twitch
# sideways on every update, which reads as noise and hides real motion.

_UI_STACK = ("Inter", "Cantarell", "DejaVu Sans", "Liberation Sans", "Helvetica")
_MONO_STACK = ("JetBrains Mono", "DejaVu Sans Mono", "Noto Sans Mono",
               "Liberation Mono", "Courier")

UI_FAMILY = "TkDefaultFont"
MONO_FAMILY = "TkFixedFont"

# Size ramp. Kept short on purpose — five steps is enough hierarchy, and every
# extra one is another chance for two things to be almost-but-not-quite equal.
SIZE_XS = 8
SIZE_SM = 9
SIZE_BASE = 10
SIZE_MD = 11
SIZE_LG = 13
SIZE_XL = 15
SIZE_TITLE = 19


def init(root) -> None:
    """Resolve the font families against what this machine actually has.

    Must run once, after the Tk root exists — tkfont.families() needs a live
    interpreter to ask.
    """
    global UI_FAMILY, MONO_FAMILY
    available = {family.lower(): family for family in tkfont.families(root)}
    UI_FAMILY = _first_available(
        _UI_STACK, available, tkfont.nametofont("TkDefaultFont").cget("family"))
    MONO_FAMILY = _first_available(
        _MONO_STACK, available, tkfont.nametofont("TkFixedFont").cget("family"))


def _first_available(stack, available: dict, fallback: str) -> str:
    for name in stack:
        if name.lower() in available:
            return available[name.lower()]
    return fallback


def ui(size: int = SIZE_BASE, weight: str = "normal") -> tuple:
    return (UI_FAMILY, size, weight)


def mono(size: int = SIZE_SM, weight: str = "normal") -> tuple:
    return (MONO_FAMILY, size, weight)


# ─── Spacing and geometry ────────────────────────────────────────────────────
#
# A 4 px base grid. Every pad, gap and inset below is a multiple of it, which
# is most of what makes a dense panel look deliberate rather than assembled.

PAD_XS = 4
PAD_SM = 8
PAD_MD = 12
PAD_LG = 16
PAD_XL = 24

RADIUS_SM = 4
RADIUS_MD = 6
RADIUS_LG = 8

BUTTON_H = 28
BUTTON_H_LG = 32
