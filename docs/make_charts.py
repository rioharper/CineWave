#!/usr/bin/env python3
"""
make_charts.py — Regenerate the SVG figures embedded in README.md.

    python3 docs/make_charts.py

Every figure is derived from the code and config that actually ship: the
easing curves come from keyframes.ease(), the ramps from motion.slew_toward()
driven by the real per-joint slew_rate, the stick curve from
gamepad.normalize_stick(), the travel bars from JOINT_DEFS.  Change a tuning
value in config.py, re-run this, and the figures follow.

The one measured figure is the control-cycle software budget, timed on
whatever machine runs this script.  It excludes the CAN round-trip, which
dominates on real hardware — see the caption in README.md.

No third-party dependencies: the SVG is emitted as text.  Colours are
mid-tones on a transparent background so the figures stay legible in both
GitHub light and dark themes.
"""

from __future__ import annotations

import sys
import time
from pathlib import Path

SRC = Path(__file__).resolve().parent.parent / "src"
sys.path.insert(0, str(SRC))

from config import (                                          # noqa: E402
    JOINT_DEFS,
    motor_torque_limit,
    CONTROL_RATE_HZ,
    DEFAULT_SLEW_RATE,
    GAMEPAD_DEADZONE,
    position_range,
)
from gamepad import normalize_stick                           # noqa: E402
from keyframes import EaseType, Keyframe, KeyframeStore, ease  # noqa: E402
from motion import slew_toward                                # noqa: E402

OUT = Path(__file__).resolve().parent

# ─── Palette ─────────────────────────────────────────────────────────────────
# Chosen to sit on either a white or a #0d1117 background without a fill.

INK = "#8b949e"        # axes, ticks, secondary text
INK_STRONG = "#adbac7"  # titles, labels
GRID = "#8b949e33"     # gridlines (alpha suffix)
SERIES = ["#58a6ff", "#3fb950", "#bc8cff", "#e3b341", "#39d2c0", "#f85149"]
WARN = "#f85149"

FONT = "ui-monospace, SFMono-Regular, Consolas, monospace"


# ─── Minimal SVG builder ─────────────────────────────────────────────────────

class Svg:
    def __init__(self, width: int, height: int, title: str, subtitle: str = ""):
        self.w, self.h = width, height
        self.parts: list[str] = []
        self.text(16, 24, title, size=14, color=INK_STRONG, weight="bold")
        if subtitle:
            self.text(16, 42, subtitle, size=11, color=INK)

    def text(self, x, y, s, size=11, color=INK, anchor="start", weight="normal"):
        s = (s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;"))
        self.parts.append(
            f'<text x="{x:.1f}" y="{y:.1f}" font-family="{FONT}" '
            f'font-size="{size}" fill="{color}" text-anchor="{anchor}" '
            f'font-weight="{weight}">{s}</text>')

    def line(self, x1, y1, x2, y2, color=GRID, width=1, dash=None):
        d = f' stroke-dasharray="{dash}"' if dash else ""
        self.parts.append(
            f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" '
            f'stroke="{color}" stroke-width="{width}"{d}/>')

    def rect(self, x, y, w, h, color, rx=2, opacity=1.0):
        self.parts.append(
            f'<rect x="{x:.1f}" y="{y:.1f}" width="{max(w, 0):.1f}" '
            f'height="{max(h, 0):.1f}" rx="{rx}" fill="{color}" '
            f'opacity="{opacity}"/>')

    def path(self, points, color, width=2, dash=None):
        if not points:
            return
        d = "M " + " L ".join(f"{x:.2f},{y:.2f}" for x, y in points)
        da = f' stroke-dasharray="{dash}"' if dash else ""
        self.parts.append(
            f'<path d="{d}" fill="none" stroke="{color}" stroke-width="{width}" '
            f'stroke-linejoin="round" stroke-linecap="round"{da}/>')

    def dot(self, x, y, r, color):
        self.parts.append(
            f'<circle cx="{x:.2f}" cy="{y:.2f}" r="{r}" fill="{color}"/>')

    def save(self, name):
        body = "\n  ".join(self.parts)
        svg = (f'<svg xmlns="http://www.w3.org/2000/svg" width="{self.w}" '
               f'height="{self.h}" viewBox="0 0 {self.w} {self.h}" '
               f'role="img">\n  {body}\n</svg>\n')
        (OUT / name).write_text(svg, encoding="utf-8")
        print(f"  wrote docs/{name}")


# ─── 1. Easing curves ────────────────────────────────────────────────────────

def chart_easing():
    cols, rows = 4, 2
    cw, ch = 150, 118
    pad_x, pad_y = 16, 58
    svg = Svg(cols * cw + 2 * pad_x, rows * ch + pad_y + 16,
              "Easing curves",
              "keyframes.ease() — the shape of a move between two keyframes")

    for i, et in enumerate(EaseType):
        cx = pad_x + (i % cols) * cw
        cy = pad_y + (i // cols) * ch
        box = 78
        x0, y0 = cx + 10, cy + 12          # plot origin (top-left of the box)
        color = SERIES[i % len(SERIES)]

        svg.rect(x0, y0, box, box, GRID, rx=3, opacity=0.35)
        # y = x reference
        svg.line(x0, y0 + box, x0 + box, y0, color=GRID, width=1, dash="3 3")

        pts = [(x0 + (n / 60) * box, y0 + box - ease(n / 60, et) * box)
               for n in range(61)]
        svg.path(pts, color, width=2)
        svg.text(cx + 10, cy + box + 28, et.value, size=9, color=INK)

    return svg.save("chart-easing.svg")


# ─── 2. Slew-rate limiter step response ──────────────────────────────────────

def chart_slew():
    """How fast the *commanded* target may move after a 1.0 rev slider jump."""
    w, h = 760, 340
    left, right, top, bottom = 64, 200, 74, 46
    svg = Svg(w, h, "Slew-rate limiter — response to a 1.0 rev slider jump",
              f"motion.slew_toward() at {CONTROL_RATE_HZ} Hz. Commanded target, "
              f"not measured motion.")

    plot_w = w - left - right
    plot_h = h - top - bottom
    period = 1.0 / CONTROL_RATE_HZ
    t_max = 1.5
    step = 1.0

    def sx(t):
        return left + (t / t_max) * plot_w

    def sy(v):
        return top + plot_h - (v / (step * 1.1)) * plot_h

    # Grid + axes
    for v in (0.0, 0.25, 0.5, 0.75, 1.0):
        y = sy(v)
        svg.line(left, y, left + plot_w, y)
        svg.text(left - 8, y + 4, f"{v:.2f}", size=10, anchor="end")
    for tick in range(0, 7):
        t = tick * 0.25
        x = sx(t)
        svg.line(x, top, x, top + plot_h)
        svg.text(x, top + plot_h + 18, f"{t:.2f}", size=10, anchor="middle")
    svg.text(left - 8, top - 10, "rev", size=10, anchor="end")
    svg.text(left + plot_w / 2, h - 10, "seconds since the jump",
             size=10, anchor="middle")

    # The instantaneous slider jump the limiter is protecting against
    svg.path([(sx(0), sy(0)), (sx(0), sy(step)), (sx(t_max), sy(step))],
             WARN, width=1.5, dash="4 3")
    svg.text(sx(t_max) + 8, sy(step) + 4, "raw slider (step)", size=10, color=WARN)

    # One trace per configured joint, plus the fallback rate
    rates: list[tuple[str, float]] = [
        (jdef["label"], jdef.get("slew_rate", DEFAULT_SLEW_RATE))
        for jdef in JOINT_DEFS
    ]
    seen: dict[float, str] = {}
    for i, (label, rate) in enumerate(rates):
        color = SERIES[i % len(SERIES)]
        pts, value, t = [], 0.0, 0.0
        while t <= t_max:
            pts.append((sx(t), sy(value)))
            value = slew_toward(value, step, rate * period)
            t += period

        # Joints sharing a rate trace the same line — dash the later ones so
        # they stay visible instead of hiding under the first.
        duplicate = rate in seen
        svg.path(pts, color, width=2, dash="6 4" if duplicate else None)
        seen.setdefault(rate, label)

        settle = step / rate
        svg.dot(sx(min(settle, t_max)), sy(step), 3, color)
        svg.text(sx(t_max) + 8, top + 16 + i * 18,
                 f"{label}  {rate:g} rev/s → {settle * 1000:.0f} ms"
                 f"{'  (as ' + seen[rate].split(' ')[0] + ')' if duplicate else ''}",
                 size=10, color=color)

    return svg.save("chart-slew.svg")


# ─── 3. Gamepad stick response ───────────────────────────────────────────────

def chart_stick():
    w, h = 420, 300
    left, right, top, bottom = 54, 20, 68, 44
    svg = Svg(w, h, "Gamepad stick response",
              f"gamepad.normalize_stick() — {GAMEPAD_DEADZONE:g} deadzone, rescaled")

    plot_w, plot_h = w - left - right, h - top - bottom

    def sx(v):
        return left + (v + 1) / 2 * plot_w

    def sy(v):
        return top + plot_h - (v + 1) / 2 * plot_h

    for frac in (-1.0, -0.5, 0.0, 0.5, 1.0):
        svg.line(left, sy(frac), left + plot_w, sy(frac))
        svg.text(left - 8, sy(frac) + 4, f"{frac:+.1f}", size=10, anchor="end")
        svg.line(sx(frac), top, sx(frac), top + plot_h)
        svg.text(sx(frac), top + plot_h + 18, f"{frac:+.1f}", size=10, anchor="middle")

    # Deadzone band
    svg.rect(sx(-GAMEPAD_DEADZONE), top,
             sx(GAMEPAD_DEADZONE) - sx(-GAMEPAD_DEADZONE), plot_h,
             WARN, rx=0, opacity=0.13)
    svg.text(sx(0), top - 8, "deadzone", size=9, color=WARN, anchor="middle")

    # y = x reference, then the real curve
    svg.path([(sx(-1), sy(-1)), (sx(1), sy(1))], GRID, width=1, dash="3 3")
    pts = [(sx(raw / 200 - 1),
            sy(normalize_stick(int((raw / 200 - 1) * 32768) + 32768)))
           for raw in range(401)]
    svg.path(pts, SERIES[0], width=2)

    svg.text(left + plot_w / 2, h - 8, "raw stick deflection",
             size=10, anchor="middle")
    svg.text(left - 8, top - 10, "out", size=10, anchor="end")
    return svg.save("chart-stick.svg")


# ─── 4. Configured joint travel and torque ───────────────────────────────────

def chart_travel():
    row_h = 34
    w = 720
    h = 92 + len(JOINT_DEFS) * row_h + 24
    left, right = 108, 210
    svg = Svg(w, h, "Configured joint envelope",
              "JOINT_DEFS in config.py — travel, joint-side design torque, and the rotor limit it becomes")

    plot_w = w - left - right
    lo = min(position_range(j)[0] for j in JOINT_DEFS)
    hi = max(position_range(j)[1] for j in JOINT_DEFS)
    span = hi - lo

    def sx(v):
        return left + (v - lo) / span * plot_w

    # Zero reference
    svg.line(sx(0), 74, sx(0), 74 + len(JOINT_DEFS) * row_h, color=INK, width=1)
    svg.text(sx(0), 68, "0", size=9, anchor="middle")

    for i, jdef in enumerate(JOINT_DEFS):
        y = 84 + i * row_h
        position_min, position_max = position_range(jdef)
        color = SERIES[i % len(SERIES)]

        svg.text(16, y + 14, jdef["label"], size=11, color=INK_STRONG)
        svg.rect(sx(position_min), y + 3,
                 sx(position_max) - sx(position_min), 16, color, opacity=0.75)
        svg.text(sx(position_min) - 6, y + 15, f"{position_min:+.2f}",
                 size=9, anchor="end")
        svg.text(sx(position_max) + 6, y + 15, f"{position_max:+.2f}", size=9)

        homing = "homed" if jdef.get("needs_homing") else "rezero"
        svg.text(w - right + 60, y + 15,
                 f"{jdef['design_torque']:g} Nm @ {jdef['gear_ratio']:g}:1 "
                 f"→ {motor_torque_limit(jdef):.2f} · {homing}",
                 size=9, color=INK)

    svg.text(left + plot_w / 2, h - 8, "motor revolutions",
             size=10, anchor="middle")
    return svg.save("chart-travel.svg")


# ─── 5. Measured control-cycle software budget ───────────────────────────────

def chart_budget(samples: int = 2000):
    """Time the per-cycle Python work. Excludes the CAN round-trip."""
    store = KeyframeStore()
    for n in range(12):
        store.add(Keyframe(time=float(n),
                           positions={j["motor_id"]: 0.1 * n for j in JOINT_DEFS}))

    rates = [(j["motor_id"], j.get("slew_rate", DEFAULT_SLEW_RATE))
             for j in JOINT_DEFS]

    timings = []
    for _ in range(samples):
        start = time.perf_counter()
        positions = store.interpolate(5.5)
        for motor_id, rate in rates:
            slew_toward(positions.get(motor_id, 0.0), 1.0, rate * 0.02)
        timings.append((time.perf_counter() - start) * 1e6)
    timings.sort()

    budget_us = 1e6 / CONTROL_RATE_HZ
    p50 = timings[len(timings) // 2]
    p99 = timings[int(len(timings) * 0.99)]

    w, h = 720, 190
    left, right = 16, 16
    svg = Svg(w, h, "Control-cycle software budget",
              f"{len(JOINT_DEFS)} joints · interpolate + slew, "
              f"{samples} samples on this machine")

    bar_w = w - left - right
    y = 78
    svg.rect(left, y, bar_w, 30, GRID, opacity=0.5)
    svg.rect(left, y, max(bar_w * p99 / budget_us, 2), 30, SERIES[1])

    svg.text(left, y - 8, f"p50 {p50:.1f} µs   ·   p99 {p99:.1f} µs   of "
                          f"{budget_us:.0f} µs per cycle "
                          f"({p99 / budget_us * 100:.2f}% used)",
             size=11, color=INK_STRONG)
    svg.text(left + bar_w, y + 50, f"{budget_us:.0f} µs "
             f"({CONTROL_RATE_HZ} Hz)", size=10, anchor="end")
    svg.text(left, y + 50,
             "Python overhead only — the moteus CAN round-trip is excluded "
             "and dominates on real hardware.", size=10, color=INK)
    svg.save("chart-budget.svg")
    return p50, p99, budget_us


if __name__ == "__main__":
    print("Generating figures from src/ config and code:")
    chart_easing()
    chart_slew()
    chart_stick()
    chart_travel()
    p50, p99, budget = chart_budget()
    print(f"\nControl cycle: p50 {p50:.1f} µs, p99 {p99:.1f} µs "
          f"of {budget:.0f} µs ({p99 / budget * 100:.2f}%)")
