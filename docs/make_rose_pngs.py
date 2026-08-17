#!/usr/bin/env python3
"""
make_rose_pngs.py — Render the rotor-error figures as PNGs.

    python3 docs/make_rose_pngs.py                    # both layouts, both themes
    python3 docs/make_rose_pngs.py --layout figure    # bare figures only
    python3 docs/make_rose_pngs.py --theme dark
    python3 docs/make_rose_pngs.py --scale 3          # 1.5x the pixels

Two layouts, because they answer different needs:

  slide   docs/slides/   a 1920x1080 frame carrying its own title, eyebrow and
                         footnote — drops straight into a 16:9 deck as-is.
  figure  docs/figures/  the figure alone, cropped to its own bounds, no titling
                         of any kind — for a deck that supplies its own.

Both default to a device scale of 2, so a slide is 3840x2160 and a figure is
whatever its natural size doubles to.

The CSS and the drawing code are lifted out of docs/rotor-error-roses.html
rather than duplicated, so the slides cannot drift from the page: run
make_rose_chart.py first, then this.  Each figure in that bundle bails out
unless its own container is present, which is what lets one slide render one
figure.

Requires chromium (or set CHROMIUM to another Chrome-family binary).
"""

from __future__ import annotations

import argparse
import os
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
PAGE = ROOT / "docs" / "rotor-error-roses.html"
OUT_SLIDES = ROOT / "docs" / "slides"
OUT_FIGURES = ROOT / "docs" / "figures"

# Ground showing around a bare figure: enough to clear the plate's drop shadow
# (24px blur, 8px down) without reading as a margin.
FIG_PAD = 32

# ─── Figures ────────────────────────────────────────────────────────────────
# `width` is the figure's own column width in CSS px inside the 1920 frame.
# It is a HEIGHT budget in disguise: every rose is square and every bar chart
# has a fixed viewBox, so widening a figure makes it taller, and anything
# taller than the body slot overflows a centred flex item in BOTH directions —
# i.e. up over the title.  The slot is roughly:
#
#   1080 - 62 (top pad) - 58 (bottom pad) - 110 (head) - 52 (gaps) - 50 (foot)
#     = ~748 px
#
# so each width below is chosen to keep the figure's natural height under that.
# `slide_css` carries per-figure overrides that only apply to the slide layout.

FIGURES = [
    {
        "slug": "01-j4-before-after", "fig_width": 1500,
        "eyebrow": "J4 · elbow · commutation offset table",
        "title": "A magnet re-bonded wrong, and the same magnet re-seated",
        "html": '<div class="plate"><div class="pair" id="hero"></div></div>',
        "width": 1150,
        "note": "Both roses on one radial scale · 64 samples over one mechanical revolution",
    },
    {
        "slug": "02-reading-a-rose", "fig_width": 1560,
        "eyebrow": "How to read the figure",
        "title": "The shape of the distortion names the defect",
        "html": '<div class="plate"><div class="key" id="key"></div></div>',
        "width": 1480,
        "note": "Idealised traces · harmonic k counts lobes per mechanical revolution",
    },
    {
        "slug": "03-all-joints", "fig_width": 1500,
        "eyebrow": "Six joints, as commissioned",
        "title": "Every rotor on the arm, same scale",
        "html": '<div class="plate"><div class="grid6" id="grid"></div></div>',
        "width": 1760,
        # Six across rather than the page's 3x2: one row of squares fits the
        # 16:9 slot far better, and the joints read left-to-right in order.
        # The page's border rules assume 3 columns, so they are restated here.
        "slide_css": """
          .slide-body .grid6 { grid-template-columns: repeat(6, 1fr); }
          .slide-body .grid6 > .cell { border-top: 0; border-left: 1px solid var(--rule); }
          .slide-body .grid6 > .cell:first-child { border-left: 0; }
        """,
        "note": "J5 is the open one: same motor and mount as J4, 5.3× the harmonic content",
    },
    {
        "slug": "04-harmonics", "fig_width": 1600,
        "eyebrow": "J4 · harmonic decomposition",
        "title": "k=2 towering over k=1 is the whole diagnosis",
        "html": ('<div class="plate chart-pad">'
                 '<div class="legend" style="margin-bottom:18px" id="harm-legend"></div>'
                 '<div id="harm"></div></div>'),
        "width": 1560,
        "note": "k=1 is eccentricity · k≥2 is tilt or air gap · amplitudes in mechanical degrees",
    },
    {
        "slug": "05-at-the-output", "fig_width": 1600,
        "eyebrow": "Encoder error ÷ gear reduction",
        "title": "What actually reaches the camera",
        "html": '<div class="plate chart-pad"><div id="output"></div></div>',
        "width": 1560,
        "note": "J6 has the second-cleanest table and the second-worst output error — at 1:1 nothing divides it",
    },
    {
        "slug": "06-repeatability", "fig_width": 1600,
        "eyebrow": "J5 · six consecutive calibrations",
        "title": "The instrument, measured against itself",
        "html": '<div class="plate chart-pad"><div id="repeat"></div></div>',
        "width": 1700,
        "note": "Under 1% spread within each group — the fault is geometry, not noise",
    },
]

SLIDE_CSS = """
html, body { margin: 0; padding: 0; }
body {
  width: 1920px; height: 1080px;
  background: var(--ground);
  display: flex; align-items: center; justify-content: center;
  overflow: hidden;
}
.stage {
  width: 100%; height: 100%;
  padding: 62px 80px 58px;
  display: flex; flex-direction: column; gap: 26px;
}
.slide-head { display: flex; flex-direction: column; gap: 7px; flex: none; }
.slide-head .eb {
  font-family: var(--mono); font-size: 15px; letter-spacing: 0.2em;
  text-transform: uppercase; color: var(--ink-3);
}
.slide-head h1 {
  font-family: var(--mono); font-size: 40px; font-weight: 600;
  letter-spacing: -0.02em; line-height: 1.14; margin: 0; color: var(--ink);
  text-wrap: balance;
}
.slide-body { flex: 1; display: flex; align-items: center; justify-content: center; min-height: 0; }
.slide-body > * { width: 100%; }
.slide-foot {
  flex: none; font-family: var(--mono); font-size: 15px; color: var(--ink-3);
  letter-spacing: 0.02em; border-top: 1px solid var(--rule); padding-top: 16px;
  display: flex; justify-content: space-between; gap: 32px;
}
.slide-foot .src { color: var(--ink-3); opacity: 0.75; white-space: nowrap; }
/* the figures were sized for a 1140px page; scale their type up for a 1920 frame */
.slide-body .readout .big { font-size: 42px; }
.slide-body .readout .unit, .slide-body .cell-head .when { font-size: 15px; }
.slide-body .cell-head .who { font-size: 15px; }
.slide-body .readout .tag { font-size: 13px; }
/* the readout is one line or it is nothing — a wrapped unit or pill reads as a bug */
.slide-body .readout .unit, .slide-body .readout .tag { white-space: nowrap; }
.slide-body .cap { font-size: 16px; }
.slide-body .mini-val { font-size: 24px; }
.slide-body .mini-head .id { font-size: 16px; }
.slide-body .mini-head .ratio, .slide-body .mini-sub { font-size: 13px; }
/* reserve both lines so a wrapped caption cannot shove one rose below its row */
.slide-body .mini-sub { min-height: 2.8em; }
.slide-body .legend { font-size: 15px; }
.slide-body .key h3 { font-size: 16px; }
.slide-body .key p { font-size: 16px; }
.slide-body .key .kbadge { font-size: 13px; }
/* the page's hover affordance is meaningless in a still */
.slide-body .legend .hint { display: none; }
"""


def extract(page: str) -> tuple[str, str]:
    """Pull the token/component CSS and the drawing bundle out of the page."""
    css = re.search(r"<style>(.*?)</style>", page, re.S)
    js = re.search(r"<script>(.*?)</script>", page, re.S)
    if not css or not js:
        sys.exit("could not find <style>/<script> in the page — run make_rose_chart.py first")
    return css.group(1), js.group(1)


FIGURE_CSS = f"""
html, body {{ margin: 0; padding: 0; }}
body {{
  background: var(--ground);
  padding: {FIG_PAD}px;
  width: max-content;
}}
/* the page sized these for a 1140px column; nudge up for a standalone figure */
.fig .readout .big {{ font-size: 40px; }}
.fig .readout .unit, .fig .cell-head .when, .fig .cell-head .who {{ font-size: 14px; }}
.fig .readout .tag {{ font-size: 12.5px; }}
.fig .readout .unit, .fig .readout .tag {{ white-space: nowrap; }}
.fig .cap {{ font-size: 15px; }}
.fig .mini-val {{ font-size: 23px; }}
.fig .mini-head .id {{ font-size: 15px; }}
.fig .mini-head .ratio, .fig .mini-sub {{ font-size: 12.5px; }}
.fig .mini-sub {{ min-height: 2.8em; }}
.fig .legend {{ font-size: 14px; }}
.fig .key h3 {{ font-size: 15px; }}
.fig .key p {{ font-size: 15px; }}
.fig .key .kbadge {{ font-size: 12.5px; }}
/* no titling of any kind, and no hover affordance in a still */
.fig .legend .hint {{ display: none; }}
"""

# Reports the figure's rendered height so the second pass can size the window to
# it.  Chromium's --screenshot captures the viewport, and there is no element
# capture without driving DevTools — so measure in pass 1, crop by construction
# in pass 2.  Written into the DOM because --dump-dom is what comes back.
MEASURE_JS = """
const b = document.querySelector('.fig').getBoundingClientRect();
document.getElementById('__m').textContent =
  Math.ceil(b.width) + 'x' + Math.ceil(b.height);
"""


def page_html(fig: dict, css: str, js: str, theme: str, layout: str,
              measure: bool = False) -> str:
    stamp = ' data-theme="dark"' if theme == "dark" else ' data-theme="light"'
    head = (f"<!doctype html><html{stamp}><head><meta charset='utf-8'>"
            f"<style>{css}</style>")

    if layout == "slide":
        head += (f"<style>{SLIDE_CSS}</style>"
                 f"<style>{fig.get('slide_css', '')}</style></head><body>")
        body = (f'<div class="stage">'
                f'  <div class="slide-head"><span class="eb">{fig["eyebrow"]}</span>'
                f'  <h1>{fig["title"]}</h1></div>'
                f'  <div class="slide-body"><div style="max-width:{fig["width"]}px;margin:0 auto">'
                f'  {fig["html"]}</div></div>'
                f'  <div class="slide-foot"><span>{fig["note"]}</span>'
                f'  <span class="src">CineWave · cal/j*-caltable-*.json</span></div>'
                f"</div>")
    else:
        head += f"<style>{FIGURE_CSS}</style></head><body>"
        body = (f'<div class="fig" style="width:{fig["fig_width"]}px">'
                f'{fig["html"]}</div>')

    tail = f"<script>{js}</script>"
    if measure:
        tail += f'<div id="__m" style="display:none"></div><script>{MEASURE_JS}</script>'
    return head + body + tail + "</body></html>"


def run(binary: str, src: Path, args: list[str], timeout: int = 180):
    return subprocess.run(
        [binary, "--headless", "--disable-gpu", "--no-sandbox", "--hide-scrollbars",
         "--virtual-time-budget=5000", *args, str(src)],
        capture_output=True, text=True, timeout=timeout)


def measure(binary: str, src: Path) -> tuple[int, int]:
    """Pass 1 — render offscreen and read the figure's own box back out."""
    r = run(binary, src, ["--dump-dom", "--window-size=2400,4000"])
    m = re.search(r'id="__m"[^>]*>(\d+)x(\d+)<', r.stdout)
    if not m:
        print(r.stderr.strip()[-500:], file=sys.stderr)
        sys.exit(f"could not measure {src.name} — no size reported")
    return int(m.group(1)), int(m.group(2))


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--theme", choices=["light", "dark", "both"], default="both")
    ap.add_argument("--layout", choices=["slide", "figure", "both"], default="both")
    ap.add_argument("--scale", type=int, default=2, help="device scale factor (default 2)")
    args = ap.parse_args()

    binary = os.environ.get("CHROMIUM") or shutil.which("chromium") \
        or shutil.which("chromium-browser") or shutil.which("google-chrome")
    if not binary:
        sys.exit("no chromium found — install it or set CHROMIUM=/path/to/chrome")

    if not PAGE.exists():
        sys.exit(f"{PAGE.relative_to(ROOT)} missing — run make_rose_chart.py first")
    css, js = extract(PAGE.read_text())

    themes = ["light", "dark"] if args.theme == "both" else [args.theme]
    layouts = ["slide", "figure"] if args.layout == "both" else [args.layout]
    written: list[tuple[Path, int, int]] = []

    with tempfile.TemporaryDirectory() as tmp:
        for layout in layouts:
            out = OUT_SLIDES if layout == "slide" else OUT_FIGURES
            out.mkdir(parents=True, exist_ok=True)
            for theme in themes:
                for fig in FIGURES:
                    stem = f"{fig['slug']}-{theme}"
                    dest = out / f"{stem}.png"

                    if layout == "slide":
                        w, h = 1920, 1080
                    else:
                        probe = Path(tmp) / f"{stem}-probe.html"
                        probe.write_text(page_html(fig, css, js, theme, layout, measure=True))
                        fw, fh = measure(binary, probe)
                        w, h = fw + 2 * FIG_PAD, fh + 2 * FIG_PAD

                    src = Path(tmp) / f"{stem}-{layout}.html"
                    src.write_text(page_html(fig, css, js, theme, layout))
                    r = run(binary, src, [
                        f"--force-device-scale-factor={args.scale}",
                        f"--window-size={w},{h}",
                        f"--screenshot={dest}",
                    ])
                    if not dest.exists():
                        print(r.stderr.strip()[-500:], file=sys.stderr)
                        sys.exit(f"failed to render {dest.name}")
                    written.append((dest, w * args.scale, h * args.scale))

    for layout in layouts:
        out = OUT_SLIDES if layout == "slide" else OUT_FIGURES
        rows = [x for x in written if x[0].parent == out]
        print(f"\n{out.relative_to(ROOT)}/  — {len(rows)} PNGs")
        for p, w, h in rows:
            print(f"  {p.name:<34} {w}x{h}  {p.stat().st_size / 1024:,.0f} KB")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
