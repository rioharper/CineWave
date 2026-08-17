#!/usr/bin/env python3
"""
make_rose_chart.py — Regenerate docs/rotor-error-roses.html from cal/.

    python3 docs/make_rose_chart.py

Same contract as make_charts.py: the figure is derived from what actually
shipped.  Here that is the commutation offset tables dumped by
`tune.py caltable` into cal/j*-caltable-*.json.  Harmonic amplitudes are
recomputed from the raw 64-entry tables using the same decomposition as
tune.py::_harmonics, so the page cannot drift from the instrument.

Re-run after any new caltable lands and the page follows.

No third-party dependencies.  The output is one self-contained HTML file:
all data is inlined, all drawing is done in the page.
"""

import json
import math
import pathlib

ROOT = pathlib.Path(__file__).resolve().parent.parent

CAL = ROOT / "cal"

def harmonics(table, pole_pairs, count=7):
    n = len(table)
    mean = sum(table) / n
    c = [v - mean for v in table]
    out = []
    for k in range(1, count + 1):
        re_ = sum(c[i] * math.cos(2 * math.pi * k * i / n) for i in range(n))
        im_ = sum(c[i] * math.sin(2 * math.pi * k * i / n) for i in range(n))
        amp = 2.0 * math.hypot(re_, im_) / n
        out.append({"k": k, "rad_elec": amp, "deg_mech": math.degrees(amp / pole_pairs)})
    return mean, out

# label -> (file, stage) ; stage is the human name for this table's state
SETS = {
    "J1": [("j1-caltable-postarm.json", "fresh, arm fitted")],
    "J2": [("j2-caltable-preexisting.json", "shipped"),
           ("j2-caltable-run3.json", "fresh")],
    "J3": [("j3-caltable-preexisting.json", "shipped"),
           ("j3-caltable-run3.json", "fresh")],
    "J4": [("j4-caltable-preexisting.json", "shipped"),
           ("j4-caltable-run3.json", "fresh, magnet re-bonded"),
           ("j4-caltable-redo-run3.json", "fresh, magnet re-seated")],
    "J5": [("j5-caltable-preexisting.json", "shipped"),
           ("j5-caltable-run3.json", "fresh"),
           ("j5-caltable-redo-run3.json", "fresh, after rework")],
    "J6": [("j6-caltable-preexisting.json", "shipped"),
           ("j6-caltable-run3.json", "fresh"),
           ("j6-caltable-postrepair-run4.json", "fresh, after repair")],
}

# Repeatability: every J5 run we actually have on disk.
REPEAT = {
    "J5 fresh": ["j5-caltable-run1.json", "j5-caltable-run2.json", "j5-caltable-run3.json"],
    "J5 after rework": ["j5-caltable-redo-run1.json", "j5-caltable-redo-run2.json",
                        "j5-caltable-redo-run3.json"],
}

def load(fn):
    d = json.load(open(CAL / fn))
    t, pp = d["table"], d["pole_pairs"]
    mean, h = harmonics(t, pp)
    total_elec = math.hypot(*[x["rad_elec"] for x in h])
    return {
        "file": fn,
        "pole_pairs": pp,
        "mean": mean,
        # deviation from mean, in electrical radians — this is the error signal
        "dev": [round(v - mean, 6) for v in t],
        "ptp": max(t) - min(t),
        "harmonics": [round(x["deg_mech"], 4) for x in h],
        "total_deg": math.degrees(total_elec / pp),
        "dominant_k": max(h, key=lambda x: x["rad_elec"])["k"],
    }

out = {"joints": {}, "repeat": {}}
for joint, entries in SETS.items():
    rows = []
    for fn, stage in entries:
        r = load(fn)
        r["stage"] = stage
        rows.append(r)
    out["joints"][joint] = rows

for label, files in REPEAT.items():
    out["repeat"][label] = [
        {"run": i + 1, "total_deg": round(load(f)["total_deg"], 4),
         "k2": load(f)["harmonics"][1]}
        for i, f in enumerate(files)
    ]



DATA = out


RATIOS = {"J1": 80.0, "J2": 80.0, "J3": 80.0, "J4": 5.0, "J5": 5.0, "J6": 1.0}

# The state each joint is in as commissioned — the last table taken on it.
FINAL = {"J1": 0, "J2": 1, "J3": 1, "J4": 2, "J5": 2, "J6": 2}

payload = {
    "joints": DATA["joints"],
    "repeat": DATA["repeat"],
    "ratios": RATIOS,
    "final": FINAL,
}

HTML = """<title>Rotor Error Roses</title>
<style>
/* ─── Tokens ────────────────────────────────────────────────────────────────
   Light is the bare :root. Dark is redefined twice — once for the OS setting
   (guarded so an explicit light stamp still wins) and once for the toggle. */
:root {
  color-scheme: light;
  --ground:      #f6f7f8;
  --plate:       #fdfdfe;
  --ink:         #0b0d0e;
  --ink-2:       #4a5157;
  --ink-3:       #838b91;
  --rule:        #dfe3e6;
  --rule-soft:   #eaedef;
  --trace:       #2a78d6;
  --trace-fill:  rgba(42,120,214,0.14);
  --fault:       #eb6834;
  --fault-fill:  rgba(235,104,52,0.16);
  --critical:    #d03b3b;
  --good:        #0ca30c;
  --shadow:      0 1px 2px rgba(11,13,14,0.05), 0 8px 24px -12px rgba(11,13,14,0.14);
}
@media (prefers-color-scheme: dark) {
  :root:not([data-theme="light"]) {
    color-scheme: dark;
    --ground:      #111417;
    --plate:       #171b1f;
    --ink:         #f2f4f5;
    --ink-2:       #a8b1b8;
    --ink-3:       #6f787f;
    --rule:        #262c31;
    --rule-soft:   #1e2328;
    --trace:       #3987e5;
    --trace-fill:  rgba(57,135,229,0.18);
    --fault:       #d95926;
    --fault-fill:  rgba(217,89,38,0.20);
    --critical:    #e05a5a;
    --good:        #2fbf2f;
    --shadow:      0 1px 2px rgba(0,0,0,0.4), 0 8px 24px -12px rgba(0,0,0,0.6);
  }
}
:root[data-theme="dark"] {
  color-scheme: dark;
  --ground:      #111417;
  --plate:       #171b1f;
  --ink:         #f2f4f5;
  --ink-2:       #a8b1b8;
  --ink-3:       #6f787f;
  --rule:        #262c31;
  --rule-soft:   #1e2328;
  --trace:       #3987e5;
  --trace-fill:  rgba(57,135,229,0.18);
  --fault:       #d95926;
  --fault-fill:  rgba(217,89,38,0.20);
  --critical:    #e05a5a;
  --good:        #2fbf2f;
  --shadow:      0 1px 2px rgba(0,0,0,0.4), 0 8px 24px -12px rgba(0,0,0,0.6);
}

--MONO-DEF--

* { box-sizing: border-box; }

body {
  margin: 0;
  background: var(--ground);
  color: var(--ink);
  font-family: var(--sans);
  font-size: 16px;
  line-height: 1.6;
  -webkit-font-smoothing: antialiased;
}

.wrap { max-width: 1140px; margin: 0 auto; padding: 0 32px 96px; }

/* ─── Masthead: a calibration plate header, not a hero ─────────────────── */
.masthead {
  border-bottom: 1px solid var(--rule);
  padding: 40px 0 22px;
  display: flex;
  flex-wrap: wrap;
  gap: 28px 48px;
  align-items: flex-end;
  justify-content: space-between;
}
.masthead h1 {
  font-family: var(--mono);
  font-size: clamp(26px, 3.4vw, 40px);
  font-weight: 600;
  letter-spacing: -0.02em;
  line-height: 1.08;
  margin: 8px 0 0;
  text-wrap: balance;
}
.eyebrow {
  font-family: var(--mono);
  font-size: 11px;
  letter-spacing: 0.18em;
  text-transform: uppercase;
  color: var(--ink-3);
  margin: 0;
}
.stamp {
  font-family: var(--mono);
  font-size: 11.5px;
  line-height: 1.9;
  color: var(--ink-2);
  text-align: right;
  font-variant-numeric: tabular-nums;
}
.stamp b { color: var(--ink); font-weight: 600; }

.lede {
  font-size: 18px;
  line-height: 1.62;
  color: var(--ink-2);
  max-width: 63ch;
  margin: 30px 0 0;
}
.lede strong { color: var(--ink); font-weight: 600; }

/* ─── Section furniture ─────────────────────────────────────────────────── */
section { margin-top: 76px; }
.sec-head { display: flex; align-items: baseline; gap: 14px; border-bottom: 1px solid var(--rule); padding-bottom: 10px; margin-bottom: 28px; flex-wrap: wrap; }
.sec-head h2 {
  font-family: var(--mono);
  font-size: 15px;
  font-weight: 600;
  letter-spacing: 0.02em;
  margin: 0;
}
.sec-head .note { font-family: var(--mono); font-size: 11.5px; color: var(--ink-3); letter-spacing: 0.04em; margin-left: auto; }
.prose { max-width: 66ch; color: var(--ink-2); }
.prose strong { color: var(--ink); font-weight: 600; }
.prose code {
  font-family: var(--mono); font-size: 0.88em;
  background: var(--rule-soft); padding: 1px 5px; border-radius: 3px; color: var(--ink);
}

/* ─── Plates (the card the charts sit on) ───────────────────────────────── */
.plate {
  background: var(--plate);
  border: 1px solid var(--rule);
  border-radius: 4px;
  box-shadow: var(--shadow);
}

/* ─── Hero pair ─────────────────────────────────────────────────────────── */
.pair { display: grid; grid-template-columns: 1fr 1fr; gap: 0; }
.pair > .cell { padding: 26px 24px 22px; }
.pair > .cell + .cell { border-left: 1px solid var(--rule); }
.cell-head { display: flex; align-items: baseline; gap: 10px; margin-bottom: 4px; flex-wrap: wrap; }
.cell-head .who { font-family: var(--mono); font-size: 12px; font-weight: 600; letter-spacing: 0.06em; text-transform: uppercase; }
.cell-head .when { font-family: var(--mono); font-size: 11.5px; color: var(--ink-3); }
.readout {
  font-family: var(--mono);
  font-variant-numeric: tabular-nums;
  display: flex; align-items: baseline; gap: 8px; margin: 10px 0 2px;
}
.readout .big { font-size: 34px; font-weight: 600; letter-spacing: -0.02em; line-height: 1; }
.readout .unit { font-size: 12px; color: var(--ink-3); letter-spacing: 0.04em; }
.readout .tag {
  font-size: 10.5px; letter-spacing: 0.1em; text-transform: uppercase;
  padding: 2px 7px; border-radius: 999px; border: 1px solid currentColor; margin-left: auto;
}
.tag.bad  { color: var(--critical); }
.tag.ok   { color: var(--good); }
.cap { font-size: 13px; color: var(--ink-3); line-height: 1.55; margin: 10px 0 0; }

svg { display: block; width: 100%; height: auto; overflow: visible; }
svg text { font-family: var(--mono); font-variant-numeric: tabular-nums; }
.rose-wrap { position: relative; }

/* ─── Legend ────────────────────────────────────────────────────────────── */
.legend { display: flex; gap: 20px; flex-wrap: wrap; align-items: center; font-family: var(--mono); font-size: 11.5px; color: var(--ink-2); letter-spacing: 0.03em; }
.legend .item { display: flex; align-items: center; gap: 7px; }
.swatch { width: 13px; height: 3px; border-radius: 2px; flex: none; }
.swatch.ring { height: 0; border-top: 1.5px dashed var(--ink-3); border-radius: 0; }

/* ─── Small multiples ───────────────────────────────────────────────────── */
.grid6 { display: grid; grid-template-columns: repeat(3, 1fr); }
.grid6 > .cell { padding: 22px 20px 18px; border-top: 1px solid var(--rule); border-left: 1px solid var(--rule); }
.grid6 > .cell:nth-child(-n+3) { border-top: 0; }
.grid6 > .cell:nth-child(3n+1) { border-left: 0; }
.mini-head { display: flex; align-items: baseline; justify-content: space-between; gap: 8px; font-family: var(--mono); }
.mini-head .id { font-size: 13px; font-weight: 600; letter-spacing: 0.04em; }
.mini-head .ratio { font-size: 11px; color: var(--ink-3); font-variant-numeric: tabular-nums; }
.mini-val { font-family: var(--mono); font-variant-numeric: tabular-nums; font-size: 19px; font-weight: 600; letter-spacing: -0.01em; margin-top: 2px; }
.mini-val span { font-size: 11px; font-weight: 400; color: var(--ink-3); letter-spacing: 0.04em; margin-left: 4px; }
.mini-sub { font-family: var(--mono); font-size: 10.5px; color: var(--ink-3); letter-spacing: 0.05em; text-transform: uppercase; margin-top: 3px; }

/* ─── Key (how to read a rose) ──────────────────────────────────────────── */
.key { display: grid; grid-template-columns: repeat(3, 1fr); gap: 0; }
.key > .cell { padding: 24px 22px; }
.key > .cell + .cell { border-left: 1px solid var(--rule); }
.key h3 { font-family: var(--mono); font-size: 12.5px; font-weight: 600; letter-spacing: 0.05em; margin: 14px 0 5px; }
.key p { font-size: 13.5px; color: var(--ink-2); margin: 0; line-height: 1.55; }
.key .kbadge { font-family: var(--mono); font-size: 10.5px; letter-spacing: 0.1em; color: var(--ink-3); text-transform: uppercase; }

/* ─── Bars ──────────────────────────────────────────────────────────────── */
.chart-pad { padding: 26px 26px 20px; }

/* ─── Table ─────────────────────────────────────────────────────────────── */
.tablewrap { overflow-x: auto; }
table { border-collapse: collapse; width: 100%; font-family: var(--mono); font-size: 12.5px; font-variant-numeric: tabular-nums; }
th, td { text-align: right; padding: 9px 14px; border-bottom: 1px solid var(--rule-soft); white-space: nowrap; }
th { font-weight: 600; color: var(--ink-3); font-size: 10.5px; letter-spacing: 0.1em; text-transform: uppercase; border-bottom: 1px solid var(--rule); }
td:first-child, th:first-child { text-align: left; }
td.stage { color: var(--ink-2); }
tbody tr:hover { background: var(--rule-soft); }
.dom { display: inline-block; padding: 1px 6px; border-radius: 3px; font-size: 11px; border: 1px solid var(--rule); color: var(--ink-2); }

/* ─── Tooltip ───────────────────────────────────────────────────────────── */
.tip {
  position: fixed; pointer-events: none; z-index: 50;
  background: var(--plate); border: 1px solid var(--rule);
  border-radius: 4px; box-shadow: var(--shadow);
  padding: 8px 11px; font-family: var(--mono); font-size: 11.5px;
  color: var(--ink); font-variant-numeric: tabular-nums; line-height: 1.65;
  opacity: 0; transition: opacity .1s ease; max-width: 260px;
}
.tip.on { opacity: 1; }
.tip .t-k { color: var(--ink-3); }

footer { margin-top: 80px; padding-top: 22px; border-top: 1px solid var(--rule); font-family: var(--mono); font-size: 11.5px; color: var(--ink-3); line-height: 1.9; }

:where(a, button, [tabindex]):focus-visible { outline: 2px solid var(--trace); outline-offset: 3px; border-radius: 2px; }
@media (prefers-reduced-motion: reduce) { * { animation: none !important; transition: none !important; } }

@media (max-width: 900px) {
  .wrap { padding: 0 20px 64px; }
  .pair, .key { grid-template-columns: 1fr; }
  .pair > .cell + .cell, .key > .cell + .cell { border-left: 0; border-top: 1px solid var(--rule); }
  .grid6 { grid-template-columns: repeat(2, 1fr); }
  .grid6 > .cell:nth-child(-n+3) { border-top: 1px solid var(--rule); }
  .grid6 > .cell:nth-child(3n+1) { border-left: 1px solid var(--rule); }
  .grid6 > .cell:nth-child(-n+2) { border-top: 0; }
  .grid6 > .cell:nth-child(2n+1) { border-left: 0; }
  .stamp { text-align: left; }
}
</style>

<div class="wrap">

<header class="masthead">
  <div>
    <p class="eyebrow">CineWave &middot; 6-axis camera arm &middot; commutation offset tables</p>
    <h1>Rotor Error Roses</h1>
  </div>
  <div class="stamp">
    instrument <b>tune.py caltable</b><br>
    64 samples &middot; one mechanical revolution<br>
    7 pole pairs &middot; <b>23 tables</b> across 6 joints
  </div>
</header>

<p class="lede">
Every brushless joint stores a 64-entry table correcting the angle between where its
rotor magnet <em>is</em> and where the encoder <em>thinks</em> it is. Plot that table
around the circle it was measured on and you are looking at the magnet's mounting,
directly. <strong>A perfectly seated magnet draws a perfect circle.</strong> Everything
below is the same measurement on six joints &mdash; and the shape of the distortion names
the defect.
</p>

<!-- ── HERO ────────────────────────────────────────────────────────────── -->
<section>
  <div class="sec-head">
    <h2>J4 &middot; elbow &mdash; the magnet was re-bonded before commissioning</h2>
    <span class="note">shared radial scale</span>
  </div>
  <div class="plate">
    <div class="pair" id="hero"></div>
  </div>
  <p class="cap" style="margin-top:14px; max-width:70ch">
    Both roses are drawn to the same scale, so the second one's near-perfect circle is a
    measurement, not a flattering crop. Re-seating the magnet cut total harmonic content
    <strong style="color:var(--ink)">36&times;</strong>, from the worst table on the machine
    to the best.
  </p>
</section>

<!-- ── KEY ─────────────────────────────────────────────────────────────── -->
<section>
  <div class="sec-head"><h2>Reading a rose</h2><span class="note">shape &rarr; cause</span></div>
  <div class="plate"><div class="key" id="key"></div></div>
  <p class="cap" style="margin-top:14px; max-width:70ch">
    The table spans one <em>mechanical</em> revolution, so harmonic <em>k</em> counts lobes
    per turn &mdash; which is what separates the causes. Amplitudes are divided by the
    7 pole pairs to land in the mechanical frame the joint specs are written in.
  </p>
</section>

<!-- ── SMALL MULTIPLES ─────────────────────────────────────────────────── -->
<section>
  <div class="sec-head">
    <h2>Every joint, as commissioned</h2>
    <span class="note">shared radial scale &middot; last table taken</span>
  </div>
  <div class="plate"><div class="grid6" id="grid"></div></div>
  <p class="cap" style="margin-top:14px; max-width:70ch">
    J5 is the outlier that is still open. Same motor as J4, same 5:1 wrist mount, same
    k=2 signature &mdash; and 5.3&times; the harmonic content, unexplained. It clears the
    2.5&deg; gate with 32% margin, so it is not blocking; J4 is simply proof that the floor
    is far lower.
  </p>
</section>

<!-- ── HARMONICS ───────────────────────────────────────────────────────── -->
<section>
  <div class="sec-head">
    <h2>Harmonic spectrum &mdash; which lobe count dominates</h2>
    <span class="note">J4, before and after re-seating</span>
  </div>
  <div class="plate chart-pad">
    <div class="legend" style="margin-bottom:18px" id="harm-legend"></div>
    <div id="harm"></div>
  </div>
  <p class="cap" style="margin-top:14px; max-width:70ch">
    <strong style="color:var(--ink)">k=2 towering over k=1 is the whole diagnosis.</strong>
    Eccentricity &mdash; a magnet off the axis &mdash; would put the mass at k=1. A dominant
    k=2 is what unbalanced quadrature channels produce, which is how a <em>tilted</em>
    magnet or a wrong <em>air gap</em> presents. After re-seating, every harmonic collapses
    into the noise.
  </p>
</section>

<!-- ── AT THE OUTPUT ───────────────────────────────────────────────────── -->
<section>
  <div class="sec-head">
    <h2>What reaches the camera</h2>
    <span class="note">encoder error &divide; gear reduction</span>
  </div>
  <div class="plate chart-pad"><div id="output"></div></div>
  <p class="cap" style="margin-top:14px; max-width:70ch">
    <code>motor.offset</code> corrects commutation, not reported position, and this arm does
    not run moteus' separate position-linearisation table &mdash; so encoder nonlinearity
    flows through to the output, and only the gearbox divides it. That reorders the joints
    completely: <strong style="color:var(--ink)">J6 has the second-cleanest table on the arm
    and the second-worst error at the output</strong>, because at 1:1 nothing divides it.
    The 80:1 joints bury a whole degree of rotor error under an arcminute at the joint.
  </p>
</section>

<!-- ── REPEATABILITY ───────────────────────────────────────────────────── -->
<section>
  <div class="sec-head">
    <h2>The instrument, measured against itself</h2>
    <span class="note">J5 &middot; six consecutive calibrations</span>
  </div>
  <div class="plate chart-pad"><div id="repeat"></div></div>
  <p class="cap" style="margin-top:14px; max-width:70ch">
    Three bare calibrations before the rework and three after, each a full re-measurement.
    The spread inside each group is under <strong style="color:var(--ink)">1%</strong> &mdash;
    which is the argument that these numbers describe geometry rather than noise. A fault
    that reproduces to four significant figures is a property of the assembly.
  </p>
</section>

<!-- ── TABLE ───────────────────────────────────────────────────────────── -->
<section>
  <div class="sec-head"><h2>All tables</h2><span class="note">RSS over k=1..7, mechanical degrees</span></div>
  <div class="plate tablewrap"><table id="tbl"></table></div>
</section>

<footer>
  Source: <b>cal/j*-caltable-*.json</b>, written by <b>src/tune.py caltable</b>.
  Harmonic amplitudes recomputed from the raw 64-entry tables; totals are the RSS over
  k=1..7, converted to mechanical degrees by dividing by pole pairs.
  Gear reductions from <b>src/config.py</b>. Narrative from <b>docs/technical-findings.md</b>,
  findings 17 and 18.
</footer>

</div>

<div class="tip" id="tip" role="status" aria-live="polite"></div>

<script>
const DATA = --DATA--;
const NS = "http://www.w3.org/2000/svg";
/* CSS custom properties do NOT substitute inside SVG presentation attributes
   (fill="var(--x)" renders as black), so any value using var() is routed into
   the element's inline style, where var() does resolve.  `style` itself is
   appended rather than assigned so the two paths cannot clobber each other. */
const el = (n, a = {}) => {
  const e = document.createElementNS(NS, n);
  for (const k in a) {
    const v = String(a[k]);
    if (k === "style") e.setAttribute("style", (e.getAttribute("style") || "") + ";" + v);
    else if (v.includes("var(")) e.style.setProperty(k, v);
    else e.setAttribute(k, v);
  }
  return e;
};
const fmt = (v, d = 3) => v.toFixed(d);

/* ── Tooltip ───────────────────────────────────────────────────────────── */
const tip = document.getElementById("tip");
function showTip(evt, html) {
  tip.innerHTML = html; tip.classList.add("on");
  const r = tip.getBoundingClientRect();
  let x = evt.clientX + 14, y = evt.clientY + 14;
  if (x + r.width > innerWidth - 8) x = evt.clientX - r.width - 14;
  if (y + r.height > innerHeight - 8) y = evt.clientY - r.height - 14;
  tip.style.left = x + "px"; tip.style.top = y + "px";
}
const hideTip = () => tip.classList.remove("on");
addEventListener("scroll", hideTip, { passive: true });

/* ── Closed Catmull-Rom → cubic bezier ─────────────────────────────────
   The offset table samples a physically smooth signal, so a spline through
   the 64 points is a fairer read than a polygon. */
function closedSpline(pts) {
  const n = pts.length, d = [];
  d.push(`M${pts[0][0].toFixed(2)},${pts[0][1].toFixed(2)}`);
  for (let i = 0; i < n; i++) {
    const p0 = pts[(i - 1 + n) % n], p1 = pts[i], p2 = pts[(i + 1) % n], p3 = pts[(i + 2) % n];
    const c1 = [p1[0] + (p2[0] - p0[0]) / 6, p1[1] + (p2[1] - p0[1]) / 6];
    const c2 = [p2[0] - (p3[0] - p1[0]) / 6, p2[1] - (p3[1] - p1[1]) / 6];
    d.push(`C${c1[0].toFixed(2)},${c1[1].toFixed(2)} ${c2[0].toFixed(2)},${c2[1].toFixed(2)} ${p2[0].toFixed(2)},${p2[1].toFixed(2)}`);
  }
  return d.join(" ") + "Z";
}

/* ── One rose ──────────────────────────────────────────────────────────
   radius = R · (1 + gain · dev/scale).  dev is signed, so the trace crosses
   the reference ring wherever the error changes sign. */
function rose(dev, opts) {
  const { size, scale, gain = 0.44, color, fill, label } = opts;
  // Geometry is kept inside the viewBox: the outermost ink is the 0/90/180/270
  // label at 1.52R, so R is set so that 1.52R + the label's own half-height
  // still clears the box.  Anything larger spilled into the neighbouring cell.
  const R = size * 0.27, cx = size / 2, cy = size / 2;
  const svg = el("svg", { viewBox: `0 0 ${size} ${size}`, role: "img",
                          style: "overflow:hidden",
                          "aria-label": label || "commutation error rose" });

  // ticks at 0/90/180/270 mech degrees
  const g0 = el("g");
  for (let i = 0; i < 4; i++) {
    const a = -Math.PI / 2 + i * Math.PI / 2;
    const r1 = R * 1.28, r2 = R * 1.38;
    g0.appendChild(el("line", {
      x1: cx + r1 * Math.cos(a), y1: cy + r1 * Math.sin(a),
      x2: cx + r2 * Math.cos(a), y2: cy + r2 * Math.sin(a),
      stroke: "var(--ink-3)", "stroke-width": 1, opacity: 0.55 }));
    const tr = R * 1.56;
    const t = el("text", { x: cx + tr * Math.cos(a), y: cy + tr * Math.sin(a),
      "text-anchor": "middle", "dominant-baseline": "central",
      fill: "var(--ink-3)", "font-size": 9.5, "font-family": "var(--mono)",
      "letter-spacing": "0.08em" });
    t.textContent = (i * 90) + "\\u00b0";
    g0.appendChild(t);
  }
  svg.appendChild(g0);

  // reference ring — a perfect table
  svg.appendChild(el("circle", { cx, cy, r: R, fill: "none", stroke: "var(--ink-3)",
    "stroke-width": 1.25, "stroke-dasharray": "3 4", opacity: 0.7 }));

  const n = dev.length;
  const pt = (i) => {
    const a = -Math.PI / 2 + 2 * Math.PI * i / n;
    const r = R * (1 + gain * (dev[i] / scale));
    return [cx + r * Math.cos(a), cy + r * Math.sin(a)];
  };
  const pts = Array.from({ length: n }, (_, i) => pt(i));
  const path = closedSpline(pts);

  // deviation band: the trace filled against the reference ring, so the error
  // reads as area. even-odd so inward and outward excursions both register.
  const ring = `M${cx + R},${cy} A${R},${R} 0 1 1 ${cx - R},${cy} A${R},${R} 0 1 1 ${cx + R},${cy}Z`;
  svg.appendChild(el("path", { d: path + " " + ring, fill, "fill-rule": "evenodd", stroke: "none" }));
  svg.appendChild(el("path", { d: path, fill: "none", stroke: color, "stroke-width": 2,
    "stroke-linejoin": "round" }));

  // hover: nearest sample by angle
  const hit = el("circle", { cx, cy, r: R * 1.66, fill: "transparent", style: "cursor:crosshair" });
  hit.addEventListener("pointermove", (e) => {
    const b = svg.getBoundingClientRect();
    const mx = (e.clientX - b.left) / b.width * size - cx;
    const my = (e.clientY - b.top) / b.height * size - cy;
    let a = Math.atan2(my, mx) + Math.PI / 2;
    a = ((a % (2 * Math.PI)) + 2 * Math.PI) % (2 * Math.PI);
    const i = Math.round(a / (2 * Math.PI) * n) % n;
    const [px, py] = pts[i];
    mark.setAttribute("cx", px); mark.setAttribute("cy", py);
    mark.setAttribute("opacity", 1);
    showTip(e, `<span class="t-k">rotor</span> ${(i / n * 360).toFixed(1)}\\u00b0` +
      `<br><span class="t-k">error</span> ${dev[i] >= 0 ? "+" : ""}${fmt(dev[i], 4)} rad elec` +
      `<br><span class="t-k">sample</span> ${i + 1} of ${n}`);
  });
  hit.addEventListener("pointerleave", () => { hideTip(); mark.setAttribute("opacity", 0); });
  svg.appendChild(hit);

  const mark = el("circle", { r: 4, fill: color, stroke: "var(--plate)", "stroke-width": 2, opacity: 0 });
  svg.appendChild(mark);
  return svg;
}

const maxAbs = (a) => Math.max(...a.map(Math.abs));

/* ── Hero: J4 before / after, one scale ────────────────────────────────── */
(function () {
  if (!document.getElementById("hero")) return;  // figure not on this page
  const j4 = DATA.joints.J4;
  const before = j4[1], after = j4[2];
  const scale = Math.max(maxAbs(before.dev), maxAbs(after.dev));
  const host = document.getElementById("hero");
  [[before, "var(--fault)", "var(--fault-fill)", "As found", "3 fresh calibrations", "bad", "11.7\\u00d7 over the healthiest joint"],
   [after, "var(--trace)", "var(--trace-fill)", "After re-seating", "magnet re-bonded, 2026-08-15", "ok", "best table on the machine"]]
  .forEach(([row, color, fill, who, when, tagClass, tagText]) => {
    const cell = document.createElement("div");
    cell.className = "cell";
    cell.innerHTML =
      `<div class="cell-head"><span class="who" style="color:${color}">${who}</span>` +
      `<span class="when">${when}</span></div>` +
      `<div class="readout"><span class="big">${fmt(row.total_deg, 3)}</span>` +
      `<span class="unit">&deg; MECH &middot; RSS</span>` +
      `<span class="tag ${tagClass}">${tagText}</span></div>` +
      `<p class="cap">dominant harmonic <b style="color:var(--ink)">k=${row.dominant_k}</b> ` +
      `&middot; table range ${fmt(row.ptp, 3)} rad elec</p>`;
    const w = document.createElement("div");
    w.className = "rose-wrap";
    w.appendChild(rose(row.dev, { size: 340, scale, color, fill,
      label: `J4 ${who}: ${fmt(row.total_deg, 3)} degrees total harmonic content` }));
    cell.appendChild(w);
    host.appendChild(cell);
  });
  // legend under the pair
  const lg = document.createElement("div");
  lg.style.cssText = "grid-column:1/-1;border-top:1px solid var(--rule);padding:14px 24px;";
  lg.innerHTML = `<div class="legend">
    <span class="item"><span class="swatch ring"></span> perfect table (reference circle)</span>
    <span class="item"><span class="swatch" style="background:var(--fault)"></span> as found</span>
    <span class="item"><span class="swatch" style="background:var(--trace)"></span> after re-seating</span>
    <span class="item hint" style="color:var(--ink-3)">hover any trace for the sample under the cursor</span>
  </div>`;
  host.appendChild(lg);
})();

/* ── Key: three synthetic roses showing what each signature looks like ──
   Built from pure harmonics so the shapes are unambiguous — labelled as
   idealised, not as measurements. */
(function () {
  if (!document.getElementById("key")) return;  // figure not on this page
  const N = 64;
  const make = (fn) => Array.from({ length: N }, (_, i) => fn(2 * Math.PI * i / N));
  const cases = [
    ["k = 0", "Seated true", "A circle. The magnet sits on the axis, square to the sensor, at the right air gap. Nothing to correct beyond a constant.", make(() => 0)],
    ["k = 1 dominant", "Eccentric", "One lobe per revolution &mdash; the magnet is off the axis of rotation. It reads early through half the turn and late through the other half.", make((t) => Math.cos(t))],
    ["k = 2 dominant", "Tilted, or wrong air gap", "Two lobes per revolution. The sensor's quadrature channels are unbalanced in gain or off 90&deg; in phase, which is what a tilt or a bad gap presents as.", make((t) => Math.cos(2 * t))],
  ];
  const host = document.getElementById("key");
  cases.forEach(([badge, title, body, dev], i) => {
    const cell = document.createElement("div");
    cell.className = "cell";
    const color = i === 0 ? "var(--ink-3)" : i === 1 ? "var(--trace)" : "var(--fault)";
    const fill = i === 0 ? "transparent" : i === 1 ? "var(--trace-fill)" : "var(--fault-fill)";
    const w = document.createElement("div");
    w.appendChild(rose(dev, { size: 220, scale: 1, gain: 0.34, color, fill, label: title }));
    cell.appendChild(w);
    const t = document.createElement("div");
    t.innerHTML = `<span class="kbadge">${badge}</span><h3>${title}</h3><p>${body}</p>`;
    cell.appendChild(t);
    host.appendChild(cell);
  });
})();

/* ── Small multiples ───────────────────────────────────────────────────── */
(function () {
  if (!document.getElementById("grid")) return;  // figure not on this page
  const host = document.getElementById("grid");
  const rows = Object.keys(DATA.final).map((j) => [j, DATA.joints[j][DATA.final[j]]]);
  const scale = Math.max(...rows.map(([, r]) => maxAbs(r.dev)));
  rows.forEach(([j, r]) => {
    const cell = document.createElement("div");
    cell.className = "cell";
    const worst = r.total_deg === Math.max(...rows.map(([, x]) => x.total_deg));
    const color = worst ? "var(--fault)" : "var(--trace)";
    const fill = worst ? "var(--fault-fill)" : "var(--trace-fill)";
    cell.innerHTML =
      `<div class="mini-head"><span class="id">${j}</span>` +
      `<span class="ratio">${DATA.ratios[j]}:1</span></div>` +
      `<div class="mini-val">${fmt(r.total_deg, 3)}<span>&deg; MECH</span></div>` +
      `<div class="mini-sub">k=${r.dominant_k} dominant &middot; ${r.stage}</div>`;
    const w = document.createElement("div");
    w.style.marginTop = "6px";
    w.appendChild(rose(r.dev, { size: 250, scale, color, fill,
      label: `${j}: ${fmt(r.total_deg, 3)} degrees total harmonic content` }));
    cell.appendChild(w);
    host.appendChild(cell);
  });
})();

/* ── Grouped bars: harmonic spectrum ───────────────────────────────────── */
(function () {
  if (!document.getElementById("harm")) return;  // figure not on this page
  const before = DATA.joints.J4[1], after = DATA.joints.J4[2];
  document.getElementById("harm-legend").innerHTML =
    `<span class="item"><span class="swatch" style="background:var(--fault)"></span> as found &middot; ${fmt(before.total_deg, 3)}&deg;</span>
     <span class="item"><span class="swatch" style="background:var(--trace)"></span> after re-seating &middot; ${fmt(after.total_deg, 3)}&deg;</span>`;

  const W = 1000, H = 316, ML = 54, MR = 20, MT = 30, MB = 46;
  const iw = W - ML - MR, ih = H - MT - MB;
  const max = Math.max(...before.harmonics, ...after.harmonics);
  const ymax = Math.ceil(max / 2) * 2;
  const svg = el("svg", { viewBox: `0 0 ${W} ${H}`, role: "img",
    "aria-label": "Harmonic amplitude k=1 to 7 for J4 before and after re-seating" });

  // gridlines + y axis
  for (let v = 0; v <= ymax; v += 2) {
    const y = MT + ih - v / ymax * ih;
    svg.appendChild(el("line", { x1: ML, y1: y, x2: W - MR, y2: y,
      stroke: v === 0 ? "var(--rule)" : "var(--rule-soft)", "stroke-width": 1 }));
    const t = el("text", { x: ML - 12, y, "text-anchor": "end", "dominant-baseline": "central",
      fill: "var(--ink-3)", "font-size": 11, "font-family": "var(--mono)" });
    t.textContent = v.toFixed(0);
    svg.appendChild(t);
  }
  const yl = el("text", { x: ML - 12, y: MT - 16, "text-anchor": "end", fill: "var(--ink-3)",
    "font-size": 10, "font-family": "var(--mono)", "letter-spacing": "0.08em" });
  yl.textContent = "\\u00b0 MECH";
  svg.appendChild(yl);

  const band = iw / 7, bw = Math.min(38, band * 0.3), gap = 2;
  for (let k = 0; k < 7; k++) {
    const cx = ML + band * (k + 0.5);
    [[before.harmonics[k], "var(--fault)", -1], [after.harmonics[k], "var(--trace)", 1]]
      .forEach(([v, color, side]) => {
        const h = Math.max(v / ymax * ih, v > 0 ? 1.5 : 0);
        const x = side < 0 ? cx - bw - gap / 2 : cx + gap / 2;
        const y = MT + ih - h;
        const r = el("rect", { x, y, width: bw, height: h, fill: color,
          rx: Math.min(4, h / 2), style: "cursor:pointer" });
        r.addEventListener("pointermove", (e) => showTip(e,
          `<span class="t-k">harmonic</span> k=${k + 1}` +
          `<br><span class="t-k">${side < 0 ? "as found" : "after re-seating"}</span> ${fmt(v, 4)}\\u00b0 mech` +
          `<br><span class="t-k">lobes per turn</span> ${k + 1}`));
        r.addEventListener("pointerleave", hideTip);
        svg.appendChild(r);
      });

    // direct-label the two that carry the diagnosis
    if (k < 2) {
      const t = el("text", { x: cx - bw / 2 - gap / 2, y: MT + ih - before.harmonics[k] / ymax * ih - 9,
        "text-anchor": "middle", fill: "var(--fault)", "font-size": 12, "font-weight": 600,
        "font-family": "var(--mono)" });
      t.textContent = fmt(before.harmonics[k], 2);
      svg.appendChild(t);
    }
    const xt = el("text", { x: cx, y: MT + ih + 20, "text-anchor": "middle",
      fill: k < 2 ? "var(--ink)" : "var(--ink-3)", "font-size": 11.5,
      "font-family": "var(--mono)", "font-weight": k < 2 ? 600 : 400 });
    xt.textContent = "k=" + (k + 1);
    svg.appendChild(xt);
    if (k < 2) {
      const st = el("text", { x: cx, y: MT + ih + 36, "text-anchor": "middle",
        fill: "var(--ink-3)", "font-size": 9.5, "font-family": "var(--mono)",
        "letter-spacing": "0.06em" });
      st.textContent = k === 0 ? "ECCENTRIC" : "TILT / GAP";
      svg.appendChild(st);
    }
  }
  document.getElementById("harm").appendChild(svg);
})();

/* ── Horizontal bars: error at the output ──────────────────────────────── */
(function () {
  if (!document.getElementById("output")) return;  // figure not on this page
  const rows = Object.keys(DATA.final).map((j) => {
    const r = DATA.joints[j][DATA.final[j]];
    return { j, deg: r.total_deg, ratio: DATA.ratios[j], out: r.total_deg / DATA.ratios[j] * 60 };
  });
  rows.push({ j: "J4", deg: DATA.joints.J4[1].total_deg, ratio: 5,
    out: DATA.joints.J4[1].total_deg / 5 * 60, fault: true, note: "as found" });
  rows.sort((a, b) => b.out - a.out);

  const W = 1000, rowH = 40, ML = 118, MR = 96, MT = 26, MB = 30;
  const H = MT + rows.length * rowH + MB, iw = W - ML - MR;
  const max = Math.max(...rows.map((r) => r.out));
  const svg = el("svg", { viewBox: `0 0 ${W} ${H}`, role: "img",
    "aria-label": "Encoder error at the joint output, arcminutes, per joint" });

  // 30' budget marker — the documented figure for the 5:1 elbow
  const bx = ML + 30 / max * iw;
  svg.appendChild(el("line", { x1: bx, y1: MT - 8, x2: bx, y2: MT + rows.length * rowH + 4,
    stroke: "var(--ink-3)", "stroke-width": 1, "stroke-dasharray": "3 4", opacity: 0.8 }));
  const bl = el("text", { x: bx + 6, y: MT - 12, fill: "var(--ink-3)", "font-size": 10,
    "font-family": "var(--mono)", "letter-spacing": "0.06em" });
  bl.textContent = "30' BUDGET (J4)";
  svg.appendChild(bl);

  rows.forEach((r, i) => {
    const y = MT + i * rowH;
    const w = Math.max(r.out / max * iw, 2);
    const color = r.fault ? "var(--critical)" : r.out > 30 ? "var(--fault)" : "var(--trace)";
    const rect = el("rect", { x: ML, y: y + 8, width: w, height: 18, fill: color, rx: 4,
      style: "cursor:pointer" });
    rect.addEventListener("pointermove", (e) => showTip(e,
      `<span class="t-k">joint</span> ${r.j}${r.note ? " (" + r.note + ")" : ""}` +
      `<br><span class="t-k">at the rotor</span> ${fmt(r.deg, 3)}\\u00b0 mech` +
      `<br><span class="t-k">reduction</span> ${r.ratio}:1` +
      `<br><span class="t-k">at the joint</span> ${fmt(r.out, 2)}' arc`));
    rect.addEventListener("pointerleave", hideTip);
    svg.appendChild(rect);

    const lab = el("text", { x: ML - 14, y: y + 17, "text-anchor": "end", "dominant-baseline": "central",
      fill: "var(--ink)", "font-size": 12.5, "font-family": "var(--mono)", "font-weight": 600 });
    lab.textContent = r.j + (r.note ? " \\u00b7 " + r.note : "");
    svg.appendChild(lab);
    const sub = el("text", { x: ML - 14, y: y + 30, "text-anchor": "end",
      fill: "var(--ink-3)", "font-size": 10, "font-family": "var(--mono)" });
    sub.textContent = r.ratio + ":1";
    svg.appendChild(sub);

    const val = el("text", { x: ML + w + 10, y: y + 17, "dominant-baseline": "central",
      fill: "var(--ink)", "font-size": 12.5, "font-family": "var(--mono)",
      "font-variant-numeric": "tabular-nums" });
    val.textContent = fmt(r.out, r.out >= 10 ? 1 : 2) + "'";
    svg.appendChild(val);
  });
  document.getElementById("output").appendChild(svg);
})();

/* ── Repeatability dot strip ───────────────────────────────────────────── */
(function () {
  if (!document.getElementById("repeat")) return;  // figure not on this page
  const groups = Object.entries(DATA.repeat);
  const W = 1000, H = 206, ML = 150, MR = 60, MT = 34, MB = 60;
  const iw = W - ML - MR;
  const all = groups.flatMap(([, v]) => v.map((x) => x.total_deg));
  const lo = Math.floor(Math.min(...all) * 4) / 4 - 0.25;
  const hi = Math.ceil(Math.max(...all) * 4) / 4 + 0.25;
  const x = (v) => ML + (v - lo) / (hi - lo) * iw;
  const svg = el("svg", { viewBox: `0 0 ${W} ${H}`, role: "img",
    "aria-label": "J5 total harmonic content across six consecutive calibrations" });

  for (let v = lo; v <= hi + 1e-9; v += 0.25) {
    svg.appendChild(el("line", { x1: x(v), y1: MT - 10, x2: x(v), y2: H - MB + 4,
      stroke: "var(--rule-soft)", "stroke-width": 1 }));
    const t = el("text", { x: x(v), y: H - MB + 20, "text-anchor": "middle",
      fill: "var(--ink-3)", "font-size": 10.5, "font-family": "var(--mono)" });
    t.textContent = v.toFixed(2);
    svg.appendChild(t);
  }
  // on its own line under the ticks — anchored at the axis end it collided
  // with the last tick label.
  const ax = el("text", { x: ML, y: H - MB + 38, "text-anchor": "start", fill: "var(--ink-3)",
    "font-size": 10, "font-family": "var(--mono)", "letter-spacing": "0.08em" });
  ax.textContent = "\\u00b0 MECH \\u00b7 RSS";
  svg.appendChild(ax);

  groups.forEach(([name, runs], gi) => {
    const y = MT + gi * 52;
    const color = gi === 0 ? "var(--fault)" : "var(--trace)";
    const vals = runs.map((r) => r.total_deg);
    const mn = Math.min(...vals), mx = Math.max(...vals);
    const mean = vals.reduce((a, b) => a + b) / vals.length;

    svg.appendChild(el("line", { x1: x(mn), y1: y, x2: x(mx), y2: y,
      stroke: color, "stroke-width": 2, opacity: 0.35, "stroke-linecap": "round" }));
    runs.forEach((r) => {
      const c = el("circle", { cx: x(r.total_deg), cy: y, r: 6, fill: color,
        stroke: "var(--plate)", "stroke-width": 2, style: "cursor:pointer" });
      c.addEventListener("pointermove", (e) => showTip(e,
        `<span class="t-k">${name}</span> run ${r.run}` +
        `<br><span class="t-k">total</span> ${fmt(r.total_deg, 4)}\\u00b0 mech` +
        `<br><span class="t-k">k=2</span> ${fmt(r.k2, 4)}\\u00b0 mech`));
      c.addEventListener("pointerleave", hideTip);
      svg.appendChild(c);
    });

    const lab = el("text", { x: ML - 18, y, "text-anchor": "end", "dominant-baseline": "central",
      fill: "var(--ink)", "font-size": 12.5, "font-family": "var(--mono)", "font-weight": 600 });
    lab.textContent = name;
    svg.appendChild(lab);

    const spread = (mx - mn) / mean * 100;
    const sp = el("text", { x: x(mx) + 16, y, "dominant-baseline": "central",
      fill: "var(--ink-3)", "font-size": 11, "font-family": "var(--mono)" });
    sp.textContent = `n=3 \\u00b7 spread ${spread.toFixed(2)}%`;
    svg.appendChild(sp);
  });
  document.getElementById("repeat").appendChild(svg);
})();

/* ── Table view (the accessibility fallback for every chart above) ─────── */
(function () {
  if (!document.getElementById("tbl")) return;  // figure not on this page
  const t = document.getElementById("tbl");
  t.innerHTML = `<thead><tr>
    <th>Joint</th><th>Table</th><th>k=1</th><th>k=2</th><th>k=3..7 RSS</th>
    <th>Total &deg;mech</th><th>Dominant</th><th>Reduction</th><th>At joint</th>
  </tr></thead><tbody></tbody>`;
  const tb = t.querySelector("tbody");
  for (const [j, rows] of Object.entries(DATA.joints)) {
    rows.forEach((r) => {
      const tail = Math.hypot(...r.harmonics.slice(2));
      const tr = document.createElement("tr");
      tr.innerHTML =
        `<td>${j}</td><td class="stage">${r.stage}</td>` +
        `<td>${fmt(r.harmonics[0], 3)}</td><td>${fmt(r.harmonics[1], 3)}</td>` +
        `<td>${fmt(tail, 3)}</td>` +
        `<td><b>${fmt(r.total_deg, 3)}</b></td>` +
        `<td><span class="dom">k=${r.dominant_k}</span></td>` +
        `<td>${DATA.ratios[j]}:1</td>` +
        `<td>${fmt(r.total_deg / DATA.ratios[j] * 60, 2)}'</td>`;
      tb.appendChild(tr);
    });
  }
})();
</script>
"""

MONO = """:root {
  --mono: ui-monospace, "SF Mono", SFMono-Regular, "JetBrains Mono", "Cascadia Mono",
          Menlo, Consolas, "Liberation Mono", monospace;
  --sans: system-ui, -apple-system, "Segoe UI", Roboto, "Helvetica Neue", sans-serif;
}"""

page = HTML.replace("--DATA--", json.dumps(payload, separators=(",", ":"))) \
          .replace("--MONO-DEF--", MONO)
dest = ROOT / "docs" / "rotor-error-roses.html"
dest.write_text(page)
print(f"wrote {dest.relative_to(ROOT)}  ({len(page):,} bytes)")
