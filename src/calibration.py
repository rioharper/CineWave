"""
calibration.py — measured travel and zero reference for a joint.

    from calibration import for_motor
    entry = for_motor(1)
    position_min, position_max = entry.limits()

Pure Python.  No moteus, no CAN, one JSON file — so config.py, the tests and
the simulator can all read a calibration without a bus attached.  The tool that
*produces* one is travel.py.

WHY THIS FILE EXISTS
    J1-J3 have no hard stop.  Nothing on the machine tells the software where
    the joint is when it powers on, and nothing tells it how far the joint can
    go.  config.py's position_min/position_max for those three are the faithful
    joint-unit conversion of numbers that were placeholders in motor rev and
    have never been checked against the arm (see the note in that file).

    So the travel has to be measured by an operator, and the frame it is
    measured in has to be re-established every power cycle.  Those two are one
    fact, not two, and that is the reason they live in one record here:

        a travel limit is only meaningful relative to a zero, and a zero is
        only useful if you can find the same one again tomorrow.

    Which is what `zero_mark` is for.  It is a free-text description of a
    PHYSICAL feature on the machine — a scribed line, a witness mark, a face
    that goes flush — written by the person who did the survey, for the person
    who has to park the arm six months later.  A calibration without it is a
    set of numbers measured from a pose nobody can find again, and this module
    refuses to hold one.

RELATIVE TO ZERO, ALWAYS
    measured_min and measured_max are in JOINT revolutions relative to the zero
    mark, matching config.py's convention and a commissioned controller's
    units.  measured_min <= 0 <= measured_max is enforced: the mark is inside
    the travel by construction, because the operator drove through the travel
    to place it.

THE FILE IS NOT IN GIT
    cal/ is gitignored — it is this machine's state, not the design.  The
    durable, reviewable record is the JOINT_DEFS block travel.py prints for
    pasting into config.py.  They are allowed to drift, and config.py's
    travel_disagreement() is what says so out loud at startup.
"""

from __future__ import annotations

import json
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Optional

# cal/ next to src/, alongside the tune.py sweeps and the caltable dumps.
DEFAULT_PATH = Path(__file__).resolve().parent.parent / "cal" / "joint-travel.json"

# Written into every file so a future reader knows which shape they have.
FORMAT_VERSION = 1

# How close a limit has to be to count as "the controller is carrying this
# calibration".  servopos is written as a decimal string, so this only has to
# absorb float formatting, not real disagreement.
LIMIT_TOLERANCE = 1e-6


class CalibrationError(RuntimeError):
    """A calibration that cannot be trusted — malformed, or self-inconsistent."""


@dataclass(frozen=True)
class JointTravel:
    """One joint's measured travel, in JOINT rev relative to its zero mark."""

    motor_id: int
    label: str
    zero_mark: str            # the physical feature zero is taken from
    measured_min: float       # joint rev, relative to zero; <= 0
    measured_max: float       # joint rev, relative to zero; >= 0
    margin: float             # joint rev held back from each measured end
    gear_ratio: float         # the reduction the survey was taken through
    surveyed_at: str          # ISO-8601 date, for the record and for `show`
    notes: str = ""
    # What the controller actually reported at the mark after `d rezero 0`.
    # None until the joint has been zeroed once; see zero_residual below.
    zero_residual: Optional[float] = None

    # ── Derived ──────────────────────────────────────────────────────────

    def rotor_turn(self) -> float:
        """One rotor revolution, in JOINT rev.  The grid zero can land on.

        The mj5208's encoder is absolute within one rotor turn and there is
        nothing on the output side, so the controller knows the output angle
        only modulo this.  `d rezero X` therefore cannot put the reported
        position at X — it snaps to the nearest achievable value, which is on a
        lattice of this spacing.

        Measured on J1 2026-08-15: requests of 0.000 and −0.005 both landed on
        −0.0037537, requests of 0.005 and 0.010 both on +0.0087280, and the two
        are **0.0124817 apart against a predicted 1/80 = 0.0125**.  See
        Finding 20.
        """
        return 1.0 / self.gear_ratio if self.gear_ratio else 1.0

    def controller_limits(self) -> tuple[float, float]:
        """limits(), moved into the frame the controller actually ends up in.

        limits() is measured from the MARK.  Zeroing puts the mark at
        `zero_residual` rather than at 0, because that is the nearest thing to
        zero the controller can represent.  Everything that compares against a
        *reported* position — the firmware window, the software clamp, the
        preflight — has to be in the controller's frame or none of them agree
        with each other.

        Before the joint has ever been zeroed there is no residual to apply and
        the mark-relative numbers are the best available; the preflight refuses
        to drive such a joint anyway, so nothing acts on them.
        """
        low, high = self.limits()
        shift = self.zero_residual or 0.0
        return (low + shift, high + shift)

    def limits(self) -> tuple[float, float]:
        """The commandable range: measured travel, pulled in by `margin`.

        The operator marks where the joint *stops* — a structural interference,
        the end of a cable loom, the pose past which the camera hits the
        column.  Commanding right up to that is asking the servo to hold
        position against the obstruction, so the margin is what turns a
        measurement into a limit.

        The margin never eats the zero mark.  If zero sits at (or within a
        margin of) a measured end, that end's margin is reduced instead of
        producing a range the arm's own start pose falls outside of — which
        would have the control loop clamping the target away from where the
        joint is standing, on the first cycle, forever.  margin_applied()
        reports what was actually available, and travel.py prints it.
        """
        return (min(self.measured_min + self.margin, 0.0),
                max(self.measured_max - self.margin, 0.0))

    def margin_applied(self) -> tuple[float, float]:
        """The margin actually available at (negative, positive) end.

        Equal to `margin` unless the zero mark sits too close to that end; see
        limits().
        """
        low, high = self.limits()
        return (low - self.measured_min, self.measured_max - high)

    def span(self) -> float:
        """Commandable travel in joint rev."""
        low, high = self.limits()
        return high - low

    def measured_span(self) -> float:
        return self.measured_max - self.measured_min

    # ── Serialization ────────────────────────────────────────────────────

    def to_dict(self) -> dict:
        return {
            "motor_id": self.motor_id,
            "label": self.label,
            "zero_mark": self.zero_mark,
            "measured_min": self.measured_min,
            "measured_max": self.measured_max,
            "margin": self.margin,
            "gear_ratio": self.gear_ratio,
            "surveyed_at": self.surveyed_at,
            "notes": self.notes,
            "zero_residual": self.zero_residual,
        }

    @classmethod
    def from_dict(cls, raw: dict) -> "JointTravel":
        try:
            entry = cls(
                motor_id=int(raw["motor_id"]),
                label=str(raw.get("label", "")),
                zero_mark=str(raw.get("zero_mark", "")),
                measured_min=float(raw["measured_min"]),
                measured_max=float(raw["measured_max"]),
                margin=float(raw.get("margin", 0.0)),
                gear_ratio=float(raw.get("gear_ratio", 1.0)),
                surveyed_at=str(raw.get("surveyed_at", "")),
                notes=str(raw.get("notes", "")),
                zero_residual=(None if raw.get("zero_residual") is None
                               else float(raw["zero_residual"])),
            )
        except (KeyError, TypeError, ValueError) as exc:
            raise CalibrationError(f"unreadable travel record {raw!r}: {exc}")
        entry.validate()
        return entry

    # ── Validation ───────────────────────────────────────────────────────

    def validate(self) -> None:
        """Raise unless this record can be safely handed to the control loop.

        Every one of these is cheap here and expensive on the machine, and a
        calibration file is hand-editable, so it is checked on load rather than
        only where it is written.
        """
        what = self.label or f"motor {self.motor_id}"
        if self.measured_max <= self.measured_min:
            raise CalibrationError(
                f"{what}: measured travel is empty or inverted "
                f"({self.measured_min:+.5f} .. {self.measured_max:+.5f} rev)")
        if not (self.measured_min <= 0.0 <= self.measured_max):
            raise CalibrationError(
                f"{what}: the zero mark is outside the measured travel "
                f"({self.measured_min:+.5f} .. {self.measured_max:+.5f} rev). "
                "Zero is measured from the mark, so 0.0 has to lie inside it — "
                "re-run the survey.")
        if self.margin < 0.0:
            raise CalibrationError(f"{what}: negative margin {self.margin}")
        if self.span() <= 0.0:
            raise CalibrationError(
                f"{what}: margin {self.margin} rev consumes the whole "
                f"{self.measured_span():.5f} rev of measured travel")
        # The residual is bounded by geometry: zero snaps to the nearest point
        # on a one-rotor-turn lattice, so it can never be more than half a turn
        # from the mark. A record claiming otherwise was not produced by
        # zeroing against this joint (Finding 20).
        if self.zero_residual is not None:
            half_turn = self.rotor_turn() / 2.0
            if abs(self.zero_residual) > half_turn + 1e-9:
                raise CalibrationError(
                    f"{what}: zero_residual {self.zero_residual:+.6f} rev is "
                    f"more than half a rotor turn ({half_turn:.6f}) from the "
                    f"mark. Zero snaps to the nearest achievable point on that "
                    f"lattice, so a larger residual means this record and this "
                    f"joint's gear_ratio ({self.gear_ratio:g}) disagree.")
        if not self.zero_mark.strip():
            raise CalibrationError(
                f"{what}: no zero_mark. A travel limit is measured from a pose, "
                "and without a description of the physical feature that pose is "
                "taken from, nobody can re-establish it. Re-run the survey and "
                "describe the mark.")


# ─── Store ───────────────────────────────────────────────────────────────────
#
# Cached, because config.position_range() is called for every joint on every
# cycle of a 50 Hz loop and must not touch the disk there.  The cache is
# populated on first use and dropped by set_path() / reload(); nothing in the
# running application ever needs it to change underneath it.

_path: Path = DEFAULT_PATH
_cache: Optional[dict[int, JointTravel]] = None


def set_path(path) -> None:
    """Point the store at another file. Tests and `travel.py --file`."""
    global _path, _cache
    _path = Path(path)
    _cache = None


def get_path() -> Path:
    return _path


def reload() -> None:
    """Drop the cache so the next read comes off disk."""
    global _cache
    _cache = None


def all_travel() -> dict[int, JointTravel]:
    """Every calibrated joint, keyed by motor id. Empty if there is no file.

    A missing file is the normal state of an uncalibrated machine and is not an
    error.  A file that exists and cannot be read IS an error, and is raised
    rather than swallowed: silently falling back to config.py's placeholder
    limits because a JSON file had a stray comma is exactly the kind of quiet
    substitution that puts an arm into its own structure.
    """
    global _cache
    if _cache is not None:
        return _cache

    if not _path.exists():
        _cache = {}
        return _cache

    try:
        raw = json.loads(_path.read_text())
    except (OSError, json.JSONDecodeError) as exc:
        raise CalibrationError(f"cannot read {_path}: {exc}")

    if not isinstance(raw, dict) or "joints" not in raw:
        raise CalibrationError(
            f"{_path} is not a travel calibration (no 'joints' key)")

    entries: dict[int, JointTravel] = {}
    for record in raw["joints"]:
        entry = JointTravel.from_dict(record)
        if entry.motor_id in entries:
            raise CalibrationError(
                f"{_path}: two records for motor {entry.motor_id}")
        entries[entry.motor_id] = entry

    _cache = entries
    return _cache


def for_motor(motor_id: int) -> Optional[JointTravel]:
    """This joint's calibration, or None if it has never been surveyed."""
    return all_travel().get(motor_id)


def save(entry: JointTravel, path=None) -> Path:
    """Merge one joint's travel into the file, replacing any previous record.

    Per-joint rather than whole-file because a survey is per-joint: writing J2
    must not disturb J1's record, and an aborted session must not be able to
    delete one.
    """
    entry.validate()
    target = Path(path) if path is not None else _path

    existing: list[dict] = []
    if target.exists():
        # Read through the store so a malformed file is caught before it is
        # overwritten with a merge against garbage.
        previous = all_travel() if target == _path else _load_from(target)
        existing = [e.to_dict() for e in previous.values()
                    if e.motor_id != entry.motor_id]

    records = sorted(existing + [entry.to_dict()], key=lambda r: r["motor_id"])
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(json.dumps(
        {"format": FORMAT_VERSION,
         "note": "Written by src/travel.py. Joint rev, relative to each "
                 "joint's zero mark. See calibration.py.",
         "joints": records}, indent=2) + "\n")

    if target == _path:
        reload()
    return target


def _load_from(path: Path) -> dict[int, JointTravel]:
    """all_travel() against an explicit path, without touching the cache."""
    global _path, _cache
    saved_path, saved_cache = _path, _cache
    try:
        _path, _cache = path, None
        return dict(all_travel())
    finally:
        _path, _cache = saved_path, saved_cache


def use(entries: dict[int, JointTravel]) -> None:
    """Install a calibration set directly, bypassing the file. Tests only."""
    global _cache
    for motor_id, entry in entries.items():
        entry.validate()
        if motor_id != entry.motor_id:
            raise CalibrationError(
                f"keyed under {motor_id} but record says {entry.motor_id}")
    _cache = dict(entries)


def with_margin(entry: JointTravel, margin: float) -> JointTravel:
    """The same survey re-margined. Lets `travel.py show --margin` re-cut a
    calibration without re-driving the joint."""
    revised = replace(entry, margin=margin)
    revised.validate()
    return revised


# ─── Comparing against a live controller ─────────────────────────────────────

def matches_servopos(entry: JointTravel, position_min: Optional[float],
                     position_max: Optional[float]) -> bool:
    """Is this controller carrying this calibration's limits?

    The question it is really answering is "has this axis been zeroed since it
    was last powered up?", and the reasoning is worth stating because it is an
    inference rather than a proof:

      * travel.py zero writes servopos in RAM, never to flash
      * RAM config is lost on a power cycle, reverting to whatever is flashed
      * so servopos carrying the calibrated numbers means somebody ran the zero
        procedure on this power cycle

    It stops being true if the calibrated limits are ever written to flash with
    `conf write`.  Don't — flash should keep the bench window or NaN, and
    docs/motor-commissioning.md §9 says so where an operator will read it.
    """
    if position_min is None or position_max is None:
        return False
    # A record with no residual has never been zeroed, so there is nothing it
    # could be carrying — and saying so here is what makes the preflight tell
    # the operator to run `zero` rather than silently comparing against limits
    # measured in a frame the controller is not in.
    if entry.zero_residual is None:
        return False
    low, high = entry.controller_limits()
    return (abs(position_min - low) <= LIMIT_TOLERANCE
            and abs(position_max - high) <= LIMIT_TOLERANCE)
