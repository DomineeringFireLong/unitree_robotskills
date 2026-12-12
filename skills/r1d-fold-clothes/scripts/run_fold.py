#!/usr/bin/env python3
"""Run a fold spec (default assets/config/fold_sleeves.json) on the running skill server, step by step.

    bash r1d serve --real --confirm none --fixed-lift 0.522 --scene assets/config/scene_tshirt.json
    python scripts/run_fold.py                 # execute every step in order
    python scripts/run_fold.py --dry-run       # print the steps, touch nothing

The server plans and safety-checks every waypoint; the first refusal stops the run. After each grasp the
gripper opening is printed and compared with the spec's empty-gripper baseline, so a missed cloth is visible
without watching the robot.
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

SKILL_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SKILL_ROOT / "src"))

from service.client import R1DClient  # noqa: E402

DEFAULT_SPEC = SKILL_ROOT / "assets" / "config" / "fold_sleeves.json"


class RunFailed(RuntimeError):
    pass


def status_line(sid, kind, r):
    keys = ("ok", "executed", "code", "reason", "opening", "duration_s")
    body = {k: r[k] for k in keys if k in r}
    return f"{sid:28s} {kind:6s} {json.dumps(body, ensure_ascii=False)}"


def run_step(c, step, baseline, dry, label, seen):
    """Run one step; label names it in the log when the step carries no id (nested `then` entries)."""
    sid, kind = step.get("id") or label, step["kind"]
    if kind == "home":
        r = {"ok": True, "dry": True} if dry else c.home(step.get("sides", "both"), 0.3)
    elif kind == "grip":
        r = {"ok": True, "dry": True} if dry else c.gripper(step["side"], action=step["action"])
        if r.get("ok"):
            if step["action"] == "close":
                seen.setdefault("closed", {})[step["side"]] = r.get("opening")
            elif step["action"] == "grasp":
                seen.setdefault("grasp", {})[step["side"]] = r.get("opening")
            base = (baseline or {}).get(step["side"])
            need = (step.get("accept") or {}).get("opening_min", {}).get(step["side"])
            opening = r.get("opening")
            if step["action"] == "grasp" and need is not None and opening is not None and opening < float(need):
                raise RunFailed(f"{sid}: {step['side']} gripper opening {opening} < {need} "
                                f"(empty baseline {base}); the cloth was not held")
    elif kind == "both":
        payload_l = {"pos": step["left"]["pos"], "rpy_deg": step["left"]["rpy_deg"]}
        payload_r = {"pos": step["right"]["pos"], "rpy_deg": step["right"]["rpy_deg"]}
        r = {"ok": True, "dry": True} if dry else c.move_both(payload_l, payload_r,
                                                             speed=float(step.get("speed", 0.05)),
                                                             linear=bool(step.get("linear", True)))
    elif kind == "single":
        r = {"ok": True, "dry": True} if dry else c.move(
            step["side"], step["pos"], rpy_deg=step["rpy_deg"], speed=float(step.get("speed", 0.05)),
            linear=bool(step.get("linear", True)), auto_lift=False)
    else:
        raise RunFailed(f"{sid}: unknown step kind {kind!r}")
    print(status_line(sid, kind, r), flush=True)
    if not r.get("ok"):
        raise RunFailed(f"{sid}: {r.get('reason') or r.get('code')}")
    if r.get("stopped"):
        raise RunFailed(f"{sid}: the server latched a stop ({r.get('stopped_reason')})")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--spec", default=str(DEFAULT_SPEC))
    ap.add_argument("--dry-run", action="store_true")
    a = ap.parse_args()

    spec = json.loads(Path(a.spec).read_text())
    baseline = (spec.get("grasp") or {}).get("empty_opening")
    c = R1DClient()
    if not a.dry_run:
        h = c.health()
        print(f"server: mode={h.get('mode')} fixed_lift={h.get('fixed_lift')} lift={c.state().get('lift_m')}",
              flush=True)
        if h.get("mode") != "real":
            print(f"note: mode is {h.get('mode')}, not real", flush=True)
    print(f"spec: {a.spec}  ({len(spec['steps'])} top-level steps)\n", flush=True)

    t0 = time.time()
    try:
        for step in spec["steps"]:
            seen = {}
            run_step(c, step, baseline, a.dry_run, step.get("id") or "?", seen)
            for i, sub in enumerate(step.get("then") or []):
                run_step(c, sub, baseline, a.dry_run, f"{step.get('id') or '?'}.t{i + 1}", seen)

            # accept rules that belong to the whole step (the grasps usually live in `then`)
            accept = step.get("accept") or {}
            if accept.get("records") == "empty_opening" and seen.get("closed"):
                for side, opening in seen["closed"].items():
                    if opening is not None:
                        baseline = dict(baseline or {})
                        baseline[side] = opening
                print(f"{'':28s}        empty baseline now "
                      f"{json.dumps(baseline, ensure_ascii=False)}", flush=True)
            for side, need in (accept.get("opening_min") or {}).items():
                opening = (seen.get("grasp") or {}).get(side)
                if opening is not None and opening < float(need):
                    raise RunFailed(f"{step['id']}: {side} gripper opening {opening} < {need} "
                                    f"(empty baseline {(baseline or {}).get(side)}); the cloth was not held")
    except RunFailed as e:
        print(f"\nSTOPPED: {e}", flush=True)
        print(f"elapsed {time.time() - t0:.0f} s", flush=True)
        return 1
    print(f"\nevery step ran. elapsed {time.time() - t0:.0f} s", flush=True)
    print("check the cameras: cloth position, fold quality", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
