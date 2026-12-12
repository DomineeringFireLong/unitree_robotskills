#!/usr/bin/env python3
"""Offline rehearsal of the fixed T-shirt fold procedure. NOTHING MOVES.

Reads assets/config/fold_tshirt_video.json, walks its steps in order, and plans every `both`
motion with the same r1-ik planner the skill server uses. Prints per-step pass/refusal, the
table clearance and self-collision clearance, and the TCP it would end at. A step that fails
is reported with the planner's own reason; later steps are still tried from the last pose that
was reachable, so one failure does not hide the rest.

    python scripts/fold_rehearse.py                 # start from the joint-space home pose
    python scripts/fold_rehearse.py --from measured # start from the joints the robot reports now
    python scripts/fold_rehearse.py --speed-check   # also report the joint step along each path

Exit code 0 only when every planned step passes.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

SKILL_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SKILL_ROOT / "src"))

from ik.ik_path import Planner, se3, tcp_dict  # noqa: E402

SPEC = SKILL_ROOT / "assets" / "config" / "fold_tshirt_video.json"
SCENE = SKILL_ROOT / "assets" / "config" / "scene_tshirt.json"
HOME_Q = np.array([-0.2, 0.15, 0, 0, 0, 0, 0, -0.2, -0.15, 0, 0, 0, 0, 0], float)


def T_of(pos, rpy_deg):
    r, p, y = [math.radians(v) for v in rpy_deg]
    Rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
    Ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    Rz = np.array([[math.cos(y), -math.sin(y), 0], [math.sin(y), math.cos(y), 0], [0, 0, 1]])
    return se3(np.array(pos, float), Rz @ Ry @ Rx)


def measured_pose():
    """Read-only: current lift, waist and arm joints from the robot."""
    from robot.dds_io import DdsRobotIO

    io = DdsRobotIO(interface="enp4s0")
    q16 = io.measured_q16()
    return float(q16[0]), float(q16[1]), np.array(q16[2:16], float)


def motion_steps(spec):
    """Expand the spec into a flat list of (step_id, kind, body)."""
    out = []
    for st in spec["steps"]:
        if st["kind"] in ("both", "single"):
            out.append((st["id"], st["kind"], st))
        for sub in st.get("then", []):
            if sub.get("kind") in ("both", "single"):
                out.append((st["id"] + "/then", sub["kind"], sub))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--from", dest="start", choices=("home", "measured"), default="home")
    ap.add_argument("--spec", default=str(SPEC))
    ap.add_argument("--scene", default=str(SCENE))
    a = ap.parse_args()

    spec = json.load(open(a.spec))
    scene = json.load(open(a.scene))

    if a.start == "measured":
        lift, waist, q = measured_pose()
        print(f"start: measured lift={lift:.4f} waist={waist:.4f}")
    else:
        lift = float(spec.get("lift_hint", 0.522))
        waist = float(spec.get("waist_hint", 0.0))
        q = HOME_Q.copy()
        print(f"start: home pose at lift={lift:.4f} waist={waist:.4f}")

    p = Planner(lift, waist, scene)
    tcp = p.tcp(q)
    print(f"start TCP: left {[round(v, 3) for v in tcp['left']['pos']]}  right {[round(v, 3) for v in tcp['right']['pos']]}")

    print()
    hdr = f"{'step':28s} {'result':9s} {'tbl mm':>7s} {'clear mm':>9s}  detail"
    print(hdr)
    print("-" * len(hdr))

    failures = []
    for step_id, kind, body in motion_steps(spec):
        if kind == "both":
            tl = T_of(body["left"]["pos"], body["left"]["rpy_deg"])
            tr = T_of(body["right"]["pos"], body["right"]["rpy_deg"])
            r = p.plan_both(q, tl, tr, linear=bool(body.get("linear", True)))
        else:  # single arm: the other arm stays where it is
            r = p.plan(q, body["side"], T_of(body["pos"], body["rpy_deg"]),
                       linear=bool(body.get("linear", True)))
        if r.ok:
            q = np.array(r.path[-1])
            tcp = p.tcp(q)
            detail = (f"-> L {[round(v, 3) for v in tcp['left']['pos']]} "
                      f"R {[round(v, 3) for v in tcp['right']['pos']]}")
            print(f"{step_id:28s} {'PASS':9s} {r.min_table_gap_m * 1e3:7.0f} "
                  f"{(r.min_clearance_m or 0) * 1e3:9.0f}  {detail}")
        else:
            failures.append((step_id, r.reason))
            print(f"{step_id:28s} {'REFUSED':9s} {'':7s} {'':9s}  {r.reason}")

    print()
    if failures:
        print(f"{len(failures)} step(s) refused:")
        for sid, why in failures:
            print(f"  - {sid}: {why}")
        print("\nAdjust the spec (assets/config/fold_tshirt_video.json) before running on the robot.")
        return 1
    print("every planned step passes. Nothing was sent to the robot.")
    print("run-time acceptance (gripper opening vs baseline, cloth moved) still has to be checked on the robot.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
