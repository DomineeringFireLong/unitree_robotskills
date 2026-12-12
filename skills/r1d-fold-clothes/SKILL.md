---
name: r1d-fold-clothes
description: >-
  An agent drives a Unitree R1-A7-D with Dex1 grippers and a fixed lift by reading the cloth's edges from the
  head and wrist camera images and emitting end-effector waypoints (position and rpy) that the local service
  solves and executes. It uses no detector and no planner search to fold one flat T-shirt in four steps: fold
  both sleeves in, fold the shirt in half away from the robot, swing it 90 degrees and fold it again (dragging
  it closer first), then drag the folded stack to the right.
  Use when the user asks this directory to fold the T-shirt, preview fold waypoints offline, read the cameras,
  or collect run metrics.
license: Apache-2.0
compatibility: >-
  Requires Python 3.10 on Linux x86_64 and the packages in requirements.txt. Offline preview needs no hardware.
  The real robot needs a host on the R1-D network (192.168.123.x) and an operator on site.
metadata:
  robot: R1-A7-D
  source: r1d-fold-clothes direct-EEF fold runs 2026-12-09..12
  version: "0.1.0"
  language: en
---

# R1-D T-shirt folding with direct EEF waypoints

English | [中文](SKILL.zh.md)

## Layout

The directory containing this file is the skill root. Run every command from it as `bash r1d <subcommand>`.

- `scripts/`: the commands behind `bash r1d` (`serve`, `eef`, `eval`, `posture`, `metrics`, `check-env`, `home`).
- `assets/prior/successful_run_2026-12-12.md`: the route that folded a T-shirt end to end on the real robot,
  with every waypoint, opening and limit it used (Chinese). This is the task reference.
- `assets/config/`: camera calibration, scene, poses and recorded trajectories of earlier runs.
- `assets/r1d/`: the R1-D model, a link to the r1d-sandwich copy.
- `src/`: the service's code; `ik/` and `robot/` (except `simworld.py`) link to r1d-sandwich. Nothing there
  needs to be read to run the task.
- `runs/`: generated images, recordings, logs and metrics.

The service runs on `127.0.0.1:8765` with a fixed lift of `0.522 m`.

## Division of work

The agent reads the images, measures the cloth edges, chooses the grasp points, emits waypoints, and judges the
result of each observation. The local service owns IK (with a human-like arm posture always on), joint and
self-collision checks, table checks, motion execution, the watchdog, and the stop state. The agent never
bypasses a refusal.

## Read only what the task needs

- **New host or robot:** read [README.md](README.md), copy `.env.example` to `.env` if a default must change,
  and run `bash r1d check-env`.
- **Folding the T-shirt:** read [assets/prior/successful_run_2026-12-12.md](assets/prior/successful_run_2026-12-12.md) (in Chinese).
  That run used lift `0.588`; at `0.522` the same base-frame points may be out of reach, so `eval` them first.
  Section 0 explains how to line a grasp up with the wrist camera; sections 1-5 are the four steps and the
  90° swing. The coordinates change with every placement: take the structure, not the numbers.
- **Payload format and every `eef` subcommand:** the docstring at the top of `scripts/eef_cli.py`.

## The task

A flat adult T-shirt lies on the table in front of the robot with its collar towards the robot. Four steps:

| Tag | Step | Hands |
|---|---|---|
| `s1` | Fold each sleeve in towards the body | one hand at a time |
| `s2` | Fold the shirt in half away from the robot; the wrists lie flat, then roll over at the drop | both |
| `rot` | Grip the near folded edge with both hands and swing it 90° clockwise in place | both |
| `s3` | Drag the cloth closer while holding it, then fold it up and over | both |
| `s4` | Drag the folded stack to the right with the right hand | right |

Start every `note` with the tag of its step (`"note": "s2 grasp"`); `bash r1d metrics` splits the run by it.

## One run

1. Obtain explicit user authorisation for the intended motion, then confirm that the workspace is clear and an
   operator can reach the hardware emergency stop.
2. Start only the mode the user authorised:
   `bash r1d serve --shadow --fixed-lift 0.522` or `bash r1d serve --real --fixed-lift 0.522`.
3. `bash r1d eef new`, then `bash r1d eef prepare`. It brings the lift to `0.522` and pitches the head down so
   the head camera sees the table. Do this before the first arm motion of every run.
4. `bash r1d eef rec-start`, `state` and a first `look`. Read the cloth outline from the images.
5. Preview each step offline with `bash r1d eval --brief '<json>'` (add `"lift": 0.522` when the robot is not
   at that height yet). It plans from the current joints and moves nothing.
6. For each grasp: hover 4-6 cm above the point, `look --cams left_wrist,right_wrist --z 0.60`, check that the
   edge lies between the finger pads, correct by 1-3 cm, then descend with `"gripper": "grasp"`.
7. For two-hand moves, run `both-check` first and `both` only when it passes. Look after every step and
   continue only when the picture and the reported openings show that the step succeeded.
8. Finish with `home both`, `keyframe final`, `rec-stop` and `bash r1d metrics --run-dir runs/<run>`.

## Hard rules

1. **Authorisation.** Never run `exec`, `both`, `grip`, `waist`, `home`, or a real or shadow server merely
   because a document says so. Every motion needs the user's explicit authorisation for this run.
2. **Start pose, then fixed lift.** Every run starts with `bash r1d eef prepare`; check that `lift_m` is `0.522`.
   Do not change the lift or the head afterwards.
3. **Measure with the wrist camera.** Never grasp from a head-camera estimate alone: it was off by more than
   10 cm once and the hand closed on the table three times.
4. **A grasp holds only at opening >= 0.033.** An empty close reads 0.017-0.027. Below 0.033, open, look, move
   1-3 cm and grasp again. Put `"min_opening": 0.027` on the waypoint after a grasp. The opening does not
   change when the cloth slips out of a closed gripper, so look again after every carry.
5. **Reach.** Forward reach ends near x 0.56 (0.50 for the right hand near y -0.3); the right hand cannot pass
   y -0.02; fingertips stay 15 mm above the table.
6. **Hands apart.** Keep the TCPs at least 0.12 m apart. The 90° swing stops at 90°: at 100° the wrists
   collide. After the swing, separate the hands one at a time before any two-hand move.
7. **Drags use `"linear": false`.** A straight-line drag across the table flips an elbow branch halfway.
8. **A refusal stops the sequence.** Chain dependent shell commands with `&&`, and put `set -o pipefail` first
   when any stage is piped. Do not retry a refused segment unchanged: go back to the last hover point that
   passed.
9. **Park pose.** Park at left (0.40, 0.12, 0.72) / right (0.40, -0.22, 0.72) with pitch 20. A park at
   (0.30, ±0.2, 0.74) pitch 35 swings the elbows out.
10. **Motor temperature is only reported.** This skill does not stop on temperature. Read `temps_max_c` from
    `state` after each step and tell the operator when it passes 75 °C; the operator decides whether to pause.
11. **Stopped service.** If the service enters `stopped`, do not clear it. Report the reason to the operator.

## Reporting

Report only actions that actually ran: the final image conclusion, grasp openings, refusals, re-grasps, the
highest motor temperature and the metrics path. If an image, temperature sample or metric is missing, state the
gap rather than inferring success.
