# R1-D Fold Clothes

[English](README.md) | [中文](README.zh.md)

Use [SKILL.md](SKILL.md) to let an image-capable agent fold one flat T-shirt with a Unitree R1-A7-D and Dex1
grippers. The agent reads the head and wrist cameras, measures the cloth edges, writes explicit end-effector
waypoints, and checks each result. A local service performs IK, collision and table checks, motion execution,
watchdog handling and stop-state management.

There is no cloth detector, no fold planner and no pose search on the robot. The skill covers one flat adult
T-shirt laid out on the reference table, folded in four steps: sleeves in, half fold, a 90° swing and a second
fold, then a drag to the right.

## Capability

- Reads `head_left`, `left_wrist` and `right_wrist` images from the local service, with a calibrated base-frame
  ruler drawn on them.
- Sends direct TCP position and `rpy_deg` waypoints for one hand (`eef exec`) or both at once (`eef both`).
- Keeps the lift fixed at `0.522` m, the same height as the R1-D sandwich skill. The waypoints in
  `assets/prior/` were recorded at `0.588` m; preview them with `eval` before reusing them.
- Plans with a human-like arm posture that is always on, so the elbows stay down instead of swinging out.
- Checks joint limits, self-collision, table clearance and per-motion travel.
- Offline planner preview (`eval`), arm posture report (`posture`) and run-metric collection (`metrics`).
- Records the three robot views plus an optional external USB camera (`eef rec-start` / `rec-stop`).

## Requirements

- Linux x86_64 with Python 3.10 and the packages in `requirements.txt`.
- The service code is in `src/`. Three parts are shared with the R1-D sandwich skill as links into
  `../r1d-sandwich/`, so that skill's directory must be present:
  - `src/ik/`: IK and collision checking (human-like arm posture always on);
  - every file in `src/robot/` except `simworld.py`: the executor and robot I/O (wrist pitch down to the
    official -45°; motor temperature is reported, never a motion limit);
  - `assets/r1d/`: the R1-D model (URDFs and meshes).

  A change there changes both skills. `src/robot/simworld.py`, `src/perception/` and `src/service/` are this
  skill's own.
- On the robot: a host on the R1-D network, a Unitree R1-A7-D with Dex1 grippers and the reference camera
  setup, explicit user authorisation for every motion, an on-site operator and a reachable hardware emergency
  stop.

The calibration files in `assets/config/` belong to the reference robot and placement. They are enough to check
the software path, but they do not replace calibration for another robot.

## Install

From this directory:

```bash
python3.10 -m venv .venv
.venv/bin/python -m pip install --upgrade pip
.venv/bin/python -m pip install -r requirements.txt
```

## Settings and `.env`

No setting is required. To change a default, copy `.env.example` to `.env` and edit it. Shell environment
variables take priority over `.env`.

| Variable | Purpose |
|---|---|
| `R1D_FOLD_PYTHON` | Interpreter for `bash r1d ...`; default `R1D_SANDWICH_PYTHON` from the shell, then `.venv/bin/python`, then `python3` |
| `UNITREE_SDK2_ROOT` | A `unitree_sdk2_python` checkout to use instead of the installed package |
| `R1D_URDF` | Another R1-D URDF for the camera model; default `assets/r1d/r1d.urdf` |
| `SERVER_URL` | Local service URL, default `http://127.0.0.1:8765` |
| `RUNS_DIR` | Run-output directory, default `<skill root>/runs` |

Keep `.env`, run data, recordings and virtual environments out of version control.

## Environment check

```bash
bash r1d check-env
```

It checks the code, the model files, the Python imports and every JSON file in `assets/config/`, without
touching the robot. `assets/r1d/SHA256SUMS` lists the checksums of the model files
(`cd assets/r1d && sha256sum -c SHA256SUMS`).

## Offline preview

`eval` plans candidate waypoint sequences with the same planner the service runs, starting from the robot's
current joints, and moves nothing. It needs a running service to read the current state. `"lift"` and
`"waist"` plan as if the robot were at that height or angle.

```bash
bash r1d eval --brief '{"side": "right", "lift": 0.522, "candidates": {
  "s1_right_sleeve": [{"pos": [0.34, -0.28, 0.67], "rpy_deg": [0, 42, 25], "linear": false},
                      {"pos": [0.332, -0.286, 0.622], "rpy_deg": [0, 42, 25], "linear": false}]}}'
```

`scripts/fold_rehearse.py` walks the whole recorded procedure in `assets/config/fold_tshirt_video.json` the same
way.

## Start the service

```bash
bash r1d serve --shadow --fixed-lift 0.522   # reads the real robot's state, plans and checks; publishes no motion
bash r1d serve --real   --fixed-lift 0.522   # moves the robot
```

Real mode asks the operator to type `s` once at start, and by default (`--confirm all`) again at the server
terminal before every motion.
`--confirm none` removes that prompt; use it only with an operator at the emergency stop. The emergency stop on
the remote is L2+B.

## Run workflow

The full procedure, rules and reporting are in [SKILL.md](SKILL.md). In short:

```bash
bash r1d eef new && bash r1d eef prepare     # run directory, lift 0.522, head looking at the table
bash r1d eef rec-start
bash r1d eef look --cams head_left,left_wrist,right_wrist --z 0.60
# per step: eval -> hover -> wrist look -> grasp -> both-check -> both -> look
bash r1d eef home both && bash r1d eef keyframe final && bash r1d eef rec-stop
bash r1d metrics --run-dir runs/<run>
```

The waypoints of the verified run are in
[assets/prior/successful_run_2026-12-12.md](assets/prior/successful_run_2026-12-12.md) (Chinese).

## Safety boundary

- Every motion needs the user's explicit authorisation for that run.
- The service checks IK, joint limits, self-collision and table clearance. It does not detect people, loose
  objects or whether the cloth is still held: a closed gripper reads the same opening with or without cloth.
- **Motor temperature does not stop motion in this skill** (the operator's choice). It is reported in
  `bash r1d eef state` as `temps_max_c`; the motors' own fault bits still trip the watchdog. Fold runs have
  reached 79-81 °C. Watch it and let the motors cool between runs.
- If the service enters `stopped`, do not clear it remotely; the operator checks the robot first.

The requirements shared by every skill are in the [Safety](../../README.md#6-safety) section of the repository
README.

## Layout

```text
r1d-fold-clothes/
├── SKILL.md, SKILL.zh.md          # agent instructions
├── README.md, README.zh.md
├── r1d                            # entry point: bash r1d <subcommand>
├── requirements.txt, .env.example
├── scripts/
│   ├── eef_cli.py                 # bash r1d eef ...
│   ├── eef_eval.py                # bash r1d eval (offline preview)
│   ├── arm_posture.py             # bash r1d posture (read-only)
│   ├── collect_metrics.py         # bash r1d metrics
│   ├── check_environment.py       # bash r1d check-env
│   ├── fold_rehearse.py           # offline rehearsal of the recorded procedure
│   ├── run_fold.py                # replays a fold spec on the running service
│   └── serve.sh, _env.sh
├── assets/
│   ├── config/                    # calibration, scene, poses, recorded trajectories
│   ├── prior/                     # the verified run and notes from the G1-D fold skill (in Chinese)
│   ├── r1d -> ../../r1d-sandwich/assets/r1d   # R1-D model, shared
│   └── waypoint_template.json
├── src/                           # service; ik/ and robot/ (except simworld.py) link to r1d-sandwich
└── runs/                          # generated; not in version control
```

## License

Apache-2.0. See the repository [LICENSE](../../LICENSE).
