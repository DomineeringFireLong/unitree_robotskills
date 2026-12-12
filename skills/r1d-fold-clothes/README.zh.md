# R1-D 叠衣服

[English](README.md) | [中文](README.zh.md)

用 [SKILL.zh.md](SKILL.zh.md) 让能看图的 Agent 操作带 Dex1 夹爪的 Unitree R1-A7-D 叠好一件平铺的 T 恤。
Agent 读取头部和腕部相机、量出衣服的边、写出明确的末端路点，并检查每一步的结果。本机服务负责 IK、碰撞和
桌面检查、运动执行、看门狗和停止状态。

机器人上没有衣物检测器、没有叠衣规划器，也不做位姿搜索。本技能覆盖的是参考桌面上一件平铺的成人 T 恤，
分四步叠好：折袖子、对折、转 90° 再对折、拖到右边。

## 能力

- 从本机服务读取 `head_left`、`left_wrist`、`right_wrist` 图像，图上叠加标定过的 base 系标尺。
- 给单手（`eef exec`）或双手同时（`eef both`）发送明确的 TCP 位置和 `rpy_deg` 路点。
- 升降固定在 `0.522` m，和 R1-D 三明治技能相同。`assets/prior/` 里的路点是在 `0.588` m 下记录的，复用前先用
  `eval` 预演。
- 规划时始终使用拟人手臂姿态，手肘朝下，不会向外甩开。
- 检查关节限位、自碰撞、桌面间隙和每次动作的关节行程。
- 离线规划预演（`eval`）、手臂姿态报告（`posture`）和运行指标统计（`metrics`）。
- 录制机器人三路画面，外加可选的外接 USB 相机（`eef rec-start` / `rec-stop`）。

## 运行要求

- Linux x86_64，Python 3.10，以及 `requirements.txt` 里的包。
- 服务代码在 `src/`。其中三部分和 R1-D 三明治技能共用，以链接的形式指向 `../r1d-sandwich/`，所以那个技能的
  目录必须在：
  - `src/ik/`：IK 和碰撞检查（始终启用拟人手臂姿态）；
  - `src/robot/` 里除 `simworld.py` 以外的所有文件：执行器和机器人读写（手腕俯仰可到官方的 -45°；电机温度
    只报告，不限制动作）；
  - `assets/r1d/`：R1-D 模型（URDF 和网格）。

  改动这些文件会同时影响两个技能。`src/robot/simworld.py`、`src/perception/` 和 `src/service/` 是本技能自己的。
- 真机：一台在 R1-D 网络内的主机、带 Dex1 夹爪和参考相机配置的 Unitree R1-A7-D、每个动作都有用户的明确
  授权、操作员在场，并且硬件急停伸手可及。

`assets/config/` 里的标定文件属于参考机器人和参考摆放。用来检查软件流程够用，但不能代替另一台机器人的标定。

## 安装

在本目录下：

```bash
python3.10 -m venv .venv
.venv/bin/python -m pip install --upgrade pip
.venv/bin/python -m pip install -r requirements.txt
```

## 设置和 `.env`

不需要任何设置。要改默认值时，把 `.env.example` 复制为 `.env` 再修改。shell 环境变量优先于 `.env`。

| 变量 | 用途 |
|---|---|
| `R1D_FOLD_PYTHON` | `bash r1d ...` 用的解释器；默认依次为 shell 里的 `R1D_SANDWICH_PYTHON`、`.venv/bin/python`、`python3` |
| `UNITREE_SDK2_ROOT` | 用一份 `unitree_sdk2_python` 源码代替已安装的包 |
| `R1D_URDF` | 相机模型用的另一个 R1-D URDF；默认 `assets/r1d/r1d.urdf` |
| `SERVER_URL` | 本机服务地址，默认 `http://127.0.0.1:8765` |
| `RUNS_DIR` | 运行输出目录，默认 `<技能根目录>/runs` |

`.env`、运行数据、录像和虚拟环境都不要放进版本库。

## 环境检查

```bash
bash r1d check-env
```

检查代码、模型文件、Python 依赖和 `assets/config/` 里的每个 JSON，不碰机器人。`assets/r1d/SHA256SUMS` 记录
了模型文件的校验值（`cd assets/r1d && sha256sum -c SHA256SUMS`）。

## 离线预演

`eval` 用和服务相同的规划器、从机器人当前关节出发规划候选路点，不会动机器人。它需要一个正在运行的服务来
读取当前状态。`"lift"` 和 `"waist"` 表示按这个升降高度或腰部角度来规划。

```bash
bash r1d eval --brief '{"side": "right", "lift": 0.522, "candidates": {
  "s1_right_sleeve": [{"pos": [0.34, -0.28, 0.67], "rpy_deg": [0, 42, 25], "linear": false},
                      {"pos": [0.332, -0.286, 0.622], "rpy_deg": [0, 42, 25], "linear": false}]}}'
```

`scripts/fold_rehearse.py` 用同样的方式把 `assets/config/fold_tshirt_video.json` 里记录的整套流程走一遍。

## 启动服务

```bash
bash r1d serve --shadow --fixed-lift 0.522   # 读取真机状态、规划并检查，不发布任何动作
bash r1d serve --real   --fixed-lift 0.522   # 会动机器人
```

真机模式启动时要求操作员输入一次 `s`，默认（`--confirm all`）每个动作前还会在服务终端再确认一次。
`--confirm none` 去掉逐个确认，只在操作员守着急停时使用。遥控器上的急停是 L2+B。

## 运行流程

完整步骤、规则和汇报要求见 [SKILL.zh.md](SKILL.zh.md)。简要如下：

```bash
bash r1d eef new && bash r1d eef prepare     # 新建运行目录，升降 0.522，头部看向桌面
bash r1d eef rec-start
bash r1d eef look --cams head_left,left_wrist,right_wrist --z 0.60
# 每一步：eval -> 悬停 -> 腕相机确认 -> 夹取 -> both-check -> both -> 拍照
bash r1d eef home both && bash r1d eef keyframe final && bash r1d eef rec-stop
bash r1d metrics --run-dir runs/<run>
```

跑通那次的全部路点见 [assets/prior/successful_run_2026-12-12.md](assets/prior/successful_run_2026-12-12.md)。

## 安全边界

- 每个动作都需要用户对本次运行的明确授权。
- 服务检查 IK、关节限位、自碰撞和桌面间隙。它不检测人、散落物品，也不知道布是否还夹着：夹爪闭合后，有布
  没布开度读数一样。
- **本技能不会因电机温度停止动作**（操作员的要求）。温度在 `bash r1d eef state` 里以 `temps_max_c` 报告；
  电机自身的故障位仍会触发看门狗。叠衣运行中最高到过 79-81 °C。注意观察，两次运行之间让电机降温。
- 服务进入 `stopped` 时不要远程清除，先由操作员检查机器人。

所有技能共同的要求见仓库 README 的[安全](../../README.zh.md#6-安全)一节。

## 目录结构

```text
r1d-fold-clothes/
├── SKILL.md, SKILL.zh.md          # 给 Agent 的说明
├── README.md, README.zh.md
├── r1d                            # 入口：bash r1d <子命令>
├── requirements.txt, .env.example
├── scripts/
│   ├── eef_cli.py                 # bash r1d eef ...
│   ├── eef_eval.py                # bash r1d eval（离线预演）
│   ├── arm_posture.py             # bash r1d posture（只读）
│   ├── collect_metrics.py         # bash r1d metrics
│   ├── check_environment.py       # bash r1d check-env
│   ├── fold_rehearse.py           # 离线预演记录下来的整套流程
│   ├── run_fold.py                # 在运行中的服务上回放一份叠衣步骤
│   └── serve.sh, _env.sh
├── assets/
│   ├── config/                    # 标定、场景、姿态、记录的轨迹
│   ├── prior/                     # 跑通的那次记录，以及 G1-D 叠衣技能的经验
│   ├── r1d -> ../../r1d-sandwich/assets/r1d   # R1-D 模型，共用
│   └── waypoint_template.json
├── src/                           # 服务；ik/ 和 robot/（simworld.py 除外）链接到 r1d-sandwich
└── runs/                          # 运行时生成，不进版本库
```

## 许可证

Apache-2.0。见仓库的 [LICENSE](../../LICENSE)。
