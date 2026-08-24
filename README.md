# GTAV Autonomy Lab

A research-oriented GTA V Legacy + DeepGTAV environment for stable RGB,
2D bounding-box, semantic-segmentation and LiDAR streaming, plus bounded
point-to-point navigation experiments.

This repository contains source code and reproducibility documentation only.
It does **not** contain GTA V files, save games, ScriptHookV binaries, generated
datasets or other proprietary assets.

## Status

The current stable baseline provides:

- RGB frames and vehicle/camera ground truth over ZeroMQ;
- 2D bounding boxes and semantic segmentation;
- LiDAR point clouds;
- headless probes with send/receive/overall timeouts;
- optional two-window sensor previews;
- fixed-start, fixed-target navigation with automatic arrival detection;
- reusable fixed/random/queued target providers and bounded task states;
- JSONL task telemetry with arrival, timeout and stationary-vehicle detection;
- bounded test runs with clean ZeroMQ shutdown.

The sensor stability matrix passed in the tested environment:

| Test | Configuration | Result |
|---|---|---:|
| A | RGB + metadata only | 600 / 600 |
| B | Bounding boxes + segmentation | 150 / 150 |
| C | LiDAR only | 600 / 600 |
| D | All sensors, continuous recording | 150 / 150 |
| E | All sensors, recording toggled every 10 messages | 600 / 600 |

A deterministic navigation run reached its target radius after 88 messages,
with sensor data present in 87 messages.

## What “autonomy” means here

The validated point-to-point demo currently uses GTA's built-in driving AI.
The sensors observe the environment and provide training/evaluation ground
truth; they do not yet directly control steering, throttle or braking.

Planned work is to add a Python-side map picker, then external vehicle control,
learned perception and finally heterogeneous vehicle/UAV coordination.

## Repository layout

- `DeepGTAV-PreSIL/` — GTA plugin/server and sensor export paths.
- `GTAVisionExport-DepthExtractor/` — native D3D11 buffer extraction source.
- `VPilot/` — Python client, probes and bounded presentation/navigation script.
- `docs/` — setup, build, stability, navigation and data-safety notes.

## Tested baseline

- GTA V Legacy `1.0.3586.0` in Story Mode;
- matching ScriptHookV `3586.0.889.22`;
- Windows 100% display scaling during capture;
- GTA windowed at `1920x1080` with MSAA/TXAA disabled;
- Python 3.13 environment described in `VPilot/environment.yml`.

The display settings above are capture constraints, not requirements of the
driving policy itself. A mismatched desktop/D3D buffer size can invalidate
sensor extraction even though normal gameplay still works.

## Quick start

1. Read [Setup](docs/SETUP.md) and [Build](docs/BUILD.md).
2. Install GTA V Legacy, matching ScriptHookV and the locally built plugins.
3. Start GTA through Steam/Rockstar Launcher with `-nobattleye` and enter an
   outdoor Story Mode scene. Do not use GTA Online.
4. Create the Python environment:

   ```powershell
   conda env create -f .\VPilot\environment.yml
   conda activate gtav-autonomy-lab
   ```

5. Run a short RGB-only probe from `VPilot`:

   ```powershell
   $env:GTAV_INSTALL_DIR = 'D:\path\to\Grand Theft Auto V'
   python .\rgb_metadata_probe.py --samples 10
   ```

6. After the probes pass, run the bounded presentation:

   ```powershell
   python .\presentation_Driving.py --max-frames 120 --rate 2
   ```

See [Navigation](docs/NAVIGATION.md) for deterministic start/target examples
and the target-task runner. The runner deliberately uses GTA's built-in AI as
its baseline controller; it does not claim sensor-driven steering control.

## Safety and scope

- GTA V Legacy and Story Mode research only.
- Never connect this modded environment to GTA Online.
- Do not redistribute GTA V assets or Rockstar/Take-Two binaries.
- This project is not affiliated with or endorsed by Rockstar Games or
  Take-Two Interactive.
- NVIDIA/driver changes are not part of the validated fix.

## Upstream and license

This work builds on DeepGTAV, DeepGTAV-PreSIL, VPilot and
GTAVisionExport-DepthExtractor. See [Third-party notices](THIRD_PARTY_NOTICES.md)
and preserve the citations requested by the upstream projects.

The derivative source is distributed under GPL-3.0; see [LICENSE](LICENSE).

## 中文简介

本仓库用于 GTA V Legacy 故事模式下的自动驾驶与感知研究，提供稳定的
RGB、目标框、语义分割、LiDAR 和车辆真值数据，以及有超时保护的定点导航
实验。仓库不包含 GTA 游戏文件、生成数据或第三方二进制。当前车辆导航由
GTA 内置驾驶 AI 完成；使用传感器直接控制车辆属于后续开发阶段。
