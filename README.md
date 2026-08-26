# GTAV Autonomy Lab

A research-oriented GTA V Legacy + DeepGTAV environment for stable RGB,
2D bounding-box, semantic-segmentation and LiDAR streaming, bounded target
tasks, and hash-locked low-speed external-control experiments.

This repository contains source code and reproducibility documentation only.
It does **not** contain GTA V files, save games, ScriptHookV binaries, generated
datasets or other proprietary assets.

## Status

The repository currently provides:

- RGB frames and vehicle/camera ground truth over ZeroMQ;
- 2D bounding boxes and semantic segmentation;
- LiDAR point clouds;
- headless probes with send/receive/overall timeouts;
- optional two-window sensor previews;
- fixed-start, fixed-target navigation with automatic arrival detection;
- reusable fixed/random/queued target providers and bounded task states;
- JSONL task telemetry with arrival, timeout and stationary-vehicle detection;
- signed longitudinal-speed and native controller-state telemetry;
- a bounded straight-line longitudinal feedback controller;
- an offline-built GTA-truth bounded-heading candidate and hash-locked probe;
- bounded test runs with clean ZeroMQ shutdown.

### Validated milestones

| Capability | Controller | Result |
|---|---|---:|
| Deterministic point-to-point navigation | GTA built-in driving AI | target reached after 88 messages |
| Reviewed-road multi-target tasks | GTA built-in driving AI | 4 / 4 reached |
| Bounded longitudinal feedback | External Python → ZeroMQ → DeepGTAV path | PASS |
| Attended low-speed visual run | External longitudinal controller | 4.944 m, stopped at 0.00 m/s |

### Frozen checkpoint

**PROVEN**

- the RGB, bounding-box, segmentation and LiDAR sensor chain;
- bounded mission execution using GTA's native driving AI where applicable;
- external low-speed longitudinal control with signed-speed throttle feedback;
- timeout, speed, distance, reverse and disconnect-safe native stopping.

**NOT PROVEN**

- external steering or self-owned route tracking;
- external autonomous driving;
- RGB/LiDAR/segmentation-driven vehicle control.

**FROZEN**

- DeepGTAV low-level external-control development is frozen at this checkpoint.

**NEXT**

- Multimodal Mission Planning in an Open World;
- reuse the reliable action primitives already established here;
- prefer GTA's native driving AI for vehicle execution;
- do not reopen steering unless a future high-level experiment genuinely
  requires it.

See the [low-level control checkpoint](docs/LOW_LEVEL_CONTROL_CHECKPOINT.md)
and [next-session handoff](docs/NEXT_SESSION_HANDOFF.md) for the exact evidence
and reentry rule.

The sensor stability matrix passed in the tested environment:

| Test | Configuration | Result |
|---|---|---:|
| A | RGB + metadata only | 600 / 600 |
| B | Bounding boxes + segmentation | 150 / 150 |
| C | LiDAR only | 600 / 600 |
| D | All sensors, continuous recording | 150 / 150 |
| E | All sensors, recording toggled every 10 messages | 600 / 600 |

A deterministic navigation run reached its target radius after 88 messages,
with sensor data present in 87 messages. A seeded four-target run selected only
reviewed road points and reached all four targets.

## What “autonomy” means here

There are two distinct validated paths:

1. Point-to-point target tasks use GTA's built-in driving AI for steering,
   throttle, braking and path finding. This validates task dispatch, target
   providers, arrival/failure states and telemetry.
2. A separate hash-locked diagnostic uses Python → ZeroMQ → DeepGTAV to arm a
   native low-speed longitudinal feedback controller. The accepted run reached
   `0.928 m/s`, moved `1.494 m`, reduced throttle as speed rose, and stopped at
   `0.0023 m/s`. An attended visual profile moved `4.944 m`, reached
   `1.901 m/s` (`6.84 km/h`) and stopped at `0.00 m/s`; all `230 / 230`
   native accelerator injections were accepted.

The second path proves bounded external longitudinal control, not end-to-end
autonomy. Steering, route tracking, obstacle response and RGB/LiDAR-driven
decisions are not yet validated. A map picker remains an input adapter rather
than the current priority.

An additional `drivingMode=-3` implementation targets a relative `+20°` heading
change using the GTA forward-vector truth, a `1.0 m/s` longitudinal target and
steering capped at `0.25`. Native time, speed, displacement, reverse and
heading-error limits remain authoritative after the single hash-locked arm
message, and every termination path uses an independent zero-speed, neutral
steering-bias and handbrake clamp.

The first control-59 candidate loaded on an authorized retry, moved forward and
stopped safely, but all 200 steering calls produced zero axis readback and no
material heading response. The stable ASI was restored. The replacement source
uses tick-scoped vehicle steer bias (`+` left, `-` right) while retaining every
other control and safety parameter. It passes offline tests and isolated
`SkipGtaDeploy=true` compilation. The final candidate was temporarily deployed
for a startup-only gate: the ASI mapped and ScriptHookV launched its main
function, but DeepGTAV did not listen on TCP 8000. No probe connected and no
vehicle command was sent. **Steering validation was not executed because the
startup gate failed.** The stable ASI was restored and low-level development
was frozen. The source remaining in this repository is not a runtime-validated
steering implementation.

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
and the target-task runner, plus the external-control safety envelope and
validation results. The repository ships source only; live actuator probes
require a locally built binary whose SHA256 is supplied explicitly.

Run the Python test suite from `VPilot` before building or deploying changes:

```powershell
python -m pytest
```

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
RGB、目标框、语义分割、LiDAR 和车辆真值数据，以及有超时保护的目标任务。
仓库不包含 GTA 游戏文件、生成数据或第三方二进制。定点导航基线仍使用 GTA
内置驾驶 AI；独立的 Python → ZeroMQ → DeepGTAV 低速纵向闭环已经验证，可
自动降低油门并停车。外部转向、路线跟踪、避障和 RGB/LiDAR 感知闭环尚未
验证；由于最终候选未通过启动门，转向验证没有执行。当前 low-level control
已经冻结，下一阶段是复用可靠动作原语的开放世界多模态任务规划。
