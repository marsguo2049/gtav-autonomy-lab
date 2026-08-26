# Changelog

## Unreleased

### Added

- Bounded RGB/metadata, bounding-box/segmentation, LiDAR and full-sensor probes.
- Structured runtime diagnostics for frame, sensor and ZeroMQ stages.
- Optional two-window segmentation/bounding-box and LiDAR preview.
- Fixed start and target coordinates with arrival-radius detection.
- TargetProvider abstractions for fixed, reviewed-random and queued targets.
- Bounded multi-target task execution with timeout, stuck and telemetry checks.
- Per-update JSONL task logs with process, TCP and GTA log diagnostics.
- Signed longitudinal-speed and native manual-controller telemetry.
- Hash-locked one-shot actuator and bounded longitudinal feedback probes.
- A separate attended visual profile with countdown and independent stop.
- Source-level safety tests for throttle, reverse, steering and hard limits.
- Portable Python environment and publication-safe defaults.

### Fixed

- Per-frame RapidJSON allocator growth.
- Accumulation of LiDAR depth points and hit-entity allocations.
- Unrequested occlusion processing.
- Extremely long per-pixel occlusion scans through bounded sampling.
- Matplotlib 3.11 RGBA rendering compatibility and oversized preview canvases.
- Unbounded ZeroMQ waits and lingering sockets in probes/presentation.
- Python client host/port arguments being ignored.
- Alternating missing manual-input frames caused by a redundant per-frame
  script yield.
- Manual vehicles starting with the engine or drivability state unprepared.
- Unconditional use of control 72 as a stop command; at standstill it can
  become reverse drive.

### Validated

- Seeded reviewed-road navigation tasks: `4 / 4` reached.
- Bounded Python → ZeroMQ → DeepGTAV longitudinal feedback: `0.928 m/s` peak
  forward speed, `1.494 m` displacement and `0.0023 m/s` final speed.
- Attended visual longitudinal run: `4.944 m`, `1.901 m/s` peak and
  `0.00 m/s` final speed, with `230 / 230` accepted control calls.

### Not included

- Native GTA pause-map waypoint reading. An experimental binary introduced an
  early startup regression and was rolled back; it is not part of this stable
  publication candidate.
- External steering, route tracking, obstacle response or sensor-driven
  control. The validated external controller is longitudinal only.
