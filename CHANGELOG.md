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
- Portable Python environment and publication-safe defaults.

### Fixed

- Per-frame RapidJSON allocator growth.
- Accumulation of LiDAR depth points and hit-entity allocations.
- Unrequested occlusion processing.
- Extremely long per-pixel occlusion scans through bounded sampling.
- Matplotlib 3.11 RGBA rendering compatibility and oversized preview canvases.
- Unbounded ZeroMQ waits and lingering sockets in probes/presentation.
- Python client host/port arguments being ignored.

### Not included

- Native GTA pause-map waypoint reading. An experimental binary introduced an
  early startup regression and was rolled back; it is not part of this stable
  publication candidate.
