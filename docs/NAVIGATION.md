# Navigation

The current validated controller is GTA's built-in driving AI, invoked through
DeepGTAV's existing `GoToLocation` message. Sensor outputs are observations and
ground truth; they are not yet the policy controlling the vehicle.

## Bounded wandering presentation

From `VPilot`:

```powershell
python .\presentation_Driving.py --max-frames 120 --rate 2
```

Add `--no-preview` for a headless run. Data is not written unless
`--save-data` is supplied.

## Deterministic point-to-point run

Supply all three start coordinates and all three target coordinates together:

```powershell
python .\presentation_Driving.py `
  --start-x -1190.5048 --start-y 251.7492 --start-z 67.5434 `
  --target-x -850 --target-y 160 --target-z 65 `
  --target-speed 15 --target-radius 15 `
  --max-frames 240 --max-runtime-seconds 240 --rate 2
```

The script prints distance-to-target periodically and exits with
`exit_reason=target_reached` after entering the radius. It also has independent
send, receive and overall timeouts.

The tested example started about 353 m from the target and reached the 15 m
radius after 88 messages, while 87 messages contained sensor payloads.

## Bounded target-task runner

`navigation_task.py` separates target selection from task execution. Its
`TargetProvider` contract currently has three implementations:

- `FixedTargetProvider` for one explicit or named coordinate;
- `RandomRoadTargetProvider` for seeded selection from a reviewed point file;
- `QueuedTargetProvider` as the adapter a future map picker or scheduler can
  feed without changing the driving/task logic.

The reviewed list is `VPilot/verified_road_points.json`. It initially contains
only the two road positions involved in the successful 2026-08-24 route. The
runner never generates arbitrary XYZ coordinates.

The one-target minimum validation uses the known start and target by default:

```powershell
python .\navigation_task.py --task-count 1
```

After that passes, exercise continuous target changes with a fixed seed:

```powershell
python .\navigation_task.py `
  --provider verified-random --task-count 4 --random-seed 2049
```

The runner requests RGB plus location/time/speed metadata only. It does not
start Recording or request bounding boxes, segmentation, depth or LiDAR. Every
position update is written to an ignored JSONL file under
`VPilot/logs/navigation/`; periodic events also include GTA/Python process,
TCP and GTA log-file snapshots.

Each task terminates as `reached`, `timeout`, `stuck` or `invalid_telemetry`.
The run also stops on command/receive failure, loss of the GTA process or the
overall deadline. Defaults are a 15 m arrival radius, 240 s per task and a
30 s stationary window after a 20 s grace period. Run `--help` before changing
one threshold at a time.

This runner still delegates steering, throttle, braking and path finding to
GTA's built-in AI through `GoToLocation`. A later sensor-driven controller can
replace that command executor while retaining the same target providers,
task states and result format.

## Roadmap

1. Expand and validate the reviewed road-point/route set.
2. Feed map-click coordinates through the queued target provider.
3. External throttle/brake/steering controller.
4. RGB/segmentation/LiDAR perception and route/obstacle policy.
5. Vehicle/UAV mission handoff and heterogeneous-agent coordination.

Native reading of GTA's pause-map waypoint is not included. A previous
experimental plugin binary regressed startup before the navigation command was
ever executed, so it was rolled back rather than published as stable code.
