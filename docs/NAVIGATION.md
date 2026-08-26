# Navigation

The target-task navigation baseline uses GTA's built-in driving AI through
DeepGTAV's existing `GoToLocation` message. A separate bounded external
longitudinal controller has also been validated through Python → ZeroMQ →
DeepGTAV, but it does not steer or follow routes. Sensor outputs remain
observations and ground truth rather than the driving policy.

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

## External-control probe safety lock

`manual_control_probe.py` is currently blocked from live execution. A minimal
standalone ScriptHookV experiment on GTA V Legacy 1.0.3586 proved that external
input can move the vehicle, but also disproved the probe's stop assumption:
control 72 (`INPUT_VEH_BRAKE`) becomes reverse drive when the vehicle is at a
standstill. Sending value `1.0` as an unconditional fail-safe can therefore
accelerate backwards rather than stop.

The preserved run log is
`VPilot/logs/manual_control/actuator_probe_20260825_152414.log`. Do not re-enable
the Python probe until all of the following exist:

1. signed longitudinal-speed telemetry;
2. direction-aware forward/reverse pedal semantics;
3. an independently tested speed/time safety clamp;
4. a single-pulse trial with a per-process trial limit;
5. neutral-on-timeout behavior (both pedal controls released).

This result confirms an actuator path, not a safe closed-loop controller.

A follow-up standalone ScriptHookV probe then validated a direction-safe
forward pulse. It injected only control 71 at `0.50` for `300 ms`, permitted
one accepted trial per GTA process, measured signed longitudinal speed, and
used an independent low-speed clamp rather than control 72. The single trial
reached `0.9328 m/s`, moved `0.2990 m`, and ended at `0.0000 m/s` with result
`clamped_stopped`. Its log is
`VPilot/logs/manual_control/actuator_probe_safe_20260825_162641.log`.

This proves that ScriptHookV can drive the wheels safely under a tightly
bounded diagnostic. It does not yet prove the full Python -> ZeroMQ ->
DeepGTAV command path at the effective input amplitude, so the Python probe
remains safety-locked.

The full Python -> ZeroMQ -> DeepGTAV -> GTA control-71 path has now been
validated under the one-pulse envelope. The best bounded pulse reached
`0.12491 m/s` signed forward speed, moved `0.020687 m`, did not reverse, and
finished at zero speed. This proves command delivery and mechanical response,
but it did not meet the pulse experiment's declared motion threshold.

The original full-path candidate added signed
longitudinal-speed telemetry and moves the single-pulse safety envelope into
DeepGTAV itself: one pulse per scenario, throttle capped at `0.50`, `300 ms`
maximum throttle, `500 ms` maximum coast, early speed/displacement/reverse
limits, and an independent zero-speed/handbrake clamp. Control 72 and steering
are rejected by this diagnostic candidate.

The matching `safe_command_probe.py` sends exactly one non-neutral command and
requires the installed `DeepGTAV.asi` SHA256 to match an explicit command-line
value. The candidate hash is recorded in
`candidates/deepgtav-safe-command-20260825/manifest.json` in the development
workspace. Pulse candidates are diagnostic artifacts and are not a validated
driving baseline.

A separate bounded low-speed feedback candidate is now built offline. It uses
signed longitudinal speed each game frame to approach a fixed `1.00 m/s`
target for at most `3.0 s`, then coasts for at most `0.5 s` before an
independent zero-speed/handbrake clamp. It never injects control 72 or steering,
allows one activation per scenario, and also clamps at `1.50 m/s`, `1.50 m`
displacement or `-0.15 m/s` unexpected reverse speed. Python sends one
hash-locked arm command through `safe_closed_loop_probe.py`; it does not stream
actuation. The candidate passed `30 / 30` targeted offline tests and compiled,
then had one bounded live trial. It ran the feedback loop for `3.00 s`, made
`133 / 133` accepted control-71 calls, moved about `0.99 m`, and stopped at
`0.0039 m/s` without reverse or a hard-limit violation. Its peak signed speed
was `0.624 m/s`, below the predeclared `0.70 m/s` acceptance line. The correct
status is therefore: closed-loop actuation and safe stop proven, target-speed
performance not yet accepted. It must not yet be called validated autonomy.
One identical user-requested repeat produced `0.629 m/s`, `0.992 m` and a
`0.0031 m/s` final speed, confirming the result is repeatable rather than a
one-off message loss.

An offline calibration candidate now retains more accelerator at low speed:
`0.30 + 0.20 * signed_speed_error`, still capped at `0.50`. It keeps the same
target, time, distance, reverse and speed limits. It also exports the native
commanded throttle and controller/clamp state directly, replacing the invalid
legacy vehicle-memory throttle field. The candidate passed `32 / 32` targeted
tests and compiled with GTA deployment disabled. Its single bounded live trial
passed: Python/native peak forward speed was `0.928 / 0.950 m/s`, displacement
was about `1.494 m`, all `150 / 150` native control calls were accepted, and
the final speed was `0.0023 m/s`. Telemetry showed throttle falling from about
`0.492` to `0.315` as speed rose, followed by the independent
`control_window_complete` clamp. There was no reverse or hard-limit violation.

This validates bounded straight-line longitudinal control, not end-to-end
autonomy. Steering, target tracking, obstacle response, and sensor-driven
decisions remain separate milestones.

For an attended visual demonstration, a separate `drivingMode=-2` profile is
built but not treated as a new autonomy milestone. It keeps the same throttle
cap, direction checks, one-run limit, rejection of control 72/steering, and
independent stop. To make motion visible, it uses a `2.0 m/s` target for at
most `5.0 s`, with hard limits at `2.5 m/s` and `8.0 m`. The matching
`visual_closed_loop_demo.py` drains telemetry during a five-second countdown
before it sends one arm command. The `drivingMode=-1` validation envelope is
unchanged.

The one attended run passed. The car moved `4.944 m`, reached `1.901 m/s`
(`6.84 km/h`), reduced commanded throttle from `0.50` to about `0.32`, then
stopped at `0.00 m/s`. Native telemetry recorded `230 / 230` accepted
control-71 calls and a `control_window_complete` clamp, with no reverse,
speed-limit or distance-limit violation. This remains a visual demonstration
of longitudinal control rather than evidence of steering or route autonomy.
After the attended run, GTA was exited and the hash-verified stable
`DeepGTAV.asi` was restored.

## Roadmap

1. Expand and validate the reviewed road-point/route set.
2. Feed map-click coordinates through the queued target provider.
3. Add direction-aware stopping and bounded steering/heading control under the
   now-validated longitudinal safety envelope.
4. RGB/segmentation/LiDAR perception and route/obstacle policy.
5. Vehicle/UAV mission handoff and heterogeneous-agent coordination.

Native reading of GTA's pause-map waypoint is not included. A previous
experimental plugin binary regressed startup before the navigation command was
ever executed, so it was rolled back rather than published as stable code.
