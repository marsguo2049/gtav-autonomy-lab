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

## Roadmap

1. Python-side map image and world-coordinate calibration.
2. Click-to-coordinate target selection using stable `GoToLocation`.
3. External throttle/brake/steering controller.
4. RGB/segmentation/LiDAR perception and route/obstacle policy.
5. Vehicle/UAV mission handoff and heterogeneous-agent coordination.

Native reading of GTA's pause-map waypoint is not included. A previous
experimental plugin binary regressed startup before the navigation command was
ever executed, so it was rolled back rather than published as stable code.

