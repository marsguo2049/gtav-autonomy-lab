# Sensor stability results

## Original failure

Short runs produced RGB, boxes, segmentation and LiDAR, but longer collection
stopped after roughly 90–181 messages. The Python process waited in receive,
the TCP connection could remain established and GTA eventually stopped
responding. Headless/no-write tests reproduced the failure, excluding the
Python GUI and disk output as the primary cause.

## Fixes

- Clear the per-frame RapidJSON allocator after serialization.
- Clear LiDAR depth-point containers after export.
- release dynamically allocated hit-entity records every frame.
- skip occlusion work unless a requested output needs it.
- cap/adapt the expensive pixel sampling used for large-object occlusion.
- add bounded probes, socket timeouts, structured stage logging and clean
  socket shutdown.

## Verified matrix

| Test | Sensors | Recording policy | Result |
|---|---|---|---:|
| A | RGB + location/time | never | 600 / 600 |
| B | bbox + segmentation | continuous | 150 / 150 |
| C | LiDAR only | continuous | 600 / 600 |
| D | all sensors at 2 Hz | continuous | 150 / 150 |
| E | all sensors | toggled every 10 messages | 600 / 600 |

For optimized full-sensor Test D, the maximum receive gap fell from 12.959 s
to 1.202 s, and the maximum measured occlusion stage fell from 12.155 s to
0.266 s.

These results do not establish NVIDIA, display services, Python GUI or ZeroMQ
as root causes. Driver or NVIDIA component changes are not required by this
fix.

