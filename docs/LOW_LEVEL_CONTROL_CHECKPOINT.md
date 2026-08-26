# Low-Level Vehicle Control Checkpoint

> Date: 2026-08-26
> Scope: GTA5 Legacy + DeepGTAV low-level vehicle control
> Final disposition: startup gate failed, steering validation not executed, stable environment restored

## Final checkpoint

| Field | Result |
|---|---|
| PROVEN | External bounded longitudinal control can move the vehicle, regulate throttle from signed-speed feedback and independently stop it. The safety envelope can clamp on time, speed, distance and reverse conditions. The sensor chain and target-task infrastructure remain usable on the stable baseline. |
| NOT PROVEN | External steering, vehicle-level steer-bias response, self-owned 2D target tracking, route following, obstacle response and sensor-to-control driving are not validated. |
| STARTUP RESULT | **FAIL_SERVER_NOT_LISTENING.** The final candidate was mapped by the ASI loader and ScriptHookV logged `Launching main()`, but TCP 8000 did not listen in 20/20 samples. The current native log contained zero `ScriptMain Started` and zero `Server::Server initialize` entries, and no new DeepGTAV diagnostic session appeared. |
| STEERING RESULT | **NOT RUN. Steering validation was not executed because the startup gate failed.** The earlier control-59 trial moved and stopped safely but changed heading by only `-0.004128°`, so control 59 produced no material steering effect in this validated setup. |
| SAFETY RESULT | **PASS.** No probe connected, no scene was started, no vehicle command was sent and the vehicle did not move during the final gate. GTA was exited and the stable ASI was restored and hash-verified. |
| CURRENT STABLE HASH | `FA5812A0ADF9DDFDA01674DFBDC167EB63646311D7E354B5B867749AB12BE5C4` |
| CANDIDATE HASH | `66EC1A2A926950626AB35CD2A8B385827106804BA72B69D8D3B68E378AE98FBC` |
| TEST RESULTS | External-control related: `53 passed, 3 subtests passed`. Full pytest: `72 passed, 1 failed, 3 subtests passed`. The only failure remains `tests/test_utils/test_BoundingBoxes.py::test_convertBBoxesDeepGTAToYolo`, which is unrelated to low-level control. |
| KNOWN LIMITATIONS | The final startup regression remains unresolved. The logging null-pointer fix removed a real defect but did not restore TCP 8000, so it is not a confirmed root cause. The final candidate is unsigned, archived only and not installed. |

## Proven longitudinal milestone

The calibrated longitudinal feedback run reached approximately `0.928 m/s`, moved approximately `1.494 m`, completed `150/150` native throttle calls and independently stopped at approximately `0.0023 m/s`, without reverse, speed or distance violations.

The attended visible demonstration moved approximately `4.944 m`, peaked at approximately `1.901 m/s`, completed `230/230` throttle calls and stopped at `0.0000 m/s`. The user confirmed seeing the vehicle move and stop.

These results prove a bounded low-speed longitudinal actuator path. They do not prove steering or autonomous driving.

## Final startup evidence

- Candidate hash: `66EC1A2A926950626AB35CD2A8B385827106804BA72B69D8D3B68E378AE98FBC`
- GTA PID during the gate: `42392`
- GTA start: `2026-08-26T19:06:53.9313055+08:00`
- ScriptHook `Launching main()`: `2026-08-26T19:08:00+08:00`
- TCP poll window: `2026-08-26T19:08:37.1175601+08:00` through `2026-08-26T19:08:56.5317332+08:00`
- Application errors observed after start: `0`
- relevant Code Integrity events observed after start: `0`

The original workspace also retains the candidate manifest and raw startup
logs under `candidates/` and `reports/artifacts/`. Those machine-local binaries
and runtime artifacts are intentionally not version-controlled. The result and
hash evidence needed for the GitHub checkpoint are recorded above.

## Stable postcondition

- GTA5 process: not running.
- TCP 8000: not listening.
- Installed `DeepGTAV.asi`: stable baseline, `629248` bytes.
- Installed SHA256: `FA5812A0ADF9DDFDA01674DFBDC167EB63646311D7E354B5B867749AB12BE5C4`.
- No candidate is installed in the GTA directory.
- No further GTA restart is authorized by this checkpoint.

## Freeze declaration

**LOW-LEVEL CONTROL DEVELOPMENT IS NOW FROZEN.**

Do not resume DLL actuator experiments, steering-controller changes, startup probing or candidate deployment unless a new, explicitly scoped high-level experiment demonstrates that reopening this layer is necessary.

The next stage is **Multimodal Mission Planning in an Open World**, reusing
existing reliable action primitives and preferring GTA's native driving AI.
