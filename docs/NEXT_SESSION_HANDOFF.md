# Next Session Handoff

> Date: 2026-08-26
> Authority: `publish/gtav-autonomy-lab` is the public Git source authority; `DeepGTAV` is only the local dependency/build tree.

## Start here

Read, in order:

1. Workspace safety instructions, including `AGENTS.md` when present.
2. `docs/LOW_LEVEL_CONTROL_CHECKPOINT.md`.
3. This handoff.
4. `README.md` and `docs/NAVIGATION.md` for the public capability boundary.

In the original research workspace only, additional raw manifests and logs are
retained under `candidates/` and `reports/artifacts/`. They are intentionally
excluded from GitHub; the version-controlled checkpoint contains the outcome,
hashes and timestamps needed to avoid repeating the investigation.

## Current stable state

- GTA5 Legacy is exited.
- TCP 8000 is not listening.
- The GTA directory contains the stable `DeepGTAV.asi`.
- Stable SHA256: `FA5812A0ADF9DDFDA01674DFBDC167EB63646311D7E354B5B867749AB12BE5C4`.
- The final startup-guard steer-bias candidate is archived but not installed.
- Candidate SHA256: `66EC1A2A926950626AB35CD2A8B385827106804BA72B69D8D3B68E378AE98FBC`.
- Do not describe any candidate as the current installed version.

## PROVEN

- GTA5 Legacy + DeepGTAV stable-baseline sensor chain.
- Sensor stability matrix A–E.
- Fixed and reviewed-random target task scheduling and arrival/failure detection, using GTA's built-in driving AI.
- Python → ZeroMQ → DeepGTAV → GTA bounded longitudinal control.
- Signed longitudinal-speed feedback, throttle regulation and independent native stop.
- Timeout, speed, distance, unexpected-reverse and one-shot safety structure in offline tests.

## NOT PROVEN

- External steering of any kind.
- Physical response to `SET_VEHICLE_STEER_BIAS` in this candidate.
- Self-owned 2D target or route tracking.
- Lane following, obstacle avoidance or sensor-driven control.
- Visual end-to-end autonomous driving.

## Final startup and steering result

The final candidate loaded as a module and ScriptHookV launched its registered main function, but DeepGTAV did not establish TCP 8000. The startup logging guard did not resolve the observed startup regression. No control connection or vehicle command was attempted.

Steering validation was not executed because the startup gate failed. This is the final result for this low-level-control session, not an invitation to iterate on another DLL.

## Safety and test result

- Final startup gate: `FAIL_SERVER_NOT_LISTENING`.
- Final steering result: `NOT_RUN_STARTUP_GATE_FAILED`.
- Final safety result: `PASS_NO_COMMAND_NO_MOVEMENT_STABLE_RESTORED`.
- External-control tests: `53 passed, 3 subtests passed`.
- Full pytest: `72 passed, 1 failed, 3 subtests passed`.
- Known unrelated failure: `test_convertBBoxesDeepGTAToYolo` expectation mismatch.
- Do not fix that bbox test as part of this checkpoint.

## Repository state

The bounded-heading source, startup logging guard, offline tests and freeze
documentation are retained in Git. Their presence in the repository does not
mean external steering or the startup fix was runtime-validated. Continue to
treat public `main` as source authority and synchronize into any local
dependency/build tree selectively.

Do not overwrite or delete `Backups`, `candidates` or `reports/artifacts`. Do not blindly copy the whole local `DeepGTAV` tree into the public repository or vice versa.

## Rule for any future work

The next stage is **Multimodal Mission Planning in an Open World**. Prefer new
high-level experiments that consume already proven stable interfaces and GTA's
native driving AI. Do not reopen low-level actuator or DLL startup development
by default.

Reentry into this layer requires all of the following:

1. A newly stated high-level experiment that cannot proceed using the proven stable interfaces.
2. Explicit user authorization to unfreeze low-level control.
3. A new bounded scope, offline evidence and independently hash-locked candidate.
4. A new startup gate before any vehicle command.
5. Stable ASI restoration after the experiment.

## Freeze declaration

**LOW-LEVEL CONTROL DEVELOPMENT IS NOW FROZEN.**

Stop here unless a future high-level task explicitly requires reopening it.
