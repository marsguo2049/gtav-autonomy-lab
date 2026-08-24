# Setup

## Scope

Use this project only with GTA V Legacy in Story Mode. Do not enter GTA Online
with a modded installation. Keep the Steam launch argument `-nobattleye`.

## Known-good capture configuration

- GTA V Legacy 1.0.3586.0;
- matching ScriptHookV build;
- windowed 1920x1080;
- Windows display scaling 100% while capturing;
- MSAA and TXAA disabled;
- minimal plugins: `DeepGTAV.asi`, `GTAVisionNative.asi`, `dinput8.dll` and
  `ScriptHookV.dll`.

Optional trainers, ScriptHookVDotNet plugins and launcher-bypass plugins should
remain disabled while establishing the stability baseline.

## Python

From the repository root:

```powershell
conda env create -f .\VPilot\environment.yml
conda activate gtav-autonomy-lab
$env:GTAV_INSTALL_DIR = 'D:\path\to\Grand Theft Auto V'
Set-Location .\VPilot
```

`GTAV_INSTALL_DIR` is used only to locate GTA log files for diagnostics.

## Safe test order

Start GTA through Steam/Rockstar Launcher and enter an outdoor Story Mode
scene before connecting a Python client. Run:

```powershell
python .\rgb_metadata_probe.py --samples 10
python .\bbox_segmentation_probe.py --samples 25
python .\lidar_only_probe.py --samples 25
python .\full_sensor_probe.py --samples 25
```

All probes use socket timeouts and `LINGER=0`. Do not reconnect a new ZeroMQ
PAIR client to a server left in a stuck old connection; restart GTA if a client
was forcibly terminated and the server no longer sends normally.

No GTA V, ScriptHookV, game-save or third-party binary files are provided by
this repository.

