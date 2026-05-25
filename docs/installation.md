# Installation

LeOnardo is distributed as an Isaac Sim extension package. The extension id is `com.chrisvoncsefalvay.leonardo`.

## Prerequisites

- Isaac Sim 6.0 or newer
- LeRobot with SO-101 leader support
- `pyyaml` available to Isaac Sim Python
- Two SO-101 leaders with known serial ports

## Enable the extension

Launch Isaac Sim with the LeOnardo extension folder:

```bash
isaac-sim.sh --ext-folder /path/to/LeOnardo/exts --enable com.chrisvoncsefalvay.leonardo
```

Then open `Tools > Robotics > LeOnardo`.

## Optional LeRobot source path

If LeRobot is not installed into Isaac Sim's Python environment, point LeOnardo at the LeRobot source tree:

```bash
export LEONARDO_LEROBOT_SRC=/path/to/lerobot/src
```

Launch Isaac Sim from the same shell.
