# LeOnardo

LeOnardo is an Isaac Sim extension for operating a bimanual dVRK PSM workcell with two SO-101 leader arms. It provides a dockable control panel, task scene selector, bidirectional leader feedback, per-arm manual degree-of-freedom trims, and training scenes for suturing and peg-transfer practice.

## Why?

Intuitive Surgical's da Vinci robots have become essentially synonymous with surgical robotics. Through the dVRK programme, you can actually get a dVRK, a research version of the full da Vinci experience... except you can't, unless you're a university, and even then, it's getting tricky. I firmly believe that robotically assisted surgery will save millions of lives before this decade is over, and even more in the next, and that's before we hit proper autonomy.

But that can't happen if you're limited to a small stock of available devices.

The dVRK ties you to Intuitive's MTM, their selection of instruments, their logical approach. That's great for testing ideas in surgery on a world class device, but it's not how progress is made. It's also not how accessibility is created - whether it's for some smart high school students who want to play with cool robotic surgery or people who need to explore avenues of accessibility in RAS. LeOnardo opens up the ability to simulate and teleoperate a pair of da Vinci dVRK PSMs with a pair of SO-101 arms. It gives you control of a simulated version of a $2m robot for less than the price of a Whole Foods run. 

The SO-101 wasn't just chosen because it's ubiquitous and well-supported, but because it's kinematically different from the MTM. The MTM is pull-type, the SO-101 is push-to-follow. The minimal chain of the dVRK has 7 DoF, the SO-101 has 6. These are constraints intended to make the user think about how to efficiently teleop with these instruments. It's not supposed to be a surgical trainer or a tool to develop policies for the dVRK. Rather, it's an instrument in its own right that opens up realistic and not-too-clunky teleop to anyone with a dozen servos and some filament.

## What is included

- Isaac Sim extension: `exts/com.chrisvoncsefalvay.leonardo`
- Portable USD/USDA scenes with relative asset references
- Vendored USD assets required by the included scenes
- Default two-leader configuration
- User documentation in `docs/`.

The distributable intentionally does not include development utilities, tests, generated logs, core dumps, or private machine paths.

## Current scope

LeOnardo currently implements bimanual teleoperation around the dVRK PSM large needle driver workflow. The tool-profile selector is present so the UI can grow cleanly, but other dVRK instruments are not implemented yet.

## Requirements

- Isaac Sim 6.0 or newer
- Python packages available to Isaac Sim:
  - `pyyaml`
  - `lerobot` with SO-101 teleoperator support
- Two calibrated SO-101 leader arms connected over serial
- A GPU-capable Isaac Sim workstation

If LeRobot is installed outside Isaac Sim's Python environment, set `LEONARDO_LEROBOT_SRC` to the directory containing the LeRobot Python package before launching Isaac Sim.

## Install

1. Unpack the LeOnardo distributable.
2. Launch Isaac Sim with the LeOnardo extension folder enabled:

   ```bash
   isaac-sim.sh --ext-folder /path/to/LeOnardo/exts --enable com.chrisvoncsefalvay.leonardo
   ```

3. In Isaac Sim, open `Tools > Robotics > LeOnardo`.

For repeated use, add `/path/to/LeOnardo/exts` to Isaac Sim's extension search paths and enable `com.chrisvoncsefalvay.leonardo` from the Extension Manager.

## Configure two SO-101 leaders

Open `configs/so101_dvrk_mapping.yaml` and update:

```yaml
teleoperation:
  left_so101:
    id: left_leader
    port: /dev/ttyACM0
  right_so101:
    id: right_leader
    port: /dev/ttyACM1
```

Use persistent serial device names when available, such as `/dev/serial/by-id/...`, so the left and right leaders do not swap after reboot.

The default controller mode is bimanual. In the LeOnardo pane, leave `Active side` set to `both` to drive both PSMs from two SO-101 leaders.

## Start a session

![LeOnardo pegboard task scene](docs/images/pegboard-workspace.png)

1. Connect and power both SO-101 leaders.
2. Launch Isaac Sim with LeOnardo enabled.
3. Open `Tools > Robotics > LeOnardo`.
4. In `Scene`, choose a task:
   - `Suturing phantom`
   - `Pick and place`
   - `Pegboard transfer`
   - `Hook peg pick/place`
   - `Rubber band stretch`
5. Click `Open Scene`.
6. In `Controller`, confirm the left and right serial ports.
7. Click `Monitor Leader` and move each leader to confirm that input changes are detected.
8. Click `Start Held` for the safest handoff. This holds the current leader pose before driving the PSMs.
9. When ready, use `Start` to connect and drive the active PSM side or sides.

## Manual DOF

![Split left and right manual DOF controls](docs/images/manual-dof-panel.png)

SO-101 leaders do not provide every dVRK PSM degree of freedom directly. LeOnardo exposes independent manual trims for each controller:

- Left controller: tool yaw, base pitch trim, PSM Y shift
- Right controller: tool yaw, base pitch trim, PSM Y shift

Use `Apply Manual` to apply the current values. Use `Reset Manual` to return both controllers to zero trim. Manual values can be saved with `Save Config`.

## Feedback and holding

![Feedback controls for servo holding and guarded alignment](docs/images/feedback-mapper-tool-profile.png)

LeOnardo can send feedback to SO-101 leader servos when the simulator clamps a joint target or when the PSM contacts a workspace boundary. Keep `Limit feedback` enabled for normal operation. `Start Held` is recommended when first connecting because it minimizes sudden leader motion during the transition from monitoring to active teleoperation.

## Task scenes

The included scenes are configured in `configs/so101_dvrk_mapping.yaml` and stored in `scenes/`.

- `Suturing phantom`: needle pickup, handoff, needle throw, pull-through, and knot-tie phase tracking.
- `Pick and place`: movable training blocks.
- `Pegboard transfer`: thick rings placed behind lower fixed pegs.
- `Hook peg pick/place`: slotted cylinder pegs and slightly larger recessed holes.
- `Rubber band stretch`: elastic-band proxy handles and target pegs.

## Safety notes

LeOnardo is a research and simulation tool. Verify all serial-port assignments, leader calibration, workspace limits, and emergency-stop procedures before physical use. Start with low-speed motions and no fragile objects near the leaders.

LeOnardo is intended for research, simulation, and education. No infringement of Intuitive Surgical intellectual property is intended. The project builds on the public da Vinci Research Kit (dVRK) research ecosystem released for academic surgical robotics research (and, of course, LeRobot/LeIsaac). Plz no sue.


## Author

I'm [Chris von Csefalvay](https://chrisvoncsefalvay.com), an AI researcher specialising in post-training, and the author of _[Post-Training: A Practical Guide for AI Engineers and Developers](https://posttraining.guide)_ (No Starch Press, 2026). I also write [Post-Slop](https://postslop.substack.com), a periodic diatribe about AI, and what it's doing for society. You can also find me on [LinkedIn](https://linkedin.com/in/chrisvoncsefalvay) and [X](https://x.com/epichrisis).

## Citation

If you find this useful, please cite it, as well as the papers we owe a debt of gratitude for.

```
@software{voncsefalvay2026leonardo,
  author = {von Csefalvay, Chris},
  title = {LeOnardo: Isaac Sim Teleoperation for Bimanual dVRK PSM Training with Two SO-101 Leaders},
  year = {2026},
  url = {https://github.com/chrisvoncsefalvay/leonardo},
  license = {MIT}
}

@misc{haworth2025suturebotprecisionframework,
  title = {SutureBot: A Precision Framework \& Benchmark For Autonomous End-to-End Suturing},
  author = {Jesse Haworth and Juo-Tung Chen and Nigel Nelson and Ji Woong Kim and Masoud Moghani and Chelsea Finn and Axel Krieger},
  year = {2025},
  eprint = {2510.20965},
  archivePrefix = {arXiv},
  primaryClass = {cs.RO},
  url = {https://arxiv.org/abs/2510.20965}
}

@misc{cadene2026lerobotopensourcelibraryendtoend,
  title = {LeRobot: An Open-Source Library for End-to-End Robot Learning},
  author = {Remi Cadene and Simon Aliberts and Francesco Capuano and Michel Aractingi and Adil Zouitine and Pepijn Kooijmans and Jade Choghari and Martino Russi and Caroline Pascal and Steven Palma and Mustafa Shukor and Jess Moss and Alexander Soare and Dana Aubakirova and Quentin Lhoest and Quentin Gallou{\'e}dec and Thomas Wolf},
  year = {2026},
  eprint = {2602.22818},
  archivePrefix = {arXiv},
  primaryClass = {cs.RO},
  url = {https://arxiv.org/abs/2602.22818}
}

@inproceedings{kazanzides2014opensource,
  author = {Kazanzides, Peter and Chen, Zihan and Deguet, Anton and Fischer, Gregory S. and Taylor, Russell H. and DiMaio, Simon P.},
  title = {An Open-Source Research Kit for the da Vinci Surgical System},
  booktitle = {IEEE International Conference on Robotics and Automation},
  year = {2014},
  address = {Hong Kong, China},
  url = {https://dvrk.readthedocs.io/main/pages/references/publications.html}
}
```

## License

MIT
