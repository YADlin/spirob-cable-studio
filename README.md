# SpiRob two-cable rig

Software for the 2-cable SpiRob (a soft, spiral robot arm bent by two cables) on the lab rig:
two RMCS-2303 motor drives and an overhead camera, both owned by a Raspberry Pi, and a
workstation that runs everything else.

It does three jobs:

| Job | Command | Guide |
|---|---|---|
| **Move the motors** from a window, watch lengths and encoders | `uv run spirob-lab` (through the Pi), or `uv run spirob-motor` (direct serial bench) | [RUN_A_CAMPAIGN](docs/RUN_A_CAMPAIGN.md), [MOTOR_BENCH](docs/MOTOR_BENCH.md) |
| **Record campaigns**: scripted, simulated, approved pose lists with a photo of each pose | `uv run spirob-lab` | [RUN_A_CAMPAIGN](docs/RUN_A_CAMPAIGN.md) |
| **Fit the MuJoCo model** to recorded campaigns (CMA-ES, GPU) and check it on held-out ones | `uv run spirob-fit` | [FIT](docs/FIT.md) |

## Quick start

```bash
uv sync --all-extras                       # one environment for everything
uv run spirob-lab --demo                   # recorded example: no Pi, no motors
```

For the real rig: [SETUP_PI.md](docs/SETUP_PI.md) once (`rig.local.json`, `spirob-pi deploy`,
`spirob-pi check`), then `uv run spirob-lab` and **Connect**.

## Your inputs: `rig/`

Everything physical about the rig is in `rig/`, tracked in git, and nowhere else.
[INPUTS.md](docs/INPUTS.md) explains each value.

| File | What |
|---|---|
| `rig/actuation.json` | The RMCS-2303 drives: serial port, device IDs, payout direction, speeds |
| `rig/spool.json` | Spool and cable diameters (or a measured mm per revolution) |
| `rig/setup.json` | Which model, where the camera and the robot are, rest lengths and travel limits |
| `rig/model/<version>/` | Robot model XML + meshes, one folder per version (current: `v2_print_20261201`) |
| `rig/calibration/` | Camera calibration, checkerboard, calibration photos |

Every campaign stores a frozen copy of these files, and the Pi refuses to move if its copy of
`actuation.json` / `spool.json` differs from the workstation's.

## Where things are

```
rig/                 the rig inputs (above)
plans/               campaign plans, by date
src/spirob/
  drive/             RMCS-2303 Modbus driver, cable lengths, the spirob-motor bench UI
  camera/            camera service on the Pi, its client, session storage
  pi/                everything that runs on or talks to the Pi; spirob-pi (deploy, check)
  campaign/          campaign plans, runner, storage, recorded moves
  vision/            centre-line and marker tracking, calibration photos
  analysis/          image-vs-model comparison, Lab fits, CMA-ES, model check
  sim/               the MuJoCo model wrapper
  identify/          spirob-fit: live-to-sim identification
  ui/                the Lab window (spirob-lab) and its dialogs
  rig.py, paths.py   the one reader/writer of rig/, and where files live
tests/               drive/, lab/, identify/  (uv run pytest)
demo/                the pilot robot's recorded session, for --demo and the tests
docs/                the guides
```

Not in git: `rig.local.json` (which Pi), `lab.local.json` (this machine's preferences),
and recorded data in `~/SpiRob_Data/` (`runs/`, `fits/`, `fetched/`, `motor_logs/`; override
with `SPIROB_DATA`).

## Rules

- **Safety.** The fitting tool never commands the robot. Only scripted, simulated, approved
  campaigns run on the hardware, within the limits in `rig/setup.json`.
- **Network.** Keep the Pi on the lab network or Tailscale; the camera service listens on the
  Pi's loopback and is reached through SSH.
- **Data** stays out of git. A fit names the campaigns it used; a campaign carries its inputs.

## Tests

```bash
uv run pytest -q
```

Runs without motors, camera or GPU: the motor driver against simulated drives, the 25 scripted
Lab checks (5 are known failures that predate the 2026-12 reorganisation), a simulation of the
Pi deployment, and the fitting pipeline on synthetic campaigns. GitHub Actions runs the same.

## More

| Guide | |
|---|---|
| [docs/INPUTS.md](docs/INPUTS.md) | Every value in `rig/` |
| [docs/SETUP_PI.md](docs/SETUP_PI.md) | Pi setup, deploy, troubleshooting |
| [docs/RUN_A_CAMPAIGN.md](docs/RUN_A_CAMPAIGN.md) | Connect, plan, simulate, approve, run, keep |
| [docs/FIT.md](docs/FIT.md) | Camera calibration, fitting, what is compared |
| [docs/MOTOR_BENCH.md](docs/MOTOR_BENCH.md) | The direct-serial bench UI, jogging, mean/difference control |
| [docs/OPERATING_MANUAL.html](docs/OPERATING_MANUAL.html) | The Lab window in detail (opened from the Lab) |
| [docs/SCIENTIFIC_METHOD.md](docs/SCIENTIFIC_METHOD.md), [docs/READ_THE_CODE.md](docs/READ_THE_CODE.md) | How the comparison works, and where to read the code |
| [CHANGELOG.md](CHANGELOG.md) | History, including the Lab's 0.3–0.9 release notes |

Longer write-ups (fit reports, results) are on Notion under PhD Home / 1. SpiRob Project / Software.
