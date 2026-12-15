# Setting up the Raspberry Pi

The Pi owns the two RMCS-2303 drives and the overhead camera. It runs the session
coordinator (`spirob.pi.actuation`) and the camera service (`spirob.camera.server`) and keeps
each run's raw data. The workstation runs the Lab window and talks to the Pi over SSH.

```
Workstation: spirob-lab  --SSH-->  Pi: spirob.pi.actuation  -> USB-RS485 -> RMCS-2303 x2
                                   Pi: spirob.camera.server -> USB camera
```

The Pi runs a copy of this repository's runtime part (`src/spirob/{pi,camera,drive}` and
`rig/*.json`). `spirob-pi deploy` sends it, so the two never drift apart.

> **Keep the Pi on the lab network or Tailscale.** The camera service listens on the Pi's loopback
> only and is reached through SSH.
>
> **The Lab and `octa serve` cannot run at the same time**: both need the serial port and the
> camera. Stop Octa on the Pi before Connect (Ctrl-C, or `sudo systemctl stop octa`).

## One-time setup

All commands run on the workstation from the repository root.

1. **Install.**
   ```bash
   uv sync --all-extras
   ```
2. **Passwordless SSH to the Pi.** The Lab cannot answer a password prompt.
   ```bash
   ssh-copy-id user@<pi-address>
   ssh user@<pi-address> true        # must return without asking for a password
   ```
3. **Say which Pi.**
   ```bash
   cp rig.local.example.json rig.local.json
   ```
   Edit `rig.local.json` (not tracked; it holds this machine's addresses):

   | Key | Meaning |
   |---|---|
   | `ssh_host` | `user@<pi-address>` |
   | `pi.root` | Folder on the Pi that receives the deployed runtime |
   | `pi.data_root` | Where the Pi keeps each run |
   | `pi.token_file` | Camera token on the Pi (deploy creates it) |
   | `pi.device`, `pi.backend` | Camera: `0` and `v4l2` for `/dev/video0` |
   | `pi.width`, `pi.height`, `pi.fps` | Camera mode; 1280 × 720 is what the calibration is for |
   | `pi.min_fps` | The session stops if the delivered frame rate falls below this (default 15) |
4. **Check the rig inputs** in `rig/` ([INPUTS.md](INPUTS.md)): drive IDs, port, payout
   signs, spool, rest lengths.
5. **Deploy.** Copies the runtime and `rig/actuation.json`, `spool.json`, `setup.json`,
   builds the Pi's Python 3.12 environment with uv from `requirements-pi.txt` (no GUI
   packages) and installs the shared camera token on both machines.
   ```bash
   uv run spirob-pi deploy
   ```
   The first deploy after the 2026-12 reorganisation moves the Pi's old `lab/`,
   `spirob_cable/`, `spirob_experiment/` and `config.json` into `retired_<date>/` (nothing is
   deleted). `rig/actuation.json` and `rig/spool.json` replace that `config.json`.
6. **Check, without opening motors or camera:**
   ```bash
   uv run spirob-pi check
   ```
   The last line is a `"type": "check"` reply with `"host": "pi"`, both axes, and
   `"drive_hash_matches": true`.

## Every session

1. Make sure `octa serve` is not running on the Pi.
2. `uv run spirob-lab`, then **Connect**. The first camera start can take up to a minute.
3. After Disconnect, choose Save or Discard. To copy a kept raw run to the workstation:
   ```bash
   uv run spirob-pi fetch <session-folder-name>      # -> ~/SpiRob_Data/fetched/
   ```

## After changing code or rig/actuation.json / spool.json

Run `uv run spirob-pi deploy` again. It refuses while a camera capture is active and never
touches the run data on the Pi. Until you deploy, Connect stops with "The Pi rig/actuation.json
or rig/spool.json differs from the workstation copy", and the motors stay closed.

## Troubleshooting

| Symptom | Fix |
|---|---|
| Connect hangs or asks for a password in the terminal | Step 2: `ssh-copy-id`, then `ssh user@<pi> true` |
| `rig.local.json describes the retired Windows/WSL laptop host` | Step 3 with the Pi example |
| `... differs from the workstation copy` | `uv run spirob-pi deploy` |
| `Camera launch failed` | `uv run spirob-pi camera-status`; if an idle service is left over, `uv run spirob-pi camera-stop`. Is `octa serve` running? |
| `Motor USB unavailable` | Adapter unplugged, wrong `port` in `rig/actuation.json`, or the Pi user is not in `dialout` |
| `Camera delivery below configured minimum FPS` | Lower `width`/`height` in the `pi` section of `rig.local.json` and deploy again |
| Session stops with `Workstation camera preview is stale` | Network too slow for the preview; prefer Ethernet or lower the resolution |
| Something else | `uv run spirob-pi diagnostics` writes a small zip to ~/Downloads (no images, no credentials) |
