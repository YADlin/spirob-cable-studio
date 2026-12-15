# The rig inputs

Everything physical about the rig lives in **`rig/`**, tracked in git. Nothing else holds a
copy that matters: the Lab, the motor bench UI, the Pi, every campaign record and the fit
all read these files through one module, `src/spirob/rig.py`.

| You change… | Edit | Then |
|---|---|---|
| Motor drives (port, IDs, direction, speeds) | `rig/actuation.json` | `spirob-pi deploy` |
| Spool or cable diameter | `rig/spool.json` | `spirob-pi deploy` |
| Robot or camera position, rest lengths, limits | `rig/setup.json` | nothing (the Lab reads it at start) |
| The robot model | a new folder in `rig/model/`, then `robot.model` in `rig/setup.json` | `spirob-pi check` |

Commit the change with a sentence saying why (for example "re-wound spool 2, measured 27.3 mm").
Git then shows when each value changed, and every campaign records the values it ran with.

## 1. The actuation unit: `rig/actuation.json`

Two RMCS-2303 drives, one per cable, on one USB–RS-485 adapter (Modbus RTU).

| Key | Meaning |
|---|---|
| `active_axes` | 1 or 2 cables |
| `port` | The adapter on the Pi. Use the stable `/dev/serial/by-id/…` path, not `/dev/ttyUSB0`. |
| `device_id` | The drive's Modbus address (1–247). The two must differ. The software never re-addresses a drive. |
| `payout_sign` | `+1` or `−1`: which encoder direction pays cable **out**. Check with a small jog after any rewiring. |
| `speed_mm_s`, `jog_speed_mm_s` | Default move and jog speeds. `null` jog speed means "same as move speed". |
| `acceleration_raw` | Drive acceleration register value |

## 2. The spool: `rig/spool.json`

Turns motor revolutions into cable length:

  mm per revolution = π × (spool diameter + cable diameter)   with `diameter_basis: "core"`
  mm per revolution = π × spool diameter                      with `diameter_basis: "effective"`

| Key | Meaning |
|---|---|
| `spool_diameter_mm` | Spool core diameter |
| `cable_diameter_mm` | Cable diameter, added once for a bare-core spool |
| `diameter_basis` | `"core"`: diameter of the bare core, cable added once. `"effective"`: diameter already measured at the cable centre line. |
| `calibrated_mm_per_rev` | A measured value. When set, it overrides the two diameters. |

## 3. Where the robot and the camera are: `rig/setup.json`

| Section | Key | Meaning |
|---|---|---|
| `robot` | `model` | The model XML, relative to `rig/` |
| | `table` | Height of the bending plane above the breadboard, and tolerances the model check uses |
| `camera` | `calibration` | Lens and camera-pose calibration (`spirob-fit calibrate` writes it) |
| | `centreline_start_px` | Top end of the black strip in the image, where centre-line tracking starts |
| | `roi_polygon_px`, `root_seed_px` | Image region searched for the robot, and the root point |
| | `image_to_model` | The 2-D image-to-model alignment (scale, offset, rotation, cable mapping and signs) |
| | `lab_fit` | The Lab's comparison parameters for this model |
| `motion` | `rest_lengths_mm` | Cable length of each cable at rest, the reference all moves are measured from |
| | `absolute_bounds_mm` | Hard length window per cable. After the rest length is declared, targets outside it are refused and a measured drift outside it stops the motors |
| | `setup_travel_mm` | Before the rest length is declared: how far each cable may jog either way from where it was at Connect |
| | `difference_mm` | Largest allowed \|L1 − L2\| between the two cables |
| | `max_speed_mm_s` | Cable speed ceiling for the Lab, the Pi and the motor bench (30 mm/s). The code adds hard caps of 50 mm/s and 3600 base-motor RPM |
| | `travel_mm` | Derived, not a setting: the largest distance from a rest length to its bound. The Lab recomputes it |

Octa keeps its own copy of these values in its robot card (`~/robot.yaml` on the Pi):
`travel_limit_m` = `setup_travel_mm`, `max_cable_speed_m_s` = `max_speed_mm_s`, and
`spool_radius_m` = (spool + cable diameter) / 2. Change both when you change one.

The Lab's **Motion settings** dialog and **Apply alignment** write `motion` and
`camera.image_to_model` here. Your own preferences (theme, analysis mode) stay in
`lab.local.json`, which is not tracked.

## 4. The robot model: `rig/model/<version>/`

One folder per model version, each with its XML and its own `meshes/`:

| Folder | What |
|---|---|
| `v2_print_20261201/` | The 1 Dec 2026 composite print: 19 joints, PLA + TPU halves, 57 meshes. **Current.** |
| `v1_20261013/` | The previous model. The demo and the older Lab checks use it. |

To add a model, make a new folder (keep the XML's relative `meshes/` paths), point
`robot.model` at it and run `spirob-pi check`. The Lab checks the XML at start-up: horizontal
bending plane, gravity along −Z, plane height from `robot.table`.

**Which model is in use** shows in the Lab's title bar, for example
`model v2_print_20261201/spirob_robot.xml (855a5376)`, and on the first line of
`spirob-pi check`. The demo shows the v1 model and says DEMO. The eight hex digits are the start
of the XML's SHA-256: the same digits begin `xml_in_sha256` in a fit report and the
`model_hashes` entry in a campaign record, so you can tell which model any result came from.

## How the inputs travel

```
rig/*.json ──► the Lab (workstation) ──► every campaign.json   (frozen copy: "rig")
     │
     └─ spirob-pi deploy ──► the Pi: root/rig/*.json ──► the motor drives
```

- **The Pi never moves with stale settings.** At Connect, the Lab sends a fingerprint of
  its `actuation.json` and `spool.json`. If the Pi's copy differs, it refuses to open the
  motors and says to run `spirob-pi deploy`. `spirob-pi check` reports the same, read-only.
- **Every campaign is self-describing.** `campaign.json` holds a frozen copy of the three
  files, the camera calibration, the fingerprint, and a copy of the one model folder in use.
- **The fit reads campaigns only.** `spirob-fit` takes campaign folders and reads the model and
  camera from them and from `rig/`, never from your preferences.

## What is not a rig input

| File | Where | What |
|---|---|---|
| `rig.local.json` | repo root, not tracked | Which Pi: SSH address, folders on the Pi, camera device. Copy `rig.local.example.json`. |
| `lab.local.json` | repo root, not tracked | This machine's Lab preferences |
| `src/spirob/ui/lab_defaults.json` | tracked | Tool settings: vision thresholds, live polling, demo session |
| `~/SpiRob_Data/` | outside the repo | Recorded data: `runs/`, `fits/`, `fetched/`, `motor_logs/` |
