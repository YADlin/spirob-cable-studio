# The motor bench: `spirob-motor`

A direct-serial window for one or two RMCS-2303 cable drives, without the Pi, camera or model:
jog each cable, set rest, command mean and difference, run small trials and record every encoder
reading. Use it to check drives, wiring, payout direction and spool calibration on the bench.
For experiments on the robot, use the Lab ([RUN_A_CAMPAIGN.md](RUN_A_CAMPAIGN.md)).

The drive closes the position loop; Python supplies targets and supervises motion.

```bash
uv run spirob-motor --demo        # two simulated drives, no serial port
uv run spirob-motor               # the drives in rig/actuation.json and rig/spool.json
```

It reads and writes the same `rig/actuation.json` and `rig/spool.json` as the Lab
([INPUTS.md](INPUTS.md)): **Save configuration** writes them. After saving, run
`uv run spirob-pi deploy` so the Pi uses the same values. To bring in an old working
`config.json` once: `uv run spirob-motor --import-config <old config.json>`.

Read [OPERATIONS.md](OPERATIONS.md) for setup, length calibration and the two coordinates, and
[SERIAL_DIAGNOSTICS.md](SERIAL_DIAGNOSTICS.md) when a drive does not answer.

## What changed from 2.1 (version 3)

- Jogging needs **Connect → Enable**. Setting rest is optional for setup jogging.
- Removed the previous 0.5 mm step cap, ±2 mm setup window and 2 mm/s setup speed cap.
- Each cable has a numeric jog distance and independent jog/target speed. Jogging one cable need not wait for the other cable's separate move to finish.
- Before rest, the explicit setup envelope defaults to **±70 mm from the first encoder position read on connection**. Configure a different envelope before connecting if needed. Releasing and re-enabling does not reset this origin.
- After rest, the required **±70 mm window about physical rest** applies. Every jog endpoint must fit inside the current window. No silent target clamping is used apart from sub-count boundary rounding.
- **Enable at rest** combines enabling both selected motors with reference capture after stationary feedback, when the robot is already at the intended rest and measured rest lengths have been entered.
- Live displacement is plotted from connection onward, including while torque is off. Absolute length is only shown after its physical reference is known.
- One large primary graph; tracking error is optional. Controls scroll separately and diagnostics are hidden initially. The graph was checked at a 1080 × 760 window.

## The three operations

| Operation | Purpose | Motion available afterward |
| --- | --- | --- |
| Connect | Open communication, disable torque, begin feedback and recording. | No motor motion commands. |
| Enable / hold here | Preload the present stationary encoder count as target, then enable position control. | Independent jogs in the setup envelope. |
| Set rest here | Record the intended physical rest and, optionally, its measured cable length. | Rest-relative targets; with known physical lengths, absolute A/D commands. |

Set rest is not required merely to turn or jog the motor. It establishes the relationship between encoder counts and your physical mechanism. Enabling does not deliberately command another position, but capture/enable are sequential, so small correction motion can occur under load.

If both cables are already at their intended physical rest, enter each measured `Rest L` in the Jog tab, connect, then use **Enable at rest**. If they need adjustment, enable them separately, jog into place and use each **Set rest here** button. Rest capture is session-only; release, disconnect and faults invalidate it.

## Flexible jogging

In the **Jog** tab, enter the desired distance per click (for example 1, 5 or 10 mm) and cable speed for each motor. Positive **Pay out** increases free cable length; **Take in** decreases it. Direction is determined by each motor's configured payout sign.

Each click makes one finite position move. The UI permits positive steps from 0.01 to 2000 mm, but the controller only accepts endpoints inside the active cable window and signed 32-bit count range. A 10 mm step is usable from the centre of a ±70 mm window; it is rejected when only 5 mm remains. Short moves still include serial communication, acceleration/deceleration and three stationary samples, so step size and speed affect perceived jogging differently. This is not continuous press-and-hold jogging.

Cable speeds are 0.05 mm/s up to `motion.max_speed_mm_s` in `rig/setup.json` (30 mm/s), with hard caps of 50 mm/s and 3600 base-motor RPM. These are software ceilings, not validated safe operating speeds for a loaded SpiRob. Speed changes apply to the next move; the running cable's speed fields are locked until it settles. Acceleration remains the imported raw driver setting.

## Mean and difference control

The interface uses:

```text
A = (L1 + L2) / 2        mean cable length
delta = L1 - L2          FULL cable-length difference
L1 = A + delta/2
L2 = A - delta/2
```

**Mean and individual lengths use metres; the full difference uses millimetres.** Thus 0.220 m means 220 mm. A +20 mm difference makes cable 1 10 mm longer than the mean and cable 2 10 mm shorter.

| Mean | Full difference L1 − L2 | Cable 1 target | Cable 2 target |
| --- | --- | --- | --- |
| 0.220 m | 0 mm | 220 mm | 220 mm |
| 0.220 m | +20 mm | 230 mm | 210 mm |
| 0.180 m | +20 mm | 190 mm | 170 mm |
| 0.180 m | −10 mm | 175 mm | 185 mm |

- **Mean slider/input** preserves the entered difference; **difference slider/input** preserves the entered mean.
- **Cable 1/2 target inputs** update mean and difference automatically, including unequal cable lengths.
- **Equal lengths** sets the target difference to zero at the entered mean. It changes the preview only.
- **Copy live lengths** copies feedback into the targets without moving anything.
- **Move both cables** sends the displayed target pair. Numeric edits alone do not command motion.
- **Move when a slider is released** is enabled by default: dragging previews, release sends one finite paired move. Uncheck it to require the button. There is no stream or queue of intermediate slider positions.

Both cables must be enabled, stationary and have known physical rest lengths. When a new reference is established the targets initialize from the live lengths, which may differ. Each target is checked against that cable's own rest ±70 mm. With both rests 220 mm and mean 180 mm, the full difference may only be −60 to +60 mm. Difference +80 mm would command cable 2 to 140 mm; both targets are rejected. Sliders reflect the permitted interval; invalid numeric targets stay visible and disable Move both cables.

Both IDs are serviced by one serial worker. The app stages both low target words (register 16), then sends the two high-word commits (register 18) back-to-back. It does not wait for cable 1 to finish. Already-enabled position loops need no intervening enable write. A small serial start gap remains, and sufficiently short moves may still finish inside that gap. The panel displays host commit-request timing, not measured motor-start timing. Different distances, speed rounding, acceleration and loads can also produce different arrival times; there is no synchronized trajectory. See [ENGINEERING.md](ENGINEERING.md).

## Data and experiments

The default plot frame is **Since connection**. It is available immediately and stays consistent across rest changes. Select **From rest** or **Cable length** when those quantities are known. Blank absolute traces before reference are intentional. Freeze pauses drawing, not acquisition.

The **Trials** tab displays mean in metres and FULL difference in millimetres, or one-cable rest-relative rows. Each row moves, waits for all selected cables to settle, then holds. All rows are prevalidated before the first motion. Stop aborts the remaining procedure; there is no automatic resume. For backward compatibility saved procedures and logs retain mean in millimetres and HALF-difference in millimetres. Load/save converts the display explicitly; old files keep their original physical targets. `plans/motor_bench/mean_difference_sweep.json` demonstrates the stored format.

Each connection creates a folder under `~/SpiRob_Data/motor_logs/` containing:

| File | Contents |
| --- | --- |
| `session.json` | Software/dependency versions, mode, calibration, transport, two IDs and configuration. |
| `samples.csv` | One row per individual cable reading, raw count, connection/rest reference, target, length estimate, command RPM, error and acquisition start/end. |
| `pairs.csv` | Mean and half-difference formed from the latest two readings, both timestamps and their skew. |
| `events.jsonl` | Commands, acknowledgements, reference changes, per-move speeds, dispatch timing, notes, experiment state and faults. |

Pair rows are **not simultaneous measurements**. All times are host monotonic acquisition times, not hardware encoder timestamps. The plotted velocity and RPM setting are not direct shaft-speed measurements. Length is encoder-estimated; slip, stretch, slack and multilayer winding are not measured.

The **Review** tab compares up to four recorded sessions and supports earlier single-cable CSV files. It reads recordings without replaying motion. The selected frame at import determines how the new session is displayed; legacy CSVs use their original rest-relative frame. RMSE includes moving transients. File import/export is disabled while either motor is enabled. Complete session export requires disconnect so files are closed.

