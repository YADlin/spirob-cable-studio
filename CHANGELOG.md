# Changes

## 4.1.1: steadier Lab connection, vision at 720p (2026-12-16)

- The Lab's camera feed waits up to 3 s for a slow frame instead of dropping it after 1 s,
  asks for 8 frames a second instead of 15, and tells the Pi a frame arrived as soon as it is
  read rather than after the display. A short tunnel delay no longer stops a campaign.
  The Pi's own 2 s camera safety stop is unchanged.
- Image scoring works on the Pi's 1280 x 720 frames. The silhouette settings drawn on
  1920 x 1080 frames are scaled to the frame size; other aspect ratios are refused.

## 4.1.0: speed ceiling from rig/setup.json (2026-12-15)

- `motion.max_speed_mm_s` in `rig/setup.json` is now the one cable speed ceiling for the Lab,
  the Pi and the motor bench. It is 30 mm/s. The code keeps only hard caps for typos:
  50 mm/s and 3600 base-motor RPM (30 mm/s needs ~2088 RPM; the motor is rated 18000 no load).
- New rest lengths 250 mm and bounds 170–320 mm per cable.
- The Lab title bar and `spirob-pi check` name the model XML in use.

## 4.0.0: one repository layout (2026-12-15)

The motor bench, the Lab and the fitting tool became one Python project with one set of inputs.

- **`rig/` holds every rig input**, tracked in git: `actuation.json` (drives), `spool.json`,
  `setup.json` (model, camera position and alignment, rest lengths, limits), `model/<version>/`
  and `calibration/`. `src/spirob/rig.py` is its only reader and writer. Explained in
  [docs/INPUTS.md](docs/INPUTS.md).
- The Pi refuses to open the motors when its `actuation.json` / `spool.json` differ from the
  workstation's (fingerprint check at Connect and in `spirob-pi check`). Its old `config.json`
  is retired; the first `spirob-pi deploy` moves the old folders aside into `retired_<date>/`.
- Every campaign stores a frozen copy of the rig inputs (`campaign.json → rig`).
- **One package, `src/spirob/`**, with `drive`, `camera`, `pi`, `campaign`, `vision`,
  `analysis`, `sim`, `identify` and `ui`. One `pyproject.toml` and `uv.lock` (MuJoCo 3.8.1
  everywhere), extras `pi`, `motor`, `lab`, `fit`. Commands: `spirob-lab`, `spirob-fit`,
  `spirob-pi`, `spirob-motor`.
- **Recorded data lives outside the repository** in `~/SpiRob_Data/` (`runs/`, `fits/`,
  `fetched/`, `motor_logs/`; `SPIROB_DATA` overrides).
- The Windows/WSL laptop host and its `setup.py unlock` / `usb-*` commands are retired.
- The earlier `spirob_experiment` pipeline (superseded by Lab campaigns) and its examples are removed.
- One test suite, `uv run pytest`, also run by GitHub Actions. The 25 scripted Lab checks run
  under it; 5 that already failed before this change are marked as known failures.
- Docs: a short README map plus [INPUTS](docs/INPUTS.md), [SETUP_PI](docs/SETUP_PI.md),
  [RUN_A_CAMPAIGN](docs/RUN_A_CAMPAIGN.md), [FIT](docs/FIT.md), [MOTOR_BENCH](docs/MOTOR_BENCH.md).
  The Lab's release notes 0.3.1–0.9.1 are folded in below.

## SpiRob Lab 0.9.1 + Raspberry Pi as the motor and camera owner

- New `"host": "pi"` in `lab/rig.local.json`: the Pi runs the session coordinator, the motors and
  the camera service in place of the laptop's WSL and Windows. The GUI is unchanged.
  Setup and daily use: [docs/RASPBERRY_PI.md](docs/SETUP_PI.md); example: `lab/rig.pi.example.json`.
- `setup.py deploy` (Pi): copies the workstation's Lab runtime, motor and capture code, builds the
  Pi's Python 3.12 environment with uv from `lab/requirements-pi.txt` (no GUI packages), installs
  the shared camera token. `check`, `camera-status`, `camera-stop` and `fetch` work for the Pi;
  `unlock` and `usb-*` say they are laptop-only.
- Camera width, height and fps are now settable (Pi section; defaults unchanged at 1920 × 1080, 30 fps).
- Motor logs no longer fail when PySide6/pyqtgraph are absent; their version is recorded as null.
- The laptop path is unchanged; the laptop deploy now also copies `hosts.py`.
- Verification: lab/tests/verify_pi_host.py.

## SpiRob Lab 0.9.1 + save the previewed model as XML

- **Save preview model as XML…** (Fit / capture) and **Save preview XML…** (beside *Apply selection*
  in the k₂ sweep): writes the stiffness and damping the MuJoCo preview is using right now.
- Campaign: **Save XML at shared k₂…** (shared k₂ tab) and **Save XML at minimum…** (k₂ × ratio tab);
  *Export fitted XML…* already existed in Joints + transmission.
- Default location is beside `model/spirob_robot.xml` (meshes resolve). Choosing the Lab model
  itself overwrites it and keeps a timestamped backup.

## SpiRob Lab 0.9.1 + hand-edited per-joint stiffness and damping

- The Lab now accepts an XML whose joint stiffness/damping do not follow the exponential
  law (previous start-up error: "Uploaded stiffness weights are not exponential"). Such an
  XML is used exactly as written; k₂/d₂ in the main window scale the whole per-joint profile.
- **Edit each joint k and d…** (main window, Fit/capture): table of j_002…j_021 stiffness and
  damping; Fill exponential, Scale k, d ∝ √k, Load joint_fit.csv, Reset to XML,
  **Apply to simulation** (red MuJoCo backbone updates over the live camera) and
  **Save to XML…** (Lab model with a timestamped backup, or a new file).
- The exponential ratio box is applied only when *Use exponential stiffness profile* is ticked.
- Verification: lab/tests/verify_v095.py.

## SpiRob Lab 0.9.1 + one model folder and a rig-orientation check

- `lab/model/` now holds a single model: `spirob_robot.xml` + `meshes/` (the 13-Oct print,
  horizontal `robot_base` at z = 0.09 m). The dated `model/new_20261013/` folder and the
  previous robot's XML are removed. To use another print, replace these files.
- `model_check.py`: checks that the XML matches the rig — gravity along −Z, all hinge axes
  vertical (bending in the horizontal plane), chain flat at rest, plane height
  `model_check.plane_height_m` ± tolerance (config.json), stiff base clamp, two cable actuators.
  Runs at Lab start-up (blocking dialog on failure), in `setup.py check`, and by hand:
  `python model_check.py [file.xml]`.
- Demo mode now uses the same model; its bundled photos show the previous robot.

## SpiRob Lab 0.9.1 + dots in the point editor, joint stiffness + cable transmission fit

- **Point editor (campaign and main window):** opening an image auto-places the marker
  dots as **element centres** (link_002…link_021) with the green line; edit any point.
  **Auto-place marker dots** re-runs it (e.g. on poses you marked as joints earlier).
- Dot tracker: faint second tier for small distal dots near the predicted position;
  partial chains (≥ 12 elements) are returned with the missing elements unchecked.
- Campaign tab **Joints + transmission**: fit every joint j_002…j_021 independently, or the
  exponential profile, together with a per-cable **transmission gain/offset** (share of
  encoder cable travel that bends the body). Antagonist treated as slack by default.
  Optimiser: CMA-ES (PACE-style, global) then least squares, or least squares only.
  Shows k_i/k₂ with σ, per-pose error, overlays, and exports an XML with fitted stiffness.
- `SpiRobModel.set_stiffness_weights`, `predict(..., joint_weights=...)`, `cmaes.py`
  (dependency-free CMA-ES). Verification: lab/tests/verify_v094.py.

## SpiRob Lab 0.9.1 + E1 marker dots and horizontal 13-Oct model

- **Model:** `lab/model/new_20261013/spirob_robot.xml` is wrapped in `robot_base`
  (pos 0 0 0.09, euler −1.5708 0 0), exactly as `lab/model/spirob_robot.xml`. The robot
  now bends in the horizontal plane; gravity no longer acts as in-plane stiffness.
  Lab copy only. Campaigns keep their own frozen model copy.
- **Marker dots (E1):** `dot_tracking.py` finds the black dot at each element centre
  (two on the base element), orders them base → tip and reports link_002…link_021 as
  `centres` landmarks. Exposure-relative thresholds; up to two missing dots skipped.
- Live: **Marker dots** checkbox under *Measurement mode* (Image estimation) replaces the
  silhouette centreline. Saved in lab.local.json (`vision_method`).
- Campaign: **Measure marker dots** on the poses tab measures saved photos, fills poses
  without points (or replaces yours if ticked), writes dots_overlay.jpg per pose and
  dots_summary.csv comparing dots with your manual element centres.
- k₂ × ratio tab: **Use current Lab model** (default on) scores old campaigns with the
  corrected model instead of the campaign's frozen copy.
- Verification: lab/tests/verify_v093.py.

## SpiRob Lab 0.9.1 + campaign stiffness-ratio surface

- New campaign tab **k₂ × stiffness ratio**: sweeps k₂ (log grid) and the adjacent
  stiffness ratio r in kᵢ = k₂·r^(i−2) over every included pose, using the same
  frozen alignment, offsets and equal-weight J as the shared k₂ fit.
- A grid point counts only if every pose converges without contact. Shows a J/RMSE
  map with the minimum and the campaign's own (k₂, r), plus best-k₂-per-ratio valley.
- Optional cable kp override (position-servo gain = the model's only cable compliance),
  recorded in the result. k₂ is reported as relative to kp and gravity.
- Saves fit_surface.json/.csv/.png in the campaign folder; fit_results.json untouched.
  Stale-result warning if points change afterwards. Verification: lab/tests/verify_v092.py.
- Valley plot legend (minimum line, campaign ratio, k₂ axis, k₂ grid-floor marker).
- Optional image-scale (px/m) override, recorded in the result.
- **Overlay on pose photos**: draws physical joints, the surface minimum and the campaign
  (k₂, r) on each pose's frame.jpg → surface_overlay_pose_NNN.png.

## 3.1.0 — paired length controls

- Replace separate A/D apply actions with one target pair, mean/full-difference
  sliders, editable cable lengths and independent live feedback.
- Slider release optionally sends one finite paired move; dragging only previews.
  Numeric edits require Move both cables. Travel limits use each physical rest.
- Stage both low target words before committing high words back-to-back. Remove
  redundant enable writes in position mode; safely preload current position when
  resuming from STOP's torque-hold mode.
- Record and display the host gap between start-write requests. This reduces
  serial start delay but does not promise hardware-synchronized starts or arrival.
- Show full difference in the Trials table, retaining old half-difference values
  in saved procedures and logs through explicit conversion.
- This update is based on the version before the optional intermittent-diagnostics
  patch; that patch is not required or included. Communication fault policy is unchanged.

## Unreleased — interface contrast fix

- Apply a complete light Qt palette, including active, inactive and disabled states,
  instead of combining fixed dark text with inherited desktop-theme backgrounds.
- Cover dropdowns, selection highlights, tables and headers, diagnostics, menus,
  tooltips and Qt dialogs; keep disabled controls legible.
- Improve button text contrast and keyboard focus visibility. Motor control,
  limits, calibration, device IDs and recordings are unchanged.

## 3.0.0

- Two independently addressed motors, shared or separate serial ports; one owner per client.
- Independent numeric step/speed jogging, also before reference; explicit configurable setup envelope.
- Mean and half-difference commands, paired endpoint validation and failure handling.
- Immediate connection-frame plotting and a larger graph with optional error panel.
- Combined enable-at-rest workflow, reference-aware absolute lengths and unchanged 100:1 gearing.
- One/two-cable experiments, per-axis records, pair feedback skew and recorded-run review.
- Repository structure, pinned environment and GitHub Actions tests.

The release evolves the 2.1 single-cable Research Studio. It retains the established low-level RMCS register protocol but changes the multi-drive orchestration and reference model. Physical two-drive validation is still required.

## Lab release notes (0.3.1 – 0.9.1)

Originally `lab/docs/UPDATE_*.md`.

### Lab 0.9.1 release notes

### SpiRob Lab 0.9.1 — mixed campaigns, difference sweeps and return to start

This update builds on 0.9.0 in `spirob-cable-studio/lab`. It changes workstation campaign planning and acquisition. Your model, position PD gains, cable references, motion limits, camera settings, calibration and existing runs are preserved. An already deployed 0.9.0 runtime does not need redeployment.

#### Difference sweep for stiffness fitting

Open **Campaign → Plan / preflight → Difference sweep…**. Choose the first and second full-difference extremes, fixed mean length, speed and number of intervals. The draft has two rows: the first captures the starting extreme, and the second interpolates to the other extreme.

For example, `D = −40 → +40 mm`, mean `227.353 mm`, speed `1 mm/s`, and **15 intervals** gives **16 measurement poses including both extremes**, then one return capture. The robot also travels from its initial held pose to the first extreme. Swap the extremes to reverse direction. Edit or append rows for repeat/reverse sweeps.

The convention stays `D = L₁ − L₂`, `L₁ = mean + D/2`, `L₂ = mean − D/2`. Every intermediate endpoint is checked against the configured limits. Fixed mean and an ordered sweep help separate deflection dependence from changes in common cable length; forward/reverse repeats can reveal history dependence. Shared k₂ fitting, then separate per-pose fitting, is unchanged.

#### Mixed random shape comparisons

Choose **Mixed / random… → Mixed**. This is the new generator default. Its measurement rows combine:

| Mode | Command |
|---|---|
| Difference | A random full D at the selected fixed mean; equal speed for both cables |
| Cable 1 | A random cable 1 target; cable 2 stays at its preceding target |
| Cable 2 | A random cable 2 target; cable 1 stays at its preceding target |
| Both cables | Independent random length targets, with linked or separate speeds |

Set both cable ranges, the difference range and mean, speed range, measurement count, and seed. The same inputs and seed generate the same rows. Mixed requires **4–200 measurement poses**. It begins with a both-cable target inside the requested ranges; each complete group of four contains all four modes in a varied order. Targets and speeds are randomized. Difference endpoints must fit both of the selected cable ranges as well as the session limits; incompatible inputs show an explanation instead of silently widening a range.

The default remains 12 measurement poses, ±20 mm around each reference, D from −40 to +40 mm, speeds 1–4 mm/s, linked speeds and seed 20261013. **Both cables** and **Difference** are still available as pure random modes. The extra return capture is not counted in the generator's measurement count.

#### Return at normal completion

Every newly expanded campaign includes a final **Return to campaign start** move using both cables. It targets the initial cable lengths recorded for the previewed journey, rather than a hard-coded 220 mm or the first waypoint. Set **Return [mm/s]** in the plan controls; the default is 1 mm/s, limited by the current speed ceiling.

When connected, preview reads the measured cable lengths. Before connection, it uses the configured reference lengths. At Start, the existing starting-pose check requires measured lengths to agree with the approved initial lengths within 0.5 mm; otherwise preview again. The actual start feedback is also recorded in the campaign. To finish at physical rest, start and preview from that rest pose.

The return is included in Preflight, the MuJoCo animation, the approved hardware plan, the time reservation and the image budget. Completion and automatic shared-k₂ analysis happen only after its command is acknowledged, both encoders reach the target within the existing tolerance, their readings remain stable through settling/dwell, and the return image is saved. Changing the return speed or settling settings invalidates preview approval.

**STOP/Hold, a fault, lost camera/motor feedback, disconnect, session timeout, or a failed capture abort the campaign without any automatic return or retry.** A return that has already started is stopped by the same STOP button. A stopped or interrupted campaign never resumes on reopening.

Returning to the same cable lengths does not guarantee the same physical shape: friction, slack and hysteresis can leave a different pose. The return photograph is retained for comparison. It is **excluded from k₂ fitting by default** to avoid adding an extra reference sample and manual annotation task; use **Exclude / include selected** to include it if desired. The 500-capture and 256 MiB image budgets include this final photograph. Preview animations are not saved as videos.

#### Run workflow

1. Generate or edit a draft and set dwell and return speed.
2. Inspect **Preflight**, including its final return and time reservation.
3. **Simulate / review → Approve this simulated plan**.
4. Connect, enable/reference, wait for fresh held feedback, then **Start approved campaign**. If already connected, keep the same starting pose used for preview.
5. On normal completion, the robot holds its starting lengths. Review photographs and fit shared k₂, then individual k₂. Save/discard remains an end-of-session decision.

Existing saved plans loaded for a new acquisition also receive the final return. Older captured campaigns remain readable and are never replayed automatically.

#### Install on the workstation

Disconnect and close the running application. Save `spirob-lab-v0.9.1-update.zip` in Downloads, then:

```bash
unzip -n "$HOME/Downloads/spirob-lab-v0.9.1-update.zip" -d "$HOME/Downloads" &&
python3 "$HOME/Downloads/spirob-lab-v0.9.1-update/install.py" \
  --project "$HOME/Two_Cable_Motor_Setup/spirob-cable-studio/lab" &&
cd "$HOME/Two_Cable_Motor_Setup/spirob-cable-studio/lab" &&
bash start.sh
```

The installer verifies 0.9.0 source and payload hashes before writing, backs up replaced files, and prints a rollback command. Use `--dry-run` to check compatibility without writing. Unexpected edits to files being updated are reported without changes; mutable configuration and data are not update targets. A repeat install is harmless. Rollback checks for subsequent edits and preserves run data. The ZIP changes your local checkout; it does not push a Git commit.

#### Verification

`tests/verify_v091.py` exercises deterministic mixed generation, mode coverage, endpoint/speed bounds, single-cable isolation, sweeps in both directions, return timing and capture ordering, STOP/fault/timeout paths, preview approval, real MuJoCo integration, retained-image recovery, and the offscreen GUI. The prior campaign/science and v0.9.0 model/demo-driver checks are also run. Results are recorded in `release_metadata/v0.9.1/verification.json`.

These checks use simulation and synthetic or recorded feedback. No physical motors, SSH session, or live camera are operated by them.

### Lab 0.9.0 release notes

### SpiRob Lab 0.9.0 — new model and reviewed campaigns

Historical release notes: [0.9.1](#lab-091-release-notes) adds mixed generation, a difference-sweep draft, and a reviewed return to starting lengths at normal campaign completion.

This update uses the supplied new geometry and meshes. It activates a separate model at `model/new_20261013/spirob_robot.xml` and keeps the old model and calibration files. It does not move motors during installation or simulation preview.

#### Model and physical references

| Setting | New model / default |
|---|---|
| Ordered hinge joints | 21; joint 1 remains the boundary |
| Neutral tendon lengths | 227.353314410471 mm on both tendons |
| Position actuator command range | 0.15–0.30 m (150–300 mm) |
| Position gains | kp = 2500 N/m; kv = 20 N·s/m |
| Tension-only actuator force range | −1000 to 0 N, retained from the previous position model |
| Initial k₂ | 0.18302833187063192 N·m/rad, from the new XML |
| Initial d₂ | 0.009151416593531596 N·m·s/rad, from the new XML |
| Adjacent stiffness ratio | 1.03⁻³; the displayed exponent multiplier starts at 1 |

The source geometry, mass, inertia, gravity, joints, tendon routing and joint gains are retained. Only cable actuators are converted to the previous position-PD convention. The adapter now projects the bending plane correctly for the new upright XZ model as well as the previous XY model. Old fitted k₂ and cable offsets are not applied to the new robot. Camera alignment is retained as a starting point; the old joint-spacing profile is cleared because the geometry changed. Recheck base placement, scale and cable mapping.

Before Connect, open **Session / data → Cable references / limits**. Enter each physical cable's measured length at the pose you will declare as rest, each minimum/maximum, the speed ceiling, and unreferenced setup travel. Save updates the mean and the independent cable targets immediately and persists the values. These values are sent to WSL for that session; editing the remote `config.json` no longer silently competes with a hard-coded GUI reference. Use **Read reference lengths from WSL config** to import remote edits explicitly. The remote file is not overwritten.

The default physical references are the model's neutral lengths, not measurements of your installed cables. Correct them when needed. Model controls follow:

`control[j] = neutral[j] + (sign[j] * (physical[mapping[j]] - physical_rest[mapping[j]]) + offset[j]) / 1000`

The mapping dialog determines cable order/signs. Offsets are in millimetres. **Map model bounds to entered physical references** inverts this equation to propose physical limits; review/correct them before saving. Settings lock at Connect and require disconnecting to change.

`setup.py check` reports the effective next-session GUI references and separately reports the stored WSL references. USB/key checks still do not open the motors or camera.

#### Motion and STOP

- Regular and jog speed controls support **0.05–20 mm/s**, with a configurable session ceiling. This is the existing motor driver's application limit; its RPM, feedback, encoder and stop checks remain active.
- Jog step supports **0.05–1000 mm**, subject to the actual endpoints. Before reference, cumulative travel stays within the configured setup envelope (default ±150 mm from connection position). After reference, both physical min/max bounds are enforced. A 1000 mm widget maximum does not authorize a 1000 mm move outside those bounds.
- **Both − / Both +** jog both cables by the same selected increment. Both targets are validated and staged before their serial commits. This is coordinated dispatch, not a claim of perfectly simultaneous mechanical starts.
- **STOP — hold both**, including Escape, interrupts manual/campaign motion through the existing priority stop path and clears pending motion. Completed campaign photographs remain retained. The motors keep holding torque; Disconnect requests torque release. Software STOP is not a hard-wired emergency stop.
- Mean/difference controls also enforce the selected full-difference limit. Independent cable mode uses each cable's absolute bounds.

#### Random campaign and simulation review

1. Before Connect, choose references, limits and session duration. Open **Campaign → Plan / run campaign**.
2. Keep the existing 73-pose draft, edit waypoint rows, load a plan, or choose **Random generator**. Random generation supports both-cable or difference mode, length/difference bounds, a speed range, linked or separate cable speeds, pose count (2–200), and a reproducible seed. The default is 12 poses within ±20 mm of each reference at 1–4 mm/s, with equal speeds per pose.
3. Inspect **Preflight** to see expanded endpoints, estimated duration and JPEG budget. Then click **Simulate / review**. MuJoCo integrates the original 0.0001 s timestep and uses the selected per-cable rates. Progress and cancellation remain available. No SSH or motor commands are issued by preview.
4. Review the animated backbone and commanded-versus-measured tendon lengths. Scrub the entire journey or play it at adjustable speed. The display reports observed `mjData.ten_length` extrema and contacts. It conditions the initial model pose for five seconds; actual motor ramps, backlash and load history are not represented.
5. Click **Approve this simulated plan**. Then Connect, confirm/reference the physical rest, and click **Start approved campaign**. The expanded, approved commands are reused; the generator is never rerun at Start. Starting encoder lengths must match the preview within 0.5 mm. If they differ, simulate again from the current held pose.
6. Editing the plan, motion limits, model files, selected model parameters, or mapping requires a new preview/approval. Sufficient session time, fresh camera/encoders and healthy referenced motors are still required. Approval never enables or starts motors by itself.
7. Each reached pose still requires target arrival and stable encoder readings, plus dwell, before saving one original JPEG. Manual campaigns retain images for later batch joint placement; automatic campaigns attempt a shared k₂ fit after acquisition. Complete the shared fit before comparing per-pose k₂ values.

The campaign saves the approved plan, model fingerprint, parameters and preview summary alongside its usual photographs and motor inputs. The preview animation stays in memory; it is not recorded as a video. Existing limits remain 500 expanded captures and 256 MiB of campaign JPEGs. The random generator does not add an unrequested return-to-rest move.

#### What the tendon range means

`ten_length` measures the tendon path at the current simulated pose. A position actuator's command range is a separate input limit. A tension-only cable can be slack, so neither the commanded value nor neutral length gives a universal reachable or mechanically permissible range.

The 12-pose default random journey was simulated without contacts. A separate full-range test at (150,300), (300,150), then neutral produced up to 18 model contacts; its sampled tendon range was approximately 153.59–297.00 mm. These are results for those journeys, not global extrema or hardware validation. The existing free-space k₂ solver rejects contact equilibria. Use the preview to identify and reduce such poses before a fitting campaign, or explicitly exclude affected images later.

#### Install and rollback

Close the running GUI after disconnecting and handling its pending data. Use the installer included in `spirob-lab-v0.9.0-update.zip`, then **deploy** the changed WSL runtime before starting. The installer targets the supplied 0.8.0 project, checks source/payload hashes before modifying files, backs up every changed file, preserves old models/calibrations and user data, and prints a rollback command. It does not use the old generated `RELEASE_SHA256.json` as an update gate. Re-running an already installed update preserves subsequent model selection and motion-setting edits.

```bash
unzip -n "$HOME/Downloads/spirob-lab-v0.9.0-update.zip" -d "$HOME/Downloads" &&
python3 "$HOME/Downloads/spirob-lab-v0.9.0-update/install.py" \
  --project "$HOME/Research_Work/SpiRob_Analysis/spirob-lab" &&
cd "$HOME/Research_Work/SpiRob_Analysis/spirob-lab" &&
python3 setup.py deploy &&
python3 setup.py check &&
bash start.sh
```

`bash start.sh --demo` deliberately continues to use the old recorded robot, model and fitted calibration. It does not validate this new model or physical rig. Use the campaign simulation preview to review the new model without connecting.

Verification details and executable checks are in `release_metadata/v0.9.0/verification.json` and `tests/verify_v090.py`. All validation here is software/simulation; the physical rig was not operated.

### Lab 0.8.0 release notes

### SpiRob Lab 0.8.0 — autonomous campaigns and batch joint review

This workstation update uses the working camera/SSH/WSL arrangement and the
existing motor coordinator, limits and watchdog. Runtime protocol stays 0.7.0;
a deployed 0.7.x installation does not need laptop redeployment.

#### First campaign

1. Install while SpiRob Lab is disconnected and closed. Launch normally.
2. Check the camera, independent MuJoCo display, base alignment, physical scale
   and cable mapping. These are frozen for the campaign, together with r, b,
   damping and the cable offsets. Keep the camera fixed during acquisition.
3. In **Session / data**, choose **30 min** before Connect. Connect, establish
   physical rest, enable and wait for HOLDING, as in the working manual workflow.
4. Open **Campaign → Plan / run campaign**. The editable default is already
   present. Choose **Automatic shared k₂ after journey** or **Collect now; place
   joints afterward**. Manual collection also selects the live manual-points
   mode, so image extraction is off during that journey.
5. Click **Preflight** to inspect every expanded cable endpoint and speed, capture
   count, estimated duration and storage. Then click **Start campaign**. Start
   does not enable motors or move until the existing referenced HOLDING gates
   are satisfied. It refuses a plan that exceeds the remaining session budget.
6. The journey runs without point-placement interruptions. **Stop campaign +
   hold**, the main **Stop / Hold**, closing the campaign window, disconnect,
   stale camera/feedback, command rejection or timeout stop the sequence.
   Completed poses remain retained. Stop retains torque; Disconnect releases it.
   There is no automatic motion retry or motion resumption from a saved file.
7. After completion, automatic mode extracts/tracks physical image features from
   the saved frames and calculates the shared-k₂ result. Manual mode waits for
   your batch review. No current green centreline or live model-settled flag is
   required to acquire a pose.
8. Disconnect and **Save** at the normal end-of-run prompt to retain the campaign.
   **Decide later** retains it pending a decision; **Discard** includes the
   campaign images, drafts and results. Closing or a timeout follows the same
   shutdown-first sequence. An application/process crash leaves completed files
   pending; it cannot display a prompt while the process is gone.

#### Default journey

For 220 mm rests, the default contains **73 captures**:

| Part | Commands | Captures |
|---|---|---:|
| Initial reference | D = 0, mean = 220 mm | 1 |
| Difference map | D: 0 → +40 → −40 → +40 → 0 mm; 15 intervals per segment | 60 |
| Cable 1 | 200 → 240 → 220 mm; cable 2 holds | 3 |
| Cable 2 | 200 → 240 → 220 mm; cable 1 holds | 3 |
| Common lengths | (210, 210), (230, 230) mm | 2 |
| Unequal lengths/speeds | (205, 230) at (1, 0.5) mm/s; (230, 205) at (0.5, 1) mm/s | 2 |
| Final references | (220, 220), repeated | 2 |

Other rows use 1 mm/s. The default extra dwell is 2 s in addition to a 2 s
encoder-stability window. Its planning estimate is 13.4 minutes with an
18-minute reservation; select 30 minutes to leave setup time. This estimate is
not a guarantee of hardware timing. The default deliberately exercises moderate
travel, rather than assuming the entire physical motion envelope is verified.
The default generator centres the lengths on the current known rests; before
connection it uses 220 mm when rest lengths are unavailable. Reload **Default
73 poses** after connection if your rests differ, then inspect Preflight.

#### Editing waypoints and maps

| Motion column | x | y | Speeds |
|---|---|---|---|
| Difference | Full D = L₁ − L₂ | Mean = (L₁ + L₂)/2 | Speed 1 applies to both; Speed 2 is ignored |
| Both cables | L₁ absolute length | L₂ absolute length | Separate Speed 1 and Speed 2 |
| Cable 1 | L₁ absolute length | Ignored; cable 2 keeps its previous target | Speed 1 |
| Cable 2 | Ignored; cable 1 keeps its previous target | L₂ absolute length | Speed 2 |

All lengths are mm and speeds are mm/s (0.05–5). A row with **Intervals = 1** is a
single waypoint. A later row with N intervals divides the segment from the
previous row into N equally spaced cable-length steps, capturing every arrival.
The first row has one capture. Thus P1 → P2 → P3 with 15 intervals per segment
produces 31 images; the shared endpoint is not captured twice unless you add an
explicit repeat row. Each leg uses the destination row's speeds. Different
motor speeds can reach their targets at different times; both must finish.
Use Save/Load plan for reusable JSON plans. Maximum 200 rows / 500 expanded poses.

#### What qualifies a capture

Each command must receive its own acknowledgement. Both motors must be enabled,
referenced and HOLDING, with no pending command. The encoder samples must
bracket the camera timestamp, have no gap above the configured input limit,
remain within 0.5 mm of the requested targets and vary by no more than 0.15 mm
over the full stability-plus-dwell window. The window starts after the command.
The last JPEG is never substituted for a missing fresh frame. A stationary
encoder at the wrong target is not accepted. A failed disk write aborts and
holds before any next move.

Encoder stability plus dwell is a quasi-static acquisition criterion; it does
not prove the body has stopped vibrating or creeping. Increase dwell when
needed and inspect the image during review. Manual annotation requires explicit
stationary-image confirmation. Automatic results are labelled as image
measurements at an encoder hold, and do not silently claim visual confirmation.

#### Mark all the images in one sitting

Open **Captured poses / batch review → Review next unfinished**, also available
after disconnect or reopening a campaign.json inside the saved run folder.
There is no need to reconnect hardware. The thumbnail list shows Captured,
Needs points, Ready, Analysed or Excluded, with the reason and fitted residuals.

- Select a joint and click its physical location. By default the next joint is
  selected after each click. Zoom, pan and numeric edits retain the current view.
- Every included joint/tip (or element centre) must be placed. Uncheck obscured
  points explicitly; at least four distinct physical points are required.
- **Suggest from previous annotated image** uses image optical flow with
  forward/backward and local texture-agreement checks. It fills unplaced points only. Suggestions can be
  wrong, especially for large moves, repeated textures or occlusions: review
  each one. No MuJoCo coordinate is ever used as a physical-point suggestion.
- Drafts save after every edit. Close and reopen an unfinished pose to resume.
  Confirm that the photograph was stationary, then **Save & next pose**.
- An invalid equilibrium at the current trial k₂ does not block batch marking.
  The unavailable prediction is hidden and explained. The subsequent sweep
  evaluates each candidate independently.

For accuracy, use the same identifiable joints across poses where visible. The
suggestion tool speeds up placement; it does not replace your final review.
Repeated reference poses help distinguish actual response changes from marking
variation, drift and motion history.

#### Shared baseline first, individual fits second

**1. Fit shared k₂** evaluates one common logarithmic grid for all included poses:

`J_p(k₂) = mean over physical points of squared Euclidean pixel error`

`J_shared(k₂) = mean over included poses of J_p(k₂)`

Every pose has equal weight, including repeated references. A shared grid value
is eligible only if its equilibrium and geometry are valid for every included
pose. A failed pose is never dropped just for selected k₂ values. An all-invalid
attempt records the per-pose errors in fit_attempt.json. Failed automatic image
measurements remain in the manual queue. A fit with missing captures, missing
measurements or user exclusions is visibly **INCOMPLETE / SUBSET**, with coverage
counts and exact omissions in its JSON. It is not presented as a successful
all-pose fit.

Then **2. Fit each pose** reports each pose's minimum from those same frozen
measurements and grid. It never silently changes camera alignment, scale, cable
offsets, r or b to improve an individual result. The normal single-pose J/k₂
and optional 3D profile tools remain available in the main window.

Results show the shared J–k₂ curve and per-pose k₂ against measured cable
difference, measured distal lateral offset or acquisition order. The lateral
offset uses the most distal *measured* landmark relative to the calibrated
neutral axis; when that landmark differs between poses, it is not a like-for-like
tip-deflection measure. Its identity is exported. For independent cable control,
retain both lengths and their mean as covariates rather than treating D alone
as the full state. The fit is the lowest sampled value, not a guaranteed global
optimum. Grid-boundary minima are flagged. A lower individual residual is
expected with more fitted parameters and alone does not establish variable
material stiffness. Use repeat/reverse poses and later held-out validation
before building a constitutive k₂(deflection) law. No arbitrary shared-fit
pass/fail threshold or automatic simulation update is imposed.

#### Storage and recovery

Each capture stores exactly **one original full-resolution JPEG**, the bounded
encoder history around it, image/metadata hashes, timestamp, camera age, cable
command and speeds. The campaign freezes its model files, calibration, profile
constants and mapping. Images are not duplicated as base64 in JSON. There is no
continuous video requirement. Estimated JPEG storage is shown in Preflight;
images have a hard **256 MiB per-campaign cap** and an **8 MiB per-frame cap**.
Metadata, the model snapshot and small plots are additional. At most 500 frames
can be requested. A low-disk or cap failure preserves prior poses and stops.

Campaign folders live under:

`logs/runs/session_<id>/campaigns/campaign_<timestamp>_<id>/`

The normal session Save/Discard decision includes that directory. Writers are
stopped/joined before discard is possible. Open data folder exposes the files:

- campaign.json: plan, frozen configuration, capture index, annotations and fit.
- poses/0001/frame.jpg and snapshot.json: original image and synchronized inputs.
- poses/0001/draft.json: unfinished annotation, saved independently.
- fit_results.json: shared curve, every per-pose sweep, errors and provenance.
- fit_results.csv: per-pose shared/individual results, cable inputs and geometry.
- fit_results.png: overview plot.

Changing annotations or exclusions invalidates the current result. The last JSON
is retained as fit_results_previous.json; stale current CSV/PNG are removed.
An image/snapshot committed just before an interrupted index write is recovered
for manual review when its session and held encoder inputs validate.
Unfinished campaigns reopen for review and subset analysis; physical movement
never resumes automatically. A future journey starts as a new campaign.

#### Verification

The 73-pose default completed through the original motor Rig/DemoDrive and real
command dispatcher with an accelerated clock. Additional checks cover mixed
commands and interpolation, acknowledgement identity, correct-target/stability
checks, stale data, rejection, acknowledgement timeout, Stop, failed storage,
shared/individual known-parameter recovery, invalid equilibria, interrupted
analysis, raw image integrity, offline drafts, native zoom/click/save-next,
automatic completion versus manual queuing, and shutdown/deletion ordering.
Existing v0.7.3, v0.7.2, v0.7.0, window and v0.5.1 regressions were rerun.
No physical motors or camera were operated while producing this update.

### Lab 0.7.3 release notes

### SpiRob Lab 0.7.3 — end-of-run decisions and optional stiffness surfaces

#### Launch without a save dialog

The first-launch dialog was the automatic review of an older pending run, not a
save decision for the new run. The launch-time recovery timer has been removed.
Launching `bash start.sh` does not open a retention dialog or contact the laptop
for recovery. The current run still asks **Save / Discard / Decide later** after
Disconnect, window close, timeout or detected failure, once its writers stop.

Earlier pending runs remain intact. Open **Session / data → Review pending run
data…** when you want to review them. **Decide later** also uses this explicit
review path; reopening the app no longer opens a modal automatically. A forced
kill or power loss cannot show a dialog, so its pending files remain available.
Discard remains disabled for a run whose motor/camera shutdown is unconfirmed.

#### The exact stiffness law

The previous implementation used, for flexible joint i ≥ 2:

`k_i = k_2 × r^(i−2)`

The supplied XML gives `r = 0.9151416593531595` approximately. It stores per-joint
stiffness values; the adapter verifies their exponential sequence. It does not
recover separate generator constants from those values.

The optional review writes the same law as:

`k_i = k_2 × r^[b(i−2)]`

Defaults are the ratio read from your XML and **b = 1**. The exponent multiplier
b is a new review parameter, not a claimed original generator constant. k₂ remains
the actual stiffness at joint 2 in N m/rad. Joint 1 and the damping profile remain
unchanged. Ratio r and multiplier b are dimensionless.

Only `r^b` determines the adjacent stiffness ratio. Changing r or b explores the
same shape slope in different coordinates. They cannot be identified independently
from this law, so the surface varies **one** of them alongside k₂. An extra overall
multiplier on k₂ would duplicate k₂ and is not introduced.

#### Review a surface

1. Capture a held pose and complete the normal k₂ sweep, using either image
   estimation or manually placed points. The existing **J versus k₂** plot remains
   the default.
2. Open **J / k₂ plots** and check **3D profile review (after a completed sweep)**.
   A separate window uses that sweep's exact frozen points, cable inputs and
   alignment. It does not recapture the moving live view.
3. Choose **Ratio r** or **Exponent multiplier b**. The other constant remains at
   its captured value. Choose each axis's minimum, maximum and number of samples.
   k₂ uses logarithmic spacing; the chosen constant uses linear spacing. Current
   values are included when inside the intervals.
4. Click **Calculate surface**. Progress is displayed; **Cancel calculation**
   stops after the current equilibrium solve. Camera and motor controls continue.
   Closing the review window or pressing Escape also requests cancellation.
5. Drag the graph to rotate it. The orange star and numerical readout identify
   the lowest valid sampled J, k₂ and selected constant. Boundary minima are
   flagged. Invalid equilibria are missing cells with reasons in the exported
   data, never zero-valued minima.
6. Optionally click **Use minimum in parameter fields**, then **Apply to
   simulation** in the main window. The first click only fills k₂/r/b; it does
   not change the model. The explicit Apply changes virtual stiffness while
   preserving the current pose and velocity. It sends no physical motor command.
7. **Save surface…** writes a surface PNG, CSV with every grid sample and error,
   and JSON with parameters, exact observations and image/model hashes. These
   exports remain separate from the combined pose + 1D sweep export.

The optional **Edit exponential stiffness profile (advanced)** controls under
**Fit / capture** let you edit r and b directly. The applied-parameter line shows
acknowledged k₂, d₂, r and b. The normal 1D sweep then holds the applied r/b fixed.
The normal **Apply selection** restores the profile captured by that 1D sweep,
so its selected k₂ is not accidentally combined with a different profile.

Each surface allows 3–31 requested samples per axis (up to 32 after including a
current value). Software bounds are k₂ 0.001–10, r 0.5–1.5 and b 0–3. These bounds
are not evidence that every combination gives a valid or physically appropriate
model. The ranges used, number of valid samples and failures are exported.

The lowest sample is conditional on this pose, grid, points, scale, mapping and
cable offsets. It is not a guaranteed global optimum or a uniquely identified
material stiffness. Refine the grid and compare multiple held poses before
adopting a profile. Static sweeps do not identify damping.

#### Installation and verification

This is a workstation update; runtime protocol remains 0.7.0. An already-deployed
0.7.0, 0.7.1 or 0.7.2 does not need laptop redeployment. Older installations need
`python3 setup.py deploy` before check/start. Settings, calibration, model XML
and run data are preserved, with backup/rollback supplied by the installer.

Verification uses recorded images, synthetic known-parameter poses, native Qt
controls and simulated links. It checks default 1D equivalence, both surface
axes, minima, invalid cells, cancellation, frozen provenance, explicit Apply,
exports, launch recovery and retained shutdown workflows. No physical hardware
was operated.

### Lab 0.7.2 release notes

### SpiRob Lab 0.7.2 — stable jogging, precise point placement and compact layout

#### Jog controls stay in place

The previous jog jump was reproduced: disabling the focused jog button at motion
start moved Qt focus to a control at the top of the shared scroll area, scrolling
from the bottom back to zero. The whole-window scroll area is now removed.
Jog controls have a fixed page beneath the camera, and focus moves to the fixed
Stop / Hold button when the clicked jog becomes temporarily unavailable.

Open **Jog / rest**, set the step and speed, then use either cable's **− Step**
or **+ Step**. Wait for holding feedback before another click. The selected tab,
camera and button positions remain in place during command/status updates.

#### Zoom stays fixed while placing points

1. Open **Inspect / place points…** or capture a manual pose.
2. Use the image toolbar's zoom rectangle or pan tool to inspect the joint.
3. Click **Place selected** to leave the navigation tool while retaining its
   zoom/pan. Select the correct point row, then click the physical feature.
4. Continue selecting rows and placing points at the same zoom. Coordinate
   edits, inclusion changes and point resets also keep the current viewport.

**Fit view** explicitly resets the view. **Full frame** chooses whether that fit
shows the complete image or the available curve/points. A new capture resets
the viewport and navigation history for its new image. Toolbar Home/Back/Forward
continue to work after point edits. Resetting points alone does not reset zoom.

The point table keeps its scroll position during edits. Its default columns
show the point identity, physical coordinates, paired distance and source.
Enable **Show model coordinates and residual components** to reveal the remaining
columns. The selected point's x/y fields sit directly below the table.
Automatic tracking controls are under **Apply / sweep** and **Image spacing**;
manual mode shows its stationary-pose confirmation and sweep action.

#### Window organization

| Area | Controls |
|---|---|
| Fixed top bar | Connect, Enable at rest, Stop / Hold, Disconnect and rest confirmation |
| Viewer | Separate Camera and MuJoCo backbone switches; Inspect / place points |
| Motion | Mean/difference or independent absolute lengths and speeds |
| Jog / rest | Setup enable, jog step/speed, per-cable steps, rest declaration |
| Lengths / timing | Physical/model cable telemetry and optional timing details |
| Session / data | Session duration, motion envelope, recording and pending-run review |
| Fit / capture | Measurement mode, k₂/d₂, sweep interval and pose capture |
| J / k₂ plots | Live image-error history and the frozen-pose sweep |

Sweep selection and export buttons remain below the right-hand tabs. Drag the
divider between the viewer and analysis areas to change their widths. The
camera and motor controls do not scroll away. Only the fit form may scroll on
a smaller window. Changing status messages uses fixed-height regions with full
text in tooltips, so it cannot push nearby controls around. The model stroke
and base label remain readable at the smaller viewer sizes.

Native clicks were checked at 1280×720, 1366×768 and 1920×1080, including 24 jog
cycles with moving/holding status changes and actual image-toolbar zoom/pan
followed by precise point placement. Manual sweep/export, off-curve calibration,
independent view switches and shutdown/recovery UI regressions pass. Recorded
images and simulated links were used; no physical rig was operated.

This workstation update retains runtime protocol 0.7.0. An already-deployed
0.7.0 or 0.7.1 installation does not need laptop redeployment. Older releases
need `python3 setup.py deploy` after the cumulative installation. Local settings,
calibration, model and recordings are preserved; the installer provides a backup
and rollback command.

### Lab 0.7.1 release notes

### SpiRob Lab 0.7.1 — independent camera and backbone switches

The combined setup-preview switch is replaced by two separate switches at the
top of the viewer: **Camera: ON/OFF** and **MuJoCo backbone: ON/OFF**.

| Camera | Backbone | Before Connect |
|---|---|---|
| OFF | OFF | Neither view is displayed; no camera or motor session is opened. |
| ON | OFF | Camera setup preview, with image measurements when available. |
| OFF | ON | Local MuJoCo reference on a plain background; camera stays closed. |
| ON | ON | Camera with the MuJoCo reference overlay for alignment. |

Neither switch starts the motor-session timer. **Connect** still starts the run.
Camera defaults to OFF on launch; backbone defaults to ON. The standalone
reference is fitted to its viewport for visibility. Once the camera is open,
the overlay uses the saved native-pixel alignment and scale. No calibration is
changed by toggling either view.

Before Connect, Camera OFF closes the setup camera. Backbone OFF hides the red
curve, red joint/base marks and correspondence lines, while the camera can keep
running. Switching the backbone alone opens no SSH connection or camera lease.
Both display choices are preserved when Connect transitions from setup preview
to a motor run. Disconnect closes the run, turns Camera OFF and keeps the
backbone choice. Camera failure also leaves the local reference available.

During a motor run, the switches independently show or hide the two views.
Camera acquisition, feedback-freshness checks, MuJoCo calculations and analysis
continue even if a view is hidden. The text below the switches explains this.
Use **Disconnect** to close acquisition and end the motor run. Hidden video
does not disable stale-data protection or change motor commands.

Before Connect the backbone is explicitly labelled **reference**. It has no
measured motor inputs and cannot produce a physical J or stiffness sweep. Base
picking requires Camera ON and a fresh image. A captured manual analysis and
pose export still contain their complete image/model evidence regardless of
which layers are currently visible in the live viewer.

This is a workstation UI correction. The laptop runtime protocol remains
0.7.0; deployment is unnecessary if 0.7.0 is already installed and deployed.
The cumulative update also supports older published releases; those users
should run `python3 setup.py deploy` after installing, as in the supplied
installation command. Local settings, calibration, model and data are retained.

Checks cover rendered layers, all four combinations, no-camera reference,
camera-only setup, setup-to-Connect ownership, hidden-view freshness checks,
disconnect and camera-open failure. Recorded/synthetic inputs and fake links
were used; no physical hardware was operated.

### Lab 0.7.0 release notes

### SpiRob Lab 0.7.0 — independent lengths and two analysis modes

This release separates pose analysis from automatic vision. It also makes
absolute cable-length control available as an analysis motion mode, alongside
mean/full-difference control and the separate rest-setting jog controls.

#### Independent cable lengths

After Connect, enable the motors and declare the physical rest as usual. Under
**Analysis motion control**, select **Independent cable lengths**.

- Enter **Target length [mm]** for each cable. At 220/220 mm rest with the
  default travel setting, each target is constrained to **150–290 mm**.
- Enter **Speed [mm/s]**. **Same speed for both motors** starts checked: cable
  1's speed is copied to cable 2. Uncheck it to set the speeds independently.
  Each speed is 0.05–5 mm/s.
- **Move cable 1 only** or **Move cable 2 only** moves that cable while the other
  holds. **Move both to selected lengths** submits both targets and speeds in
  one command. Both endpoints/speeds are checked before either target is written.
- Stop / Hold, feedback checks, travel bounds, reference requirements, command
  expiry and the disconnect/watchdog shutdown sequence remain active.

Independent mode constrains each cable to the displayed absolute range. Thus
150/290 mm is allowed at the default per-cable range even though its full
difference is 140 mm. The separate **Difference-mode limit |L₁−L₂|** constrains
mean/difference commands. Its selected setting also defines the shared travel
envelope `rest ± max(70, difference_limit/2)` mm. With a selected difference
limit of 220 mm, the per-cable envelope becomes 110–330 mm for 220 mm rests.
These are configured software limits, not a measured mechanical rating.

The motor protocol commits the two targets in sequence; this does not promise
perfectly simultaneous starts or arrivals. Each selected speed remains an
individual speed request. MuJoCo receives the measured encoder-derived lengths,
with the established mapping, rest subtraction and fixed cable offsets. It
does not assume that a commanded endpoint has already been reached.

**Show setup jog / rest controls** remains the separate panel for preparing and
declaring physical rest. Its jog speed is independent of analysis target speeds.

#### Manual points — no image processing

1. Select **Measurement mode → Manual points — no image processing**. Camera
   delivery and the MuJoCo backbone continue; no segmentation, centreline fitting
   or optical-flow tracking is requested in this mode.
2. Move using either cable-control mode. Hold the physical robot still, then
   click **Capture pose + place points for k₂**. A frozen frame is paired with
   its measured cable inputs. A separate equilibrium model is calculated at
   those captured inputs; the live simulation is not reset.
3. In the editor, choose **Joints + tip** or **Element centres**. Select each row
   and click the corresponding physical point on the image. Place at least four
   identifiable points, preferably spread over the visible body. You may place
   more. Unplaced points are omitted; there is no requirement to fill every
   joint through the tip, no curve-distance threshold and no texture test.
4. Check **The physical SpiRob was stationary in this captured frame**, then
   click **Sweep k₂ using these manual points**. This confirmation replaces
   automatic visual settling detection. It does not override invalid encoder
   data or a moving cable capture.
5. After completion, use **Save pose screenshot + J + k₂ sweep…** in the main
   window. The image, manually measured points, red equilibrium model,
   correspondence lines, J and sweep all use that one frozen capture. The live
   camera may move on without altering it. **Capture current frame** starts a
   new placement for the next pose.

The green line in a manual export joins selected points for display. It is not
an extracted centreline; J uses the exact named points only. The positions are
never tracked or replayed onto later frames. Four points are a software minimum,
not a guarantee of parameter identifiability or placement accuracy. A single
pose still cannot identify damping.

The capture button is available without a valid automatic curve or an
automatically settled visual score. An explanation is always shown near it.
To perform a valid static sweep, the captured inputs must be fresh, referenced,
time-bracketed encoder samples held for two seconds. The user must also identify
at least four points and confirm a stationary physical pose. Setup preview can
capture an image, but cannot supply an encoder-based J before Connect/reference.
If a requirement is missing, the editor states it and offers a new capture.
Time spent placing points does not invalidate an otherwise valid frozen capture.

#### Image estimation — live green backbone

This mode retains automatic extraction and the previously applied image joint
calibration/tracking. A separate worker processes images with one waiting frame,
so expensive extraction does not block the live camera reader or MuJoCo stepping.
Old queued images are replaced rather than accumulating delay.

A vision result is paired with the model geometry captured for that exact image
time. It is never scored against the newer model state or drawn over a different
image. A valid measured pair stays visible briefly while the next measurement
is calculated. The readiness text shows its frame number and age. The latest
measured pair can be frozen for analysis for up to five seconds; this is a
historical paired capture, not a stale measurement claimed to describe new video.

The readiness line explains missing extraction, unstable image points, moving
encoder inputs, model settling, or waiting for changed settings. If image
features cannot be measured reliably, switch to Manual points mode. Automatic
vision can still fail on occlusion, ambiguous features, an unsuitable fixed ROI,
or camera/lighting changes; asynchronous processing cannot repair those pixels.

When encoder-based prediction is unavailable, the window labels the visible
backbone **Reference backbone only**. It is not presented as a valid live
prediction and is not used for a scored sweep. The separate camera setup preview
remains available before Connect without starting a motor session timer.

#### Install and verify

Close SpiRob Lab, install the supplied update, then run:

```bash
python3 setup.py deploy
python3 setup.py check
bash start.sh
```

Deployment is needed because absolute paired commands now support two speeds.
The camera/runtime version check is updated to 0.7.0. Published 0.5.0, both
0.5.1 updates, 0.6.0 and 0.6.1 are accepted by the cumulative installer. Local
settings, XML/calibration, recordings and generated root checksum reports are
preserved; changed source is checked before any replacement and a rollback
backup is created. The established end-of-run Save/Discard/Later and interrupted
run recovery behavior remains in effect.

Verification uses recorded images, offscreen Qt, synthetic camera feeds and the
actual controller with simulated drives. Tests include independent endpoints and
speeds, both-target validation, Stop/Hold and all 11 shutdown/session scenarios;
manual sweep/export with image processing disabled; delayed-vision/model frame
pairing; and recovery of automatic settled scoring under slow vision. No physical
hardware was operated. Verify the new controls and manual point identities on
the rig before collecting accepted experiment results.

### Lab 0.6.1 release notes

### SpiRob Lab 0.6.1 — manual curve correction and length matching

The 15 px rejection assumed the automatic centreline was correct. That was the
wrong assumption for correcting extraction errors. The inspector now accepts
your exact physical coordinates without projecting them onto that curve.

#### Correct the physical backbone

1. Start **Camera + MuJoCo setup preview** before Connect, or hold a connected
   pose. Open **Inspect joint / element points…**. A green automatic curve is
   no longer required to open the inspector.
2. Select **Joints + tip**. Select a joint row, enable **Click image to place
   selected physical point**, and click the physical hinge centre. Verify all
   visible joints through the tip, particularly joints 2 and 3. Unavailable
   proximal joints can remain unplaced. Use the image features, not the red
   model, to identify each joint. Table order defines joint identity.
3. Leave **Keep joint-to-joint distances fixed** and **Also use verified points
   for J / k₂ sweep** checked. Click **Apply joints to live view + J**, or
   **Apply joints + save setup for next run**. The solid green polyline joins
   your points exactly. The former image trace is only a grey dashed reference
   in the inspector. There is no distance-to-automatic-curve rejection.
4. On subsequent frames, image flow tracks these joints. The rigid option
   constrains adjacent distances to the lengths measured from your clicks.
   No red model geometry or stiffness value determines the tracked green points.
   If a point is occluded, lacks image texture, leaves the image, or no longer
   satisfies the image/length checks, J pauses. **Capture current frame**, place
   the visible joints and Apply again. It will not silently reuse old coordinates
   or fall back to the incorrect automatic curve.

Keep the camera fixed and motion in the calibrated plane. Image tracking can
drift or fail; inspect the overlay at each held pose before accepting J. The
frozen manual coordinates are exact user measurements, but later image tracks
are estimates. Element centres can also be placed and tracked; their distances
are not constrained as rigid links.

Saving setup retains small 41×41 grayscale image references around the points,
as well as the point coordinates and link lengths. A later session searches for
unambiguous matches near that calibration. If the pose/camera changed too much,
or the features are ambiguous, capture and apply a fresh placement. Old saved
0.6.0 profiles keep their previous behavior until you reapply joints with 0.6.1.

#### Match MuJoCo backbone length to the physical robot

Use an unobstructed, resting, nearly straight pose with a fixed camera.

1. Open **Alignment / cable mapping…**. **Pick physical base in video** sets
   j_001. Adjust **Image rotation [degrees]** to align the resting direction.
2. After applying the physical joints, click **Match model length to calibrated
   physical joints**. It divides the sum of clicked adjacent link lengths in
   pixels by the sum of those same model link lengths in metres.
3. Click **Apply + save setup**. The selected base stays fixed while scale
   changes. Keep this calibration fixed while comparing deformations and k.

You can also directly edit **Image scale [px/m]**: increase it to lengthen the
red backbone and decrease it to shorten it. A 10% scale increase produces a 10%
longer overlay. For matching corresponding lengths,
`new scale = current scale × physical pixel length / current model pixel length`.
Measure summed joint-to-joint lengths, not the end-to-end chord of a bent robot.

This is camera projection calibration. It does not change XML segment lengths,
cable rests, actuation limits or stiffness. Uniform image scaling cannot repair
incorrect relative segment dimensions, perspective or out-of-plane bending.

#### Frozen pose, J and sweep

For a settled connected capture, **Apply joints + sweep this frozen pose** uses
those exact corrected coordinates, that image, and its captured encoder inputs.
Then use **Save pose screenshot + J + k₂ sweep…** in the main window. The green
curve, joint table, connecting lines, J and k sweep share that measurement.
Setup preview has no encoder-based J; after Connect, enable/reference and wait
for a valid settled comparison. If initial automatic extraction failed, apply
the joints first and wait for tracking to produce a settled comparison.

#### Installation and checks

Close SpiRob Lab and install the provided update using `install.py`, then run
`python3 setup.py deploy`, `python3 setup.py check`, and `bash start.sh`.
Published 0.5.0, both 0.5.1 packages and 0.6.0 are supported. User settings,
calibration, model and recorded data are preserved. Source checks run before
replacement; a rollback backup is created. Mutable root-level release reports
are not installation prerequisites.

The new regression test is `tests/verify_v061.py`. It checks >15 px corrections,
exact frozen J/sweep/export, image-only rigid tracking, saved-image reacquisition,
tracking loss, placement with no automatic curve, and fixed-base scale matching.
Existing recorded science, dynamics, 0.5.0, 0.5.1 and 0.6.0 checks also pass.
No physical hardware was operated to prepare this update.

### Lab 0.6.0 release notes

### SpiRob Lab 0.6.0

This update adds physical joint calibration, camera setup before Connect, longer
sessions, configurable full-difference limits, and a combined pose/sweep capture.

#### Before Connect

1. Click **Camera + MuJoCo setup preview**. The real camera opens through the
   established SSH arrangement. Motors are not opened and the run timer has not
   started. The red curve is explicitly the unloaded XML reference pose, not a
   prediction based on encoder feedback. J and k sweeps become available in a
   connected, referenced, settled run.
2. Open **Alignment / cable mapping…**, pick the fixed joint-1 base, and adjust
   rotation if needed. The base marker is distinct from joint 2.
3. Open **Inspect joint / element points…** when the green curve is available.
   Select **Joints + tip**, select a table row, tick **Click image to place selected
   physical point**, and click that physical joint. Repeat for joints that need
   correction, including joints 2 and 3 if visible. Keep point identities ordered
   from base to tip; a hidden proximal joint can remain unavailable.
4. Leave **Keep joint-to-joint distances fixed** and **Also use verified points
   for J / k₂ sweep** checked. Click **Apply joints + save setup for next run**.
   The buttons are in the inspector's right panel, below the point table.
5. To fix virtual/physical length, reopen **Alignment / cable mapping…**, click
   **Match model length to calibrated physical joints**, then **Apply + save
   setup**. It compares the sum of corresponding link lengths, not the straight
   base-to-tip distance of a bent robot. The picked base stays fixed. Scale is
   retained until explicitly changed; it is not refitted during a k sweep.
6. Choose **Session duration** (10, 20, 30, 45 or 60 min) and **Maximum |full
   difference|** before Connect. Click **Connect** when ready. The setup capture
   closes before the motor session starts; the camera may briefly reopen.

#### What the joint calibration means

Clicks are projected onto the measured green curve (maximum cross-track distance
15 px). Rigid mode stores the distance between each adjacent pair of visible
joints, including the final joint-to-tip interval. Every subsequent image follows
that same chain of fixed pixel distances backwards from its measured tip. The
model pose and k do not determine green point placement.

These are **estimated joint positions**, not independently detected hinges.
Fixed projected lengths assume planar motion and a fixed camera. An incorrect
curve, occlusion or out-of-plane motion can invalidate them. If a scored joint
cannot fit within the visible curve, J pauses; it does not silently drop that
joint. Include at least four scored points and place every visible joint from
the first included part of the chain through the tip. Hidden proximal joints may
be omitted. Excluding an interior joint from J retains it in the rigid chain.

The original curve-sample objective is preserved until placement is applied
with scoring checked. Element-centre mode retains the older arc-spacing method:
centre-to-centre distances across a hinge are not rigid link lengths. Switching
point definitions changes J's meaning; do not directly compare those scores.

#### Motion and duration controls

The default remains 10 minutes and a 70 mm maximum full difference. A selected
limit can be raised as far as the shorter configured cable rest length: **220 mm
for the current 220/220 mm rig**. Set it before connecting; it is fixed for that
run. Both the session coordinator and motor driver validate it.

For a selected maximum difference B, each cable endpoint must also remain within
`rest ± max(70, B/2)` mm and be positive. At B=220, mean=220 and full difference
220, the endpoints are 330 and 110 mm. Changing the mean can therefore reduce the
available difference. The selected limit is a software envelope, not a mechanical
rating. Speed remains 0.05–5 mm/s; unreferenced setup jog bounds, feedback checks,
Stop / Hold, watchdogs and torque-release handling remain in effect.

The Windows capture duration ceiling now covers a full hour. Each connected run
still ends at its selected duration. A setup preview has no experiment timer; it
closes if its workstation lease disappears. Longer sessions do not extend the
separate explicit video-recording cap of 60 seconds / 250 MiB.

#### Save a pose with J and k sweep

For existing applied joints: hold a connected pose until settled, choose the k₂
range, and click **Freeze settled pose + sweep k₂**.

To correct joints on that exact captured pose: open the inspector while settled,
place the physical joints, then click **Apply joints + sweep this frozen pose**.
The sweep uses this captured image and its encoder inputs, even if the live
camera subsequently changes. Changing camera alignment or cable mapping after
capture requires another capture.

After the sweep, click **Save pose screenshot + J + k₂ sweep…** in the main window.
For a chosen filename `pose.png`, the export contains:

- `pose.png`: camera image with green curve/joints, red MuJoCo curve/joints,
  corresponding-point lines, captured J, and the same-pose k₂ sweep.
- `pose_frame.png`: original decoded camera image without annotations.
- `pose_joints.csv`: physical/model positions, distances and inclusion status.
- `pose_sweep.csv`: sampled k₂, J and any rejected equilibrium values.
- `pose.json`: frame identity/hash, encoder inputs, camera/joint calibration,
  captured parameters, point geometry and sweep results.

The red curve and its J use k₂ **at capture**. The graph identifies the lowest
sampled J and its k₂ separately. Selecting a best k does not silently repaint the
captured model as if it had been the live prediction. Explicit exports remain
separate from the run's Save / Discard decision.

#### Installation and verification

Close SpiRob Lab first. Install `spirob-lab-v0.6.0-update.zip` using its installer,
then run `python3 setup.py deploy`, `python3 setup.py check`, and `bash start.sh`.
The update supports published 0.5.0 and 0.5.1 sources, including both 0.5.1
installers. Local rig settings, scientific configuration, calibration, recorded
data, previous generated reports and the external controller repository are
preserved. Source edits are checked before replacement; replaced files are
backed up. Release reports are under `release_metadata/v0.6.0`.

Recorded-image, geometry, offscreen UI, HTTP, simulated-driver, shutdown and
installer checks are documented in VERIFICATION.md. No physical rig was operated
while preparing this update. The end-of-run Save / Discard / Decide later and
interrupted-run recovery behavior from 0.5.1 remains active.

### Lab 0.5.1 release notes

### SpiRob Lab 0.5.1

Install over 0.5.0. Disconnect and confirm motor shutdown, then close the app
before installing and deploying. The installer checks source hashes, backs up
changed files and prints a rollback command. Settings, calibration and data remain.

#### Recover the backbone

1. Connect, establish physical rest, Enable at rest, and hold the cables still.
2. Open **Alignment / cable mapping…**. If needed, **Load supplied image alignment**
   then **Apply setup**. This preserves the selected cable mapping.
3. **Pick physical base in video**, click the fixed joint-1 anchor, then **Apply setup**.
4. Check the result and **Apply + save setup** for the next launch.

Projection edits preserve the simulated pose and time. Missing image measurements
or invalid scoring correspondences pause J while the independent model continues.
Initialization uses held encoder inputs. Stale input, missing time bracketing or
invalid physics still pause the prediction with a reason. An entirely off-image
setup is rejected before Apply.

Your uploaded run reports clean motor/camera shutdown but does not contain the
workstation analysis log or alignment. These code failure paths were reproduced;
the exact trigger on the rig remains unconfirmed.

#### Keep or discard after the run

Disconnect, window close, faults and timeout stop hardware first. Then choose:

- **Save:** keep collected motor/analysis logs and explicitly recorded images.
- **Discard:** remove only this pending run after confirmed motor/camera shutdown.
- **Decide later:** keep the run pending. Closing the question does the same.

Preview stays in a bounded memory buffer. **Start recording** explicitly collects
footage under the cumulative 60-second / 250-MiB cap. Save cannot recreate
unrecorded video. Inspector and sweep exports retain separate Save buttons and
are outside run discard.

A crash, forced kill or power loss cannot show a question. Written files remain
pending and are offered on the next launch. **Review pending run data…** retries
after an unavailable laptop or interrupted decision. Review opens no hardware.
Unconfirmed shutdown disables Discard. Saved and pending runs accumulate until
reviewed; unanswered runs are never removed automatically.

#### If a problem remains

Run `python3 setup.py diagnostics` and share the timestamped
`SpiRob_diagnostics_v051_….zip` from Downloads. It includes saved alignment and
bounded workstation/laptop logs, without images or credentials. It still collects
workstation diagnostics if the laptop is unreachable.

The Operating manual button contains the full workflow. Testing used recorded
images, simulated drives and synthetic cameras; the Windows/WSL rig check remains.

#### Installer revision 2

The earlier updater incorrectly required generated checksum and verification
files from a fresh 0.5.0 installation. Prior updates left older copies in place.
Revision 2 preserves those local files and puts the 0.5.1 release reports under
`release_metadata/v0.5.1/`. Application-code checksum checks and backups remain.
Use `spirob-lab-v0.5.1-update-r2.zip` and its matching extracted folder; no force
flag or manual deletion is needed. This changes packaging only, not the runtime.

### Lab 0.5.0 release notes

### SpiRob Lab 0.5.0

This update is for a working 0.4.0 installation. Disconnect and confirm motor
shutdown, then close the window before installing and deploying. The updater
checks source hashes, backs up changed files and prints its rollback command.
It preserves your rig settings, original scientific config, calibration, model
and all existing recordings. Saved display preferences use `lab.local.json`.

The Operating manual button contains the complete updated instructions.

1. Pick Light or Dark at the top right.
2. Connect and answer Save this run? No is suitable for the first alignment check.
3. Establish physical rest. Open Alignment / cable mapping. Pick the fixed
   physical joint-1 base, then Apply. Check scale/rotation using known geometry.
4. Select the swapped physical-to-MuJoCo cable mapping if a small individual
   movement demonstrates opposite virtual bending. Apply while holding. Save
   the setup after verification. Do not alter physical motor signs to correct
   the overlay.
5. Read physical demand, physical encoder length, model demand and model actual
   tendon length in the table. The model target follows encoder displacement.
6. In the inspector, correct physical point identities, then Use placement in
   live view. These become tip-relative spacing estimates along new image curves.
   Enable the optional J/sweep checkbox only after verifying the correspondence.
7. Set the k₂ interval and grid size, freeze a settled pose and sweep. The lowest
   sampled J/k₂ is selected; Apply sweep selection changes the simulation and
   displays acknowledgement. Save sweep writes PNG, CSV and JSON only on request.
8. Disconnect and inspect the saved/discarded outcome. No runs are removed only
   after confirmed shutdown; earlier saved experiments are never selected.

Saved setup is fixed across deformations. A transferred landmark profile is an
estimate, not a joint detector. The software cannot determine your physical base
or cable wiring without the short rig check. Recorded-image and simulated-drive
checks passed; no real Windows/WSL camera or physical motor was tested here.

### Lab 0.3.1 release notes

### SpiRob Lab 0.3.1 — preview and recording repair

#### What the uploaded evidence establishes

| Session suffix | Acquisition result | Saved JPEG data (decimal MB) |
|---|---|---:|
| bf7257 | Camera request timed out before motor connection; final capture file has zero frames. The immediate camera-stop acknowledgement was incomplete. | 0 |
| 246c06 | WSL failed to atomically replace run.json on the Windows filesystem. | 989.09 |
| c6e1fe | Acquisition ended normally, although the comparison window had stopped updating. | 477.52 |
| b1a8af | WSL failed to atomically replace run.json on the Windows filesystem. | 687.43 |

The three sessions with motor connections report worker exit and disable acknowledgements for both motors. Their referenced encoder lengths were exactly 220 mm for both axes throughout the supplied samples. Camera delivery was approximately 22 frames/s. These are software acknowledgements and encoder records, not an independent physical observation.

The two complete analysis logs produce model overlays for just under two seconds, then cease comparison records. The code returns a NumPy Boolean from the first completed virtual-settling window. Python's JSON encoder rejects this value. The surrounding error handler does not log that exception in 0.3.0 and replaces the display update with an error that the stale-image status then hides. We reproduced this deterministic code defect. Its timing matches the supplied logs; the original exception itself was not retained.

The PermissionError on run.json replacement is explicit in two run logs. Repeated Windows-side reads of that file while WSL replaces it create a plausible sharing conflict. Other external file readers cannot be ruled out from these logs alone.

#### Changes

- Convert the settled result to a native Python Boolean before JSON logging.
- Fetch and decode video in a separate reader; analyse only the latest available frame. A slow or failed comparison does not stop video delivery. Stale or unavailable analysis has no valid stiffness score.
- Display the image associated with each model overlay. If analysis falls behind, display live raw video without an old overlay. Never transfer an old model curve to a different camera frame.
- A bounded JPEG memory buffer (at most 90 frames and 32 MiB of JPEG payload) supplies previews. Total process RAM includes decoded images and models in addition to this buffer.
- Connect saves small metadata and telemetry logs but no JPEG images. Start recording explicitly saves frames with timestamps; Stop recording ends saving while preview continues.
- Recorded JPEG payload is limited to 250 MiB and 60 seconds of cumulative recording time per session. A limit or low free disk space stops recording, not preview. Disk write failures are reported. Metadata and motor/analysis logs are additional. The existing ten-minute total session limit still applies.
- Camera alignment, JPEG quality 95, full image resolution and the scientific fitting method are unchanged. Recorded host-arrival timestamps are not sensor exposure timestamps.
- Transfer clock/reference metadata once over authenticated HTTP instead of reading run.json for every preview. Save state on phase changes, not five times a second. Retry transient run.json sharing failures three times at 20 ms intervals; persistent errors still end the session.
- Allow three seconds for the initial camera start request; normal status calls remain bounded. Camera-open failures remain visible and do not silently enable motors.
- Keep the existing motor controller, command limits, heartbeat and shutdown behaviour. Move requires fresh displayed video and referenced motor feedback; it no longer requires a successfully serialized model comparison.
- `python3 setup.py diagnostics` gathers the latest four laptop session logs and workstation logs into Downloads/SpiRob_diagnostics_v031.zip. No image, token, private-key or rig.local.json files are collected. Large logs are truncated, so this is a diagnostic subset, not a scientific dataset.

The installed camera addon and motor repository are reused without modification. The camera adapter supplied in this update is deployed into SpiRob_Simple_Runtime.

#### Install on the Ubuntu workstation

Close the current live window and confirm its motor shutdown result. Stop any older Terminal A camera service. Save the update ZIP in Downloads, then run:

```bash
unzip -n "$HOME/Downloads/spirob-lab-v0.3.1-update.zip" -d "$HOME/Downloads"
python3 "$HOME/Downloads/spirob-lab-v0.3.1-update/install.py" --project "$HOME/Research_Work/SpiRob_Analysis/spirob-lab"
cd "$HOME/Research_Work/SpiRob_Analysis/spirob-lab"
python3 setup.py deploy
python3 setup.py check
bash start.sh
```

Run commands separately and stop on an error. No dependency reinstall, Git operation or configuration import is needed. The installer checks original source hashes, backs up replaced files and refuses to overwrite unexpected edits. rig.local.json, config.json, calibration, data and existing logs are untouched. The installer prints the backup path and rollback command. If the WSL camera key lease has expired, run `python3 setup.py unlock` before starting.

#### First hardware verification

1. Connect with motors disabled and observe the live video for 30 seconds. The recording label should say Preview only and show zero recorded bytes.
2. Check physical rest, then Enable at rest. Hold for another 30 seconds without commanding movement. The video should remain live when the model reaches its settled state. The stiffness score may still be unavailable if image tracking is unstable; that should no longer stop the video.
3. If both remain responsive, optionally make one full-difference 2 mm move at 1 mm/s: targets 221 and 219 mm at mean 220 mm. Return to full difference zero, then disconnect.
4. Leave recording off for this first check. Later, Start recording for a short interval, then Stop recording; the label shows duration and JPEG bytes saved.
5. If a failure occurs, disconnect, then run `python3 setup.py diagnostics`. Share the resulting small ZIP. Do not repeat the same failed run several times.

#### Verification performed here

- Reproduced NumPy-Boolean JSON failure, then serialized the settled transition successfully past the two-second boundary.
- Four original static RMSE values remain 7.293832, 6.391024, 4.860398 and 9.811050 pixels.
- Existing moving-backbone, static-damping invariance, parameter-change and stale-score checks pass.
- Synthetic camera: zero preview JPEG files; record byte and time caps; preview continues after recording stops; bounded memory-buffer accounting.
- Authenticated camera route and service-shutdown checks pass. Observer requests do not renew the coordinator lease.
- Injected slow/failing analysis: video continues to arrive independently.
- Existing simulated motor worker: normal moves, immediate Hold, disabled-command rejection, heartbeat loss, preview loss, camera failure and control-channel EOF all yield both-disable confirmations and worker exit. Explicit recording start/stop tested in the same session.
- Offscreen Qt: recorded demo, parameter changes, frozen sweep, arm/move/hold/record controls, stale gating and disconnect acknowledgement pass.

No physical hardware or Windows/WSL session was connected here. The first short hardware check above remains necessary. The updater does not delete your previous recordings.

### Motor bench length controls update

### Length sliders and paired starts — 3.1.0

This patch targets the Studio version with the contrast and serial-deadline
updates, **before** the optional intermittent-diagnostics patch. You do not need
to apply that optional patch first. Local configuration and research logs are
not part of this update. The existing communication fault latch is retained;
this change does not repair electrical corruption or ignore malformed replies.

#### Apply and inspect

Close Studio. Download `spirob-length-sliders.patch` to Downloads:

```bash
cd ~/Two_Cable_Motor_Setup/spirob-cable-studio
git apply --check ~/Downloads/spirob-length-sliders.patch
git apply ~/Downloads/spirob-length-sliders.patch
uv run app.py --demo
```

If `git apply --check` fails, stop and report it. Do not force the patch or
overwrite your local configuration.

In the demo: Connect → Enable at rest → Lengths. Try mean 0.220 m and difference
0, then difference +20 mm; targets become 0.230 and 0.210 m. Change mean to
0.180 m and targets become 0.190 and 0.170 m. Enter individual targets 0.240
and 0.200 m to see mean 0.220 m and difference +40 mm. The Live column follows
encoder feedback and is separate from the editable Target column.

Dragging a slider previews the resulting pair; release sends one paired move
when the checkbox is selected. Numeric edits require Move both cables. Equal
lengths and Copy live lengths change the preview only. While a move is active,
the pair controls wait for both drives to settle rather than queueing old edits.

Exit the demo, then start hardware mode:

```bash
uv run app.py
```

Re-establish the measured rest lengths. For an initial comparison use a small
feasible paired displacement and a low cable speed, so its motion lasts longer
than a serial transaction. Check that both motors move in the intended directions
and overlap in time. Inspect the displayed start-write request gap. It measures
host command timing, not the actual motor start times. A shared 9600-baud link
still has a transaction gap, normally tens of milliseconds; very short moves may
finish inside it. Do not interpret the change as a hardware synchronized start,
a common arrival time, or a fix for communication faults.

#### Record and publish the change
