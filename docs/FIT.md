# Fitting the model to the rig: `spirob-fit` (CMA-ES)

Fits the SpiRob MuJoCo XML to **recorded Lab campaigns**: the measured cable lengths are
replayed in batched MuJoCo-Warp rollouts on the PC GPU, and CMA-ES (the Lab's own
`src/spirob/analysis/cmaes.py`, batched), followed by a least-squares polish, adjusts the XML parameters
until the simulated landmarks match the measured ones. The fitted XML is scored on
**held-out campaigns**.

**Safety.** This package never opens a motor or a camera. It only reads campaign folders
through the Lab's `CampaignStore(..., recover=False)` (read-only). The robot runs only the
scripted, previewed, approved Lab campaigns, within the Octa limits.

## Setup

```bash
uv sync --all-extras      # once, from the repository root
```

Same physics versions as spirob-mjlab (mujoco 3.8.1, mujoco-warp 3.8.1, warp 1.14.0), so
the fitted XML behaves the same in the RL environment. The Lab uses the same MuJoCo.

## Joints without markers: the black centre strip

The 1 Dec 2026 print has a continuous black TPU strip down the middle of the white PLA
elements. `src/spirob/vision/centreline.py` follows it and places each joint at its fixed arc length (the
strip does not stretch: 233–236 mm measured against 235 mm in the model). On the 16 held
poses of 1 Dec 2026 it lands a median 1.2 px (0.8 mm) from the hand-placed joints, tip
included. The Lab uses it for held poses (**Measure centre line**) and recorded moves.

## Safe motion and the plans (from MuJoCo)

```bash
uv run spirob-fit motion-plan --profile-from <campaign>/joint_fit.json --out plans/<date>
```

One cable is shortened slowly in simulation with the other slack. The safe travel is where a
joint first reaches 90 % of its closing angle, or the links touch, minus 2 mm, the smallest over
the XML prior, ±2 %/joint stiffness tilts and any measured profile. On 4 Dec 2026: **24 mm per
cable** (limits 26–37 mm; 35 mm was run on 1 Dec without harm). The antagonist is paid out by the
length its path takes (equal to the pull within 0.001 mm on this symmetric body) + 3 mm, so the
two inextensible lines never pull against each other. It writes `plan_shared_D.json`,
`plan_single_cable.json` and `plan_validation.json` for **Campaign → Load plan…**.
Re-run it with `--profile-from` a stage-A `fit_report.json` once the real profile is fitted.

## Good agreement (validation campaign)

Landmark RMSE ≤ 2 mm, tip RMSE ≤ 4 mm, worst held pose ≤ 5 mm, moves RMSE ≤ 3 mm, and
validation/fit RMSE ≤ 1.3 (`fit.AGREEMENT`). Every fit report ends with GOOD or NOT YET.

## Before a camera-based fit: 720p calibration (on the rig, no motion)

Guided photos: `uv run python -m spirob.vision.calibration_capture --out <folder>` (camera only). Board:
`rig/calibration/checkerboard_9x6_25mm_A4.pdf`, printed at 100 %, glued flat on card.

1. **20 board photos at any height** (hand-held, above the actuators is fine): lens model.
2. **1–3 photos of the board lying flat on the breadboard**, any free area: where the camera
   is relative to the breadboard. No board is ever held at the robot's height.
3. **Strip heights** (measured, 8 Dec 2026): the visible strip top is 94 mm above the
   breadboard at the base and 86 mm at the tip. Every point is mapped at its own height.
   One plane at 90 mm instead costs up to 1.7 mm on a curled pose (synthetic test); a plane at
   the robot's mid-height (79–81 mm) about 4 mm at the base.
4. **Rest photo**: the robot at rest. Joints come from the black strip; the robot frame comes from
   the clamped base only (origin j_002, direction through j_002 … j_005), because a soft body need
   not rest straight (8 Dec 2026: an 8.7 mm sideways bow at the tip).
5. **Strip as ruler**: the breadboard plane is shifted along its normal until the rest strip
   measures its known length (245.2 mm). This absorbs small errors in card thickness and strip
   heights; more than ±10 mm is refused. On 8 Dec 2026: +4.45 mm (`--no-strip-scale` turns it off).
   The breadboard holes are not a usable ruler: they are deep, and the dark blob seen is their
   interior, so their spacing reads 2–5 % short depending on position.

```bash
uv run spirob-fit calibrate --board-images photos/board_*.jpg --pattern 9x6 --square-mm 25 \
    --table-images photos/table_*.jpg --board-thickness-mm 1.5 --strip-height-mm 94,86 \
    --camera-height-mm 515 --rest-image photos/rest.jpg --out rig/calibration/camera_720p.json
```

It prints the lens error (px), the camera height above the breadboard (compare with your tape
measure; the optical centre sits a few mm inside the lens housing), how well the breadboard
photos agree, the rest-landmark residual (mm), the strip length against the model, and the
ruler error. On synthetic photos of this geometry: 0.25 px, 515.0 mm, 0.1° / 0.6 mm, 0.18 mm,
−0.24 %, +0.06 %.

## Recorded moves (stage B input)

Tick **Record moves** in the campaign window before **Start approved campaign**. Every
frame and encoder sample of each move is kept beside its held pose
(`poses/NNNN/transient/`; ≤ 32 MiB per move, 1 GiB per campaign; the slow return is not
recorded; a failed recording never stops the campaign). Afterwards, **Measure recorded
moves** (or `uv run python -m spirob.campaign.transients <campaign>`) measures the marker dots on every
frame and writes `poses/NNNN/transient.json`, which `fit` reads automatically.

Camera frames reach the PC at the Lab's `poll_hz` (15 Hz), not the camera's full rate.

## Commands

```bash
# What a fit would use (read-only): poses, landmark points, camera map, noise, warnings
uv run spirob-fit check ~/SpiRob_Data/runs/<session>/campaigns/<campaign>

# Fit on C1, validate on C2 (split by campaign), stage A = held poses
uv run spirob-fit fit --fit <C1> --validate <C2> \
    --camera-calibration rig/calibration/camera_720p.json --out ~/SpiRob_Data/fits/<name> --version 0.2

# Then damping from moves, with the stage A result held fixed (fit in this order)
uv run spirob-fit fit --fit <C1> --validate <C2> --stage B \
    --fixed-from ~/SpiRob_Data/fits/<name>/fit_report.json --camera-calibration ... --out ~/SpiRob_Data/fits/<name>_B --version 0.2

# Pipeline check on synthetic campaigns from a known parameter vector
uv run spirob-fit synth-test --out ~/SpiRob_Data/fits/synth_A --stage A
uv run spirob-fit synth-test --out ~/SpiRob_Data/fits/synth_AB --stage AB --sequential

# 2 ms fitting step against the XML's 0.1 ms
uv run spirob-fit timestep-check

uv run pytest -q tests/identify
```

`fit` refuses campaigns whose camera map is the Lab's uncalibrated similarity map unless
`--allow-uncalibrated-camera` is given; the report is then labelled METHOD TEST ONLY.

## What is compared (agreed 1 Dec 2026)

* **Observable:** joint landmarks (j_002 … tip, or link centres from marker dots) in mm
  in the bending plane, via a lens + plane calibration.
* **Input:** the *measured* encoder cable displacement (not the commands).
* **Loss:** `J = w_s·mean_static ρ(|e|/σ) + w_d·mean_dynamic ρ(|e|/σ) + (prior + smooth)/N`,
  Huber ρ with corner 3σ, σ from repeated reference poses, w_s = w_d = 0.5.
* No tension term yet: nothing measures cable tension on the RMCS-2303 path.

## Parameters (stages)

| Stage | Parameters | Why |
|---|---|---|
| A | log(k_i/k_i^XML), i = 3…N; cable gain and offset per cable | held poses fix stiffness *ratios* and transmission |
| B | damping law τ_i = d_i/k_i = τ0·r_τ^(i−2) | needs moves (transient capture) |
| F | shared joint friction loss (optional) | independent held poses cannot see it; it mimicked stiffness in the synthetic check |
| C | cable kp (optional) | held shapes barely depend on it (bend 218.6→221.8° for kp 2.5e3→1e5) |
| R | routing moment-arm scale per cable (optional) | degenerate with the cable gain (bend ≈ travel/arm) |

Fixed: joint 1 (clamp), absolute k₂ (position control fixes only ratios), geometry, masses, limits.

## Outputs (in `--out`)

`spirob_robot_v<version>_<YYYYMMDD>.xml`, `fit_report.json`, `fit_report.md`,
`parameters.csv`, `convergence.png`, `validation_error.png`.

## Simulation details

* implicitfast integrator (MuJoCo-Warp has no full implicit), 2 ms step (checked: 0.04 mm
  from 0.1 ms in moves, 0.000 mm in held poses).
* Each world ramps from rest to its start over 0.8 s, then holds: a one-step jump of
  30+ mm made links collide and the simulation blow up.
* Rest length per candidate (moving the routing holes changes the straight-pose length).
* The lengthened cable is paid out by 50 mm (the Lab's slack-antagonist rule).
* Contact and constraint buffers are sized for self-contact in strong curls.

## Transient data (stage B input, planned Lab capture)

`poses/NNNN/transient.json` in a campaign folder: `{"mode", "motor": [{"t_s",
"displacement_mm"}], "frames": [{"t_s", "landmark_ids", "points_px"}]}`, times on the Pi
clock with the 0.1 s axis read skew corrected. See `data.load_transient`.
