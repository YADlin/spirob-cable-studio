# spirob_identify: live-to-sim identification (CMA-ES)

Fits the SpiRob MuJoCo XML to **recorded Lab campaigns**: the measured cable lengths are
replayed in batched MuJoCo-Warp rollouts on the PC GPU, and CMA-ES (the Lab's own
`lab/cmaes.py`, batched), followed by a least-squares polish, adjusts the XML parameters
until the simulated landmarks match the measured ones. The fitted XML is scored on
**held-out campaigns**.

**Safety.** This package never opens a motor or a camera. It only reads campaign folders
through the Lab's `CampaignStore(..., recover=False)` (read-only). The robot runs only the
scripted, previewed, approved Lab campaigns, within the Octa limits.

## Setup

```bash
cd lab/identify
uv sync
```

Same physics versions as spirob-mjlab (mujoco 3.8.1, mujoco-warp 3.8.1, warp 1.14.0), so
the fitted XML behaves the same in the RL environment. The Lab itself keeps mujoco 3.3.7.

## Joints without markers: the black centre strip

The 1 Dec 2026 print has a continuous black TPU strip down the middle of the white PLA
elements. `lab/centreline.py` follows it and places each joint at its fixed arc length (the
strip does not stretch: 233–236 mm measured against 235 mm in the model). On the 16 held
poses of 1 Dec 2026 it lands a median 1.2 px (0.8 mm) from the hand-placed joints, tip
included. The Lab uses it for held poses (**Measure centre line**) and recorded moves.

## Safe motion and the plans (from MuJoCo)

```bash
uv run python -m spirob_identify motion-plan --profile-from <campaign>/joint_fit.json --out ../plans/<date>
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

Guided photos: `lab/calibration_capture.py` (camera only; see its docstring). Board:
`lab/calibration/checkerboard_9x6_25mm_A4.pdf`, printed at 100 %.

1. Print the checkerboard (9×6 inner corners, 25 mm squares) and glue it flat on card.
2. Take 15–30 photos at 1280×720 from the Lab camera with the board held at different
   angles and positions, covering the **corners and edges** of the image (the distortion
   is extrapolated wherever the board never went).
3. One photo with the board lying flat **at the height of the marker dots**.
4. A photo of the robot straight at rest (`--rest-image`: joints from the black strip), or a
   campaign pose with manual joint points, or a JSON of points; same camera placement.
5. Optionally a ruler in the plane: two pixel points and the true distance.

```bash
uv run python -m spirob_identify calibrate --board-images photos/board_*.png --pattern 9x6 --square-mm 15 \
    --plane-image photos/plane.png --rest-campaign ../logs/runs/<session>/campaigns/<campaign> \
    --ruler 412,300,1015,302,150 --out ../calibration/camera_720p.json
```

It prints the lens reprojection error (px), the plane fit (mm), the rest-landmark
residual (mm) and the ruler error (%). On synthetic 720p photos: 0.19 px, 0.05 mm,
0.08 mm RMS, −0.01 %.

## Recorded moves (stage B input)

Tick **Record moves** in the campaign window before **Start approved campaign**. Every
frame and encoder sample of each move is kept beside its held pose
(`poses/NNNN/transient/`; ≤ 32 MiB per move, 1 GiB per campaign; the slow return is not
recorded; a failed recording never stops the campaign). Afterwards, **Measure recorded
moves** (or `python campaign_transients.py <campaign>`) measures the marker dots on every
frame and writes `poses/NNNN/transient.json`, which `fit` reads automatically.

Camera frames reach the PC at the Lab's `poll_hz` (15 Hz), not the camera's full rate.

## Commands

```bash
# What a fit would use (read-only): poses, landmark points, camera map, noise, warnings
uv run python -m spirob_identify check ../logs/runs/<session>/campaigns/<campaign>

# Fit on C1, validate on C2 (split by campaign), stage A = held poses
uv run python -m spirob_identify fit --fit <C1> --validate <C2> \
    --camera-calibration ../calibration/camera_720p.json --out results/<name> --version 0.2

# Then damping from moves, with the stage A result held fixed (fit in this order)
uv run python -m spirob_identify fit --fit <C1> --validate <C2> --stage B \
    --fixed-from results/<name>/fit_report.json --camera-calibration ... --out results/<name>_B --version 0.2

# Pipeline check on synthetic campaigns from a known parameter vector
uv run python -m spirob_identify synth-test --out results/synth_A --stage A
uv run python -m spirob_identify synth-test --out results/synth_AB --stage AB --sequential

# 2 ms fitting step against the XML's 0.1 ms
uv run python -m spirob_identify timestep-check

uv run pytest -q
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
