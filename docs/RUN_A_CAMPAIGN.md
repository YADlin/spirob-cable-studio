# Running a campaign

A campaign is a scripted list of held poses (and the moves between them) that the robot runs
while the camera photographs each pose. It is how data for fitting is recorded.

**Safety.** Only scripted, simulated, approved campaigns run on the hardware, within the
motion limits in `rig/setup.json`. The fitting tool never commands the robot.

## 1. Before you start

- The Pi is set up and `uv run spirob-pi check` reports `"drive_hash_matches": true`
  ([SETUP_PI.md](SETUP_PI.md)).
- `rig/setup.json` holds the rest lengths and limits you want ([INPUTS.md](INPUTS.md)). The Lab's
  **Session / data → Cable references / limits…** dialog edits the same values.
- `octa serve` is not running on the Pi.

## 2. Connect and set rest

```bash
uv run spirob-lab
```

1. **Connect.** The Pi opens the camera, then the drives with torque off.
2. **Enable for setup jogs** if the cables need tensioning, jog, then **Declare rest here** when
   the robot is straight at its physical rest.
3. **Enable at rest.** All moves are now measured from the rest lengths.

**STOP — hold both** is always visible and holds both motors where they are.

## 3. Plan

Open **Plan / run campaign · review captured poses…**, then one of:

| Button | Makes |
|---|---|
| **Load plan…** | A saved plan from `plans/<date>/` (for example `plans/20261209/plan_difference_130.json`) |
| **Difference sweep…** | Evenly spaced poses between two cable-difference extremes |
| **Mixed / random…** | A seeded mix of difference, single-cable and independent two-cable moves |

`spirob-fit motion-plan` writes safe plans from the model ([FIT.md](FIT.md)).

## 4. Simulate, approve, run

1. **Simulate / review.** MuJoCo runs the whole plan: the backbone, the actual tendon lengths
   and any contact warnings. Nothing moves on the rig.
2. **Approve this simulated plan.** If the plan, model, mapping or motion settings change
   afterwards, the approval lapses and you simulate again.
3. Optional: tick **Record moves** to keep every frame and encoder sample of each move (needed
   to fit damping).
4. **Start approved campaign.** Each pose waits for stable encoders, then the photo is kept.
   The campaign ends with a simulated, reviewed return to its starting lengths at
   **Return [mm/s]**. STOP, faults, disconnect and timeouts abort without an automatic return.

## 5. Measure and keep

- **Measure centre line** finds the joints along the black strip on every held pose.
- **Measure recorded moves** does the same for every frame of the recorded moves.
- **Disconnect**, then choose **Save** or **Discard** for the run.

## Where it ends up

```
~/SpiRob_Data/runs/session_<id>/campaigns/campaign_<UTC time>_<id>/
  campaign.json        the plan, the Lab settings, the rig inputs it ran with ("rig"),
                       the fit parameters and a hash of every model file
  model/               a copy of the model folder in use (XML + meshes)
  poses/NNNN/          frame.jpg, snapshot.json (encoders), centreline.json, transient/
  centreline_summary.csv
```

Next: fit the model to it ([FIT.md](FIT.md)).
