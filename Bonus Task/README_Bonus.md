# Bonus Task VI — Group B painting (six-point star, A, C, E)

## Task requirements and how they are met

| Requirement | Implementation |
|---|---|
| Four figures on **one A4 sheet** on a 15° inclined board | Landscape A4 (297 × 210 mm) on a 300 mm wide board whose low edge rests on the table on the robot side and rises away from the robot at 15° (as in the task photographs). One row: star, A, C, E, reading correctly for a viewer behind the robot (the board faces the robot). |
| Each figure **≥ 7 × 7 cm** | Star 70.5 × 81 mm (regular hexagram); A, C, E 70.5 × 78 mm. `bonus_generate_paths` asserts the 70 mm minimum. |
| Straight lines straight | Every straight stroke is sampled exactly on the line between its vertices at 1 mm spacing, and the IK holds the pen **tip** on each sample. In CoppeliaSim the measured tip stays within 0.2–0.5 mm of the planned contour. |
| Curves smooth | C is an elliptical arc (continuous tangent), re-sampled at equal 1 mm arc length. |
| Pen in the Mirobot pen holder | Pen modelled as a tool along flange Z; length `cfg.penLengthMm` (flange → tip). |
| Each figure a planned path, **no line drawn twice** | Star: one Euler circuit covering each of its 18 edge segments exactly once. A: legs as one stroke, then the crossbar. C: one arc. E: top bar, spine and bottom bar as one stroke, then the middle bar. Between the strokes of a figure the pen lifts 8 mm. Nothing is retraced: a retraced line lands slightly off the first pass and looks doubled. |

## Why the previous simulation could not do the task

1. **Wrong board.** The old plan floated the sheet 120 mm above the table
   (`boardCenterMm = [160 0 120]`). The real board's low edge is on the
   table and its top edge only ~55 mm high, so the old paths never tested
   the real geometry.
2. **The pen cannot be held normal to the board.** On a table-level
   board the arm has to fold down (J2 forward, J3 back). J5 is limited to
   [-200°, 30°], so the pen can never bend back to within **60°** of the
   forearm. With a 70 mm pen this makes much of the sheet unreachable
   with the pen normal to the paper, and a strict 6-DOF orientation
   target fails.
3. **Clamped IK.** The old damped least-squares solver clamped joints at
   their limits and used a handful of fixed seeds. It got stuck at
   J4 = ±180° / J5 = -200° and reported failure even for reachable points.
4. **Scene limits.** The CoppeliaSim model's J2/J3 intervals differ from
   the physical Mirobot, and `sim.getJointInterval` returns a cell array
   (the original crash).

## Solution

### Reachability analysis (what drove the design)

The minimum pen lean (angle from the paper normal) needed at test points
on the sheet, found with a constrained optimiser for different
flange-to-tip pen lengths:

| pen length | worst lean at the 10 test points |
|---|---|
| 70 mm  | 66° (centre of the sheet unreachable at ≤30°) |
| 90 mm  | 30° |
| 110 mm | 28° |
| 130 mm | 13° |

Clamping the pen in the holder so that its tip is **≈120 mm below the
flange** keeps the arm higher and the pen within ~11° of the normal over
all four figures. This is the single most important set-up parameter.

The reachable part of the board is a strip only ~110–130 mm deep
(measured radially from the base). A 2 × 2 grid needs ~170 mm, and fails
for every board position tested (55–130 mm). So the figures sit in one
row, 30 mm up the sheet.

Four ≥ 70 mm figures leave only ~17 mm spare on a 297 mm sheet. Instead
of spacing bounding boxes, the default `packed` layout spaces neighbours
by the true distance between their **strokes**: the star's side points,
the A's sloping legs and the C's round back nest into each other's empty
corners. Every neighbour pair, C–E included, gets the same 9.3 mm
stroke-to-stroke gap, with 4 mm sheet margins (equal box spacing would
give only ~3 mm).

The sheet frame (u = reader's right = base −Y, v = up the slope, n = out
of the paper) is right-handed. With u = +Y every figure came out mirrored.

### Planning pipeline

1. `bonus_generate_paths.m` — board and A4 geometry, figure paths,
   layout and all set-up parameters (`cfg`).
2. `bonus_build_motion_path.m` — one Cartesian block per figure: start
   25 mm above the paper, descend along the normal, draw each stroke
   (8 mm lift in a straight line between strokes), then lift.
3. `bonus_solve_path_ik.m` — per-sample IK with `fmincon` (SQP):
   tip position as an equality constraint, **pen within a 30° cone** of
   the paper normal, true joint limits as bounds, minimising
   lean² + 0.05·|Δq|² (as normal as possible, smooth joints), warm-started
   from the previous sample. Analytic gradients are supplied.
4. `bonus_plan_joint_path.m` — for each figure a multi-start search
   gives up to four distinct starting arm configurations, each is tracked
   through the whole figure, and the run with the least pen lean is kept.
   Moves between figures are joint-space moves at 25 mm height, checked
   by forward kinematics to stay above the paper.

Nominal result (board low edge 70 mm from the base axis): 1 628 samples,
pen lean 0–11.4°, largest joint step 2° per sample, closest joint frame
118 mm above the board. The plan also solves with the board placed at
55 mm (lean ≤ 9.4°) and 85 mm (lean ≤ 13.1°), so it tolerates ±15 mm of
board placement error.

## Simulation (CoppeliaSim)

Open `Mirobot joint space control.ttt` with the ZeroMQ remote API on port
23000, then in MATLAB:

```matlab
bonus_run_simulation
```

The script:

- disables the scene's legacy COM-port bridge and sets the joint intervals
  to the physical Mirobot limits (restored afterwards);
- aligns the mDH base frame to the scene from the J1/J2 axes (as in Task I);
- **adds the inclined board, the A4 sheet, the two support legs and a pen
  on link 7** to the scene;
- steps the simulation, reads the six joints back every step, computes the
  pen tip with the mDH model and **draws the ink on the paper** from that
  measured trace;
- reports the size, contour error and paper contact error for each figure,
  and saves the following to `evidence/`:
  - `bonus_group_b_paper_paths.png`: planned and drawn strokes on the sheet;
  - `bonus_coppeliasim_pen_path.png`: 3-D pen-tip path over the board;
  - `bonus_coppeliasim_results.mat`: all commanded and measured data.

The board, sheet, ink and pen stay in the scene for screenshots and are
replaced on the next run. Do not save the scene if you want to keep the
original.

Measured in CoppeliaSim (nominal set-up):

| Figure | Size (mm) | Contour error max / RMS (mm) |
|---|---|---|
| Six-point star | 71 × 81 | 0.20 / 0.05 |
| A | 71 × 77 | 0.53 / 0.12 |
| C | 71 × 78 | 0.22 / 0.08 |
| E | 71 × 78 | 0.26 / 0.07 |

Pen-down tip-to-paper distance: RMS 0.10 mm, max 1.4 mm (brief transients
at the sharp corners of the letters). Sizes are measured from the
simulated trace; the A's apex is rounded by ~1 mm by tracking lag.

## Real robot

1. Fix the pen in the holder so that the tip is ~120 mm from the flange,
   then measure it and set `cfg.penLengthMm`.
2. Place the board with its low edge parallel to the robot Y axis,
   centred on Y = 0, and measure `cfg.boardLowEdgeXMm` (base axis to the
   paper's low edge). 55–85 mm is known to work; 70 mm is nominal.
3. Set `cfg.real.boardCalibrated` and `cfg.real.penLengthCalibrated` to
   `true`, then run `bonus_run_mirobot`.

The real-robot script loads **exactly `qPhysical` from the successful
`bonus_coppeliasim_results.mat`**, rather than solving IK again. It rejects
execution if the pen length, board position or layout has changed since
simulation. The path is sent in Mirobot joint mode (`M21 G90`, then compact
modal `G1` lines), with character-counted RX-buffer flow control so that the
firmware can use its motion look-ahead instead of stopping at each 1 mm
sample. It first checks that the home-to-start move keeps the pen ≥ 10 mm
above the paper.

Homing recovers safely from a previous feed hold, waits for Idle/Alarm and
requires Idle near joint zero before starting. Any controller error sends
the real-time feed-hold character `!` and closes the serial connection.

After the run, timestamped evidence in `evidence/` contains:

- the complete verified command, acknowledgement times and controller
  joint-status samples (`bonus_mirobot_*.mat`);
- the full commanded joint history (`*_commanded_joints.csv`);
- one four-panel figure containing joint positions, joint velocities,
  the planned and controller-reconstructed pen-tip trajectory, and the
  required paths (`*_results.png`). The measured pen tip is reconstructed
  from controller-reported joint angles with the Task I mDH model and the
  calibrated pen length; the controller's flange XYZ is not mislabelled as
  the pen tip.

The implementation is statically checked but still requires the prescribed
first dry run with the board and paper removed. Confirm the feed-rate units
and physical clearances on the teaching robot before allowing pen contact.

Try a dry run with the board removed first.
