# Group 11 Task II: Joint-space control

## Required motion

Joint order is `[J1 J2 J3 J4 J5 J6]` in the physical Mirobot convention.

- `q0 = [pi/4, 0, -pi/4, pi/6, 0, 0]`
- `q1 = [pi/3, pi/4, pi/6, -pi/4, 0, 0]`
- `q2 = [-pi/5, -pi/6, 0, 0, 0, 0]`
- sequence: `q0 -> q1 -> q2 -> q0`

## Control strategy

Offline/simulation segments use a quintic Hermite polynomial. Position, velocity and
acceleration remain continuous. Because J1 to J4 reverse direction at q1 and
q2, their velocity is zero at those poses, but their acceleration remains
continuous and nonzero. This avoids the flat stop region produced by forcing
both velocity and acceleration to zero. Segment durations are calculated
automatically from conservative
per-joint speed and acceleration limits. Limiting acceleration reduces
inertial torque and vibration; a numerical torque calculation is not claimed
because the supplied kinematic model does not contain measured masses,
centres of mass or inertia tensors.

The default design limits are:

- velocity: `[25 25 25 30 30 35] deg/s`
- acceleration: `[40 40 40 50 50 60] deg/s^2`

All samples are checked against the joint limits before execution.

## Files

- `task2_config.m`: waypoints, safety limits and interface paths.
- `task2_generate_trajectory.m`: quintic trajectory generator and checks.
- `task2_compute_tip_trajectory.m`: frame-6 FK using the final Task I model.
- `task2_plot_results.m`: required position, velocity and 3D tip plots.
- `task2_live_monitor.m`: updates those quantities during execution.
- `task2_run_offline.m`: safe first run; exports MATLAB evidence.
- `task2_run_coppeliasim.m`: executes and records the supplied scene.
- `task2_prepare_mirobot.m`: hardware preflight and exact command preview;
  never opens the serial port and never moves the robot.
- `task2_run_mirobot.m`: real-robot script; currently enabled, with an operator prompt.
- `task2_generate_septic.m`: hardware C3 trajectory with explicit jerk limit.
- `task2_encode_hardware.m`: quantizes targets, removes duplicates and frames commands.
- `task2_test_hardware_plan.m`: offline checks, no serial access.
- `task2_check_serial.m`: read-only serial framing/latency comparison.

## Run order

1. Run `task2_run_offline.m` and inspect all plots.
2. Open `Mirobot joint space control.ttt` in CoppeliaSim.
3. Confirm the ZeroMQ Remote API server is on port 23000.
4. Run `task2_run_coppeliasim.m`.
5. Review tracking errors and the exported CoppeliaSim plots.
6. Run `task2_prepare_mirobot.m`; inspect the printed checks and all three
   preview figures. This step cannot move the robot.
7. With a demonstrator present, open `task2_run_mirobot.m`, verify the COM
   port and set `executeOnHardware=true` only after the safety checks.

## Important interface convention

The assessed Task II vectors are physical Mirobot joint angles. Both control
scripts send all six values unchanged and in `[J1 J2 J3 J4 J5 J6]` order.
This matches `tutorial_joint_control_2.m`, where each value is passed directly
to `/Mirobot/joint1` through `/Mirobot/joint6`. The real-robot API sends the
same values through absolute `M21 G90` joint mode as `X/Y/Z/A/B/C`. No axis
sign map exists anywhere in either control path.

The offline FK uses Task I's `drawn_physical_v2` model. It adds only the fixed
theta offsets written in that mDH table; it does not negate assessed angles.

Hardware first homes and requires an Idle response, then approaches q0.
The experimental hardware reference uses s(u)=35u^4-84u^5+70u^6-20u^7.
Position, velocity, acceleration and jerk are continuous; the last three
are zero at every waypoint. Reversals therefore include intentional smooth
deceleration, not a constant-speed passage through the corners.
Duration respects analytical speed, acceleration and jerk peaks.
The 0.10 s grid is a PLANNING grid, not a guaranteed physical execution clock.
All G01 bytes are prepared before motion, terminated with CRLF, and sent
one at a time with acknowledgement flow control. Rounded duplicate targets
are omitted; CSV CommandWasSent identifies actual transmissions.
F is calculated from the rounded segment displacement/time using the existing
dominant-axis deg/min assumption. This must still be calibrated against the
installed firmware; the code does not establish that assumption as fact.
The former F20 floor has been reduced to the F0.01 formatting resolution
so near-rest segments are not forced to run at F20. Firmware acceptance of
small F and blending between segments require hardware validation.
CRLF follows the official WLKATA UART sendMsg implementation:
https://github.com/wlkata/WLKATA-Python-SDK-wlkatapython/blob/main/Mirobot_robot/Mirobot_UART.py
The earlier log contained 790 acknowledgements over 51.7973 s for a 39.5 s
plan (mean interval 65.57 ms). This proves a timing mismatch, not its sole cause.

### FR5 reference adaptation (2026-11-22)

Reference: user-supplied `Desktop/FR5/freteleoperation.py`, especially
`servoj_compat`, `clamp_step_per_joint`, and the main loop. Applied principles:
measure transport cost, keep nonessential work outside the loop, prevent
catch-up bursts, and bound per-period joint displacement. The old ACK P95
was 93.99 ms. Hardware planning now starts with 100 ms periods and half the
previous speed limits (6 deg/s for J1-J3) to keep the same small angular steps.
`task2_wait_ack` uses driver-backed line reads rather than 1 ms polling sleeps.
`task2_stream_commands` paces segments with tic/toc and never compresses an
interval to recover an overrun. `task2_transport_timing.csv` records send,
write, ACK wait and overrun times; failures save `task2_stream_failed.mat`.
These changes reduce host timing overhead; they do not prove physical
smoothness or guarantee that the firmware blends successive G01 segments.
No FR5 encoder deadband, sign mapping, network retries, or ServoJ calls are
copied. The deterministic polynomial does not need noisy-leader filtering.
The reference's Windows timer DLL is not added as an unapproved dependency.
Run `task2_test_hardware_plan; task2_test_stream` for no-motion regressions.

The real-robot loop does not update figures while commands are being sent,
because graphics rendering introduces timing jitter. It records every command
and produces one set of plots after the robot sequence finishes. Joint
positions/velocities are planned references on the designed time axis.
Controller `ok` timestamps do not establish physical execution timing or
prove continuous buffering. Status Angle fields are controller-reported
positions, not verified encoder measurements. No actual speed is claimed.
`task2_replot_mirobot_log.m` regenerates them from the latest CSV without
opening the COM port or moving the robot.
Before serial output, assertions verify the uniform 0.05 s hardware time grid, exact
waypoints, zero reversal velocity and continuous waypoint acceleration.

The CoppeliaSim script disables the legacy scene script that opens COM8
before simulation starts. It enables ZeroMQ stepping mode and commands one
sample per fixed 0.05 s simulation step. The control loop sends all six
targets, advances exactly one step, and records joint position, joint velocity
and frame-6 position. MATLAB communication or graphics latency can increase
wall-clock runtime but cannot change the simulated 0.05 s spacing.

The simulation loop performs no live plotting. Required figures are generated
afterward. The smooth velocity figure uses the analytical commanded velocity;
direct `sim.getJointVelocity` feedback is saved separately in MAT and CSV for
validation. The script never differentiates irregular wall-clock position
samples. The scene joints use their kinematic motion profile with explicit
velocity, acceleration and jerk upper bounds. A one-sample target lead
compensates the measured 0.05 s profile delay; desired and actual states remain
separate in the exported data. The run is accepted only when every joint stays
within 0.25 deg of the analytical trajectory. The offline
trajectory and plots retain 0.02 s resolution. The script does not save or
overwrite the supplied scene.

## Evidence

The `evidence` directory contains CSV/MAT data and the three required plots:

- joint positions;
- joint velocities;
- frame-6 3D trajectory without the end-effector.

The completed CoppeliaSim run produced maximum absolute joint errors of
`[0.2086 0.1612 0.2099 0.2077 0 0] deg` and returned to
`[44.9892 -0.0167 -44.9852 29.9898 0 0] deg`. The fixed simulation trajectory
lasted 19.00 s; MATLAB completed the run and data collection in 20.54 s.
