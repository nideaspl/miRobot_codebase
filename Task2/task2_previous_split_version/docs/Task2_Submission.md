# Task II: Joint-space control — Group 11

## Motion definition

The robot endpoint without an end-effector follows the prescribed joint
sequence `q0 -> q1 -> q2 -> q0`. All joint vectors use the order
`[J1 J2 J3 J4 J5 J6]` and the physical Mirobot positive directions.

| Pose | Joint vector |
|---|---|
| q0 | `[pi/4, 0, -pi/4, pi/6, 0, 0]` |
| q1 | `[pi/3, pi/4, pi/6, -pi/4, 0, 0]` |
| q2 | `[-pi/5, -pi/6, 0, 0, 0, 0]` |

## Trajectory method

Each segment uses a quintic Hermite polynomial constrained by its endpoint
position, velocity and acceleration. J1 to J4 reverse direction at q1 and q2,
so their velocity is zero at those poses. Their internal waypoint acceleration
is estimated from the adjacent segment slopes and shared by both neighbouring
polynomials. The complete trajectory is therefore C2 continuous without the
flat dwell caused by setting internal acceleration to zero.

The duration of each segment is chosen from the larger of the velocity-bound
and acceleration-bound durations. Every generated sample is checked against
the safety limits used for the Task I teaching setup. These limits must be
confirmed on the exact teaching robot before hardware execution.

## Torque and vibration

The available model is kinematic and has no validated link masses, centres
of mass or inertia tensors. Therefore this work does not invent numerical
joint torques. Instead, it limits joint acceleration and makes acceleration
zero at every waypoint. This reduces inertial torque peaks and avoids the
velocity discontinuities in simple linear interpolation. Actual motor load,
sound and vibration must be monitored during the real-robot test.

## MATLAB and CoppeliaSim

The Task I `drawn_physical_v2` mDH model calculates the endpoint trajectory
at frame 6. The assessed physical joint vectors are sent unchanged to
CoppeliaSim, matching the official joint-control tutorial. No sign conversion
appears in the simulation or real-robot control path. MATLAB FK adds only the
fixed theta offsets specified by the mDH table. During execution, the code
sends the six target joints, advances the simulator by one control interval,
then records the actual joints and frame-6 position and updates the plots. The
validation records actual joint positions
and `/Mirobot/Mirobot_link7`, the endpoint immediately after Joint 6 rather
than the tool tip.

For trajectory validation, CoppeliaSim runs in fixed stepping mode at 0.05 s
per sample. The joints use kinematic motion-profile control with explicit
velocity, acceleration and jerk upper bounds. A one-sample target lead
compensates the measured 0.05 s profile delay. Plotting occurs only after the
fixed-step run, and the speed plot uses the analytical derivative rather than
an irregular wall-clock finite difference. Direct joint-velocity feedback is
retained separately in the MAT and CSV evidence.

## Real Mirobot

The hardware script uses the supplied `Mirobot_Matlab` API. Hardware output
is disabled by default. The operator must confirm homing, the COM port, a
clear workspace and emergency-stop access before commands are sent. After
homing, the script moves separately to q0 and then starts the assessed timed
sequence. Because the supplied API exposes no measured joint-state query, the
hardware output file records commands and completion times rather than
claiming measured encoder positions.

The timed sequence streams nonblocking `M21 G90 G01` joint targets at 50 Hz,
using the same `X/Y/Z/A/B/C` mapping and `F2000` setting as the supplied API.
It uses the original 0.02 s analytical samples rather than a second
interpolation. A fixed-rate scheduler stops the sequence if MATLAB misses a
command period. Assertions check the fixed time grid, exact waypoints, zero
velocity at reversals and continuous acceleration before serial output.
The script does not update figures in the time-critical loop; it plots the
analytical commanded position, velocity and FK path after execution. Calling
blocking `go_to_axis` for every sample would make the small G00 targets behave
like separate stop-to-stop movements.

## Validation result

The final CoppeliaSim run reproduced all four prescribed waypoints.
Maximum absolute tracking errors for J1 to J6 were
`[0.2086 0.1612 0.2099 0.2077 0 0] deg`. The final measured configuration
was `[44.9892 -0.0167 -44.9852 29.9898 0 0] deg`, confirming the return to q0.
The simulated trajectory lasted 19.00 s and the complete MATLAB run took
20.54 s of wall-clock time.

## Required figures

The evidence directory contains:

1. all six joint-position histories;
2. all six joint-velocity histories;
3. the endpoint trajectory in 3D space.
