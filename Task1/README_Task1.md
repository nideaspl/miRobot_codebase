# Group 11 Task I workflow

## What must be delivered

1. A clearly labelled joint-frame diagram based on the modified-DH convention.
2. A six-joint mDH table, with every length and angular offset justified by the frame diagram.
3. A MATLAB Robotics System Toolbox model without an end-effector.
4. A second model with the Group 11 two-finger gripper and a clearly defined TCP frame.
5. Collision boxes representing the robot links.
6. MATLAB visualisation of both models.
7. A ZeroMQ Remote API connection to CoppeliaSim.
8. Evidence that the derived forward kinematics agree with CoppeliaSim at several configurations.

## Model 1: without an end-effector

| i | alpha_(i-1) | a_(i-1) / mm | d_i / mm | theta_i |
|---:|---:|---:|---:|---:|
| 1 | 0 deg | 0 | 127.00 | q1 |
| 2 | +90 deg | 29.69 | 0 | q2 + 90 deg |
| 3 | 0 deg | 108.00 | 0 | q3 |
| 4 | +90 deg | 20.00 | 168.98 | q4 |
| 5 | -90 deg | 0 | 0 | q5 - 90 deg |
| 6 | +90 deg | 0 | 24.29 | q6 |

## Model 2: with the Group 11 two-finger gripper

The first six rows are identical to Model 1. The following fixed mDH row
adds the measured gripper TCP frame; it is not a seventh actuated joint.

| Frame transform | alpha_6 | a_6 / mm | d_TCP / mm | theta_TCP |
|---:|---:|---:|---:|---:|
| 6 -> TCP | 0 deg | 0 | 67.00 | 0 deg (fixed) |

## Run order

1. Run `task1_teach_mathworks` for the assessed interactive six-slider
   version based on MathWorks Robotics System Toolbox. An optional reference
   implementation, `task1_teach_peter_corke`, calls the third-party
   `SerialLink.teach()` interface shown in the supplied screenshot.
2. Open `task1_visualise_and_check.m`.
3. The script uses the confirmed Group 11 gripper TCP length of 67 mm.
4. Run the script and inspect the six frames and collision boxes.
   It also exports a clean skeleton diagram with frames `{0}`–`{6}` and
   the two-finger-gripper TCP.
   A separate coloured solid schematic is exported for the presentation,
   with thick links, joint bodies, the two-finger gripper and TCP axes.
   Two separate CSV tables are exported: one ending at frame 6 and one
   containing the additional fixed `6 -> TCP` row.
5. Add the group's final labelled frame diagram to the report or presentation.
6. Open the Mirobot CoppeliaSim scene and run `task1_validate_coppeliasim.m`.
7. Retain the exported nine-configuration comparison table as evidence.
   The validation also exports a MATLAB-versus-CoppeliaSim 3-D pose and
   error comparison figure.

## Legacy CoppeliaSim scene safety

The supplied joint-control scene contains an old simulation script attached
to `/Mirobot`. That script opens `COM8`, enters an infinite loop and sends
simulated joint angles to a physical robot. It also calls an outdated global
`socket` variable.

`task1_validate_coppeliasim.m` detects this hardware bridge from its
`sim.serialOpen` call and disables it before changing joint positions. The
comparison runs while simulation is stopped. The script does not save or
overwrite the supplied `.ttt` file. Do not fix the old
`socket` error by itself, because doing so can allow the serial-control loop
to reach a connected physical robot.

The same legacy script documents a joint-direction conversion between the
scene and the physical G-code convention:

```matlab
qSim = qPhysical .* [1 -1 -1 1 -1 -1];
```

This conversion belongs to the old physical serial bridge. The mDH validation
script uses the joint directions defined by the mDH frame diagram and the
CoppeliaSim revolute joints. Apply the conversion only if your drawn mDH Z
axes explicitly follow the physical G-code signs.

## MATLAB handling of fixed joint-angle offsets

For a revolute joint, MATLAB ignores the `theta` entry passed to
`setFixedTransform(joint, row, 'mdh')`. The code therefore stores the table's
fixed offsets `[0, +90, 0, 0, -90, 0] deg` as joint home positions. The DH
variables follow the physical Mirobot positive directions. Convert them to
CoppeliaSim with:

```matlab
qSim = qPhysical .* [1 -1 -1 1 -1 -1];
qModel = qPhysical + model.thetaOffsets;
```

Omitting this conversion produces a robot with the correct link lengths but
the wrong zero configuration.

The signs `[1 -1 -1 1 -1 -1]` express the physical positive directions
chosen in the frame diagram relative to the joint-object axes stored in
CoppeliaSim. In the final nine-configuration comparison, the maximum position
error is 1.030 mm and the maximum orientation error is 0.083 deg.

The supplied scene script computes `c = +joint6`, but the active serial
command omits the `C` field; only a commented-out command includes it.
Direct single-joint observation confirmed that CoppeliaSim Joint 6 is
opposite to the physical positive-direction diagram. Therefore the executed
conversion uses `-1` for Joint 6; the legacy `c=+joint6` line is not used.

## Acceptance checks for the mDH table

- Every joint Z axis coincides with the corresponding physical rotation axis.
- Each X axis follows the common normal between consecutive Z axes.
- The right-hand rule determines every Y axis.
- `a_(i-1)` and `d_i` signs match the arrows in the frame diagram.
- The fixed offsets make MATLAB q = 0 match the teaching scene's zero pose.
- The frame-6 motion matches `/Mirobot/Mirobot_link7`; a constant fixed
  transform accounts for the scene object's arbitrary origin along joint 6.
- The two-finger gripper TCP uses an independently measured fixed transform from frame 6.

Do not approve the numerical table from appearance alone. A table and frame diagram form one definition and must be checked together.
