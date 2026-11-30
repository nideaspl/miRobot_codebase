# Task I: Robot Modelling — Group 11

## 1. Scope

Task I requires two modified-DH models of the WLKATA Mirobot: a six-axis
model without an end-effector and a model with Group 11's assigned
two-finger gripper. The deliverables also include a frame diagram, an mDH
table, MATLAB visualisation with collision boxes, a ZeroMQ Remote API
connection and numerical validation in CoppeliaSim.

## 2. Modified-DH convention

The model uses

\[
{}^{i-1}T_i = R_x(\alpha_{i-1})T_x(a_{i-1})
R_z(\theta_i)T_z(d_i).
\]

Each joint axis is the corresponding positive z axis. Each x axis follows
the common normal between adjacent z axes, and each y axis follows the
right-hand rule. The joint variables below use the physical Mirobot positive
directions shown in the group's frame diagram.

## 3. Model 1: final mDH table without an end-effector

| Joint i | alpha_(i-1) | a_(i-1) [mm] | d_i [mm] | theta_i |
|---:|---:|---:|---:|---:|
| 1 | 0 deg | 0.00 | 127.00 | q1 |
| 2 | +90 deg | 29.69 | 0.00 | q2 + 90 deg |
| 3 | 0 deg | 108.00 | 0.00 | q3 |
| 4 | +90 deg | 20.00 | 168.98 | q4 |
| 5 | -90 deg | 0.00 | 0.00 | q5 - 90 deg |
| 6 | +90 deg | 0.00 | 24.29 | q6 |

The fixed angle-offset vector is therefore

\[
\theta_0=[0,+90,0,0,-90,0]^\circ,
\qquad q_{model}=q_{DH}+\theta_0.
\]

The DH variables follow the positive joint directions defined by the frame
diagram. The following interface conversion maps those variables to the joint
coordinates stored in the supplied CoppeliaSim scene:

\[
q_{sim}=\operatorname{diag}(1,-1,-1,1,-1,-1)q_{DH}.
\]

This conversion changes only the interface between conventions. It does not
alter the mDH table or the joint directions used in its derivation.

### Model 2: mDH table with the two-finger gripper

The second model contains the same six revolute rows plus the following
fixed transform from frame 6 to the measured two-finger-gripper TCP:

| Frame transform | alpha_6 | a_6 [mm] | d_TCP [mm] | theta_TCP |
|---:|---:|---:|---:|---:|
| 6 -> TCP | 0 deg | 0.00 | 67.00 | 0 deg (fixed) |

Thus the two submitted kinematic tables are not identical: the no-EE table
ends at frame 6, whereas the gripper table explicitly includes
`{6}T_TCP = Tz(67 mm)`. This row defines a fixed frame and does not introduce
a seventh degree of freedom.

## 4. MATLAB models

`build_mirobot_mdh.m` returns:

- `robotNoEE`: six revolute bodies ending at frame 6;
- `robotWithEE`: the same chain plus a fixed two-finger-gripper TCP body;
- `model`: the mDH table, offsets, limits and frame names.

MATLAB ignores the theta entry of an mDH row for a revolute
`rigidBodyJoint`. The implementation therefore stores the fixed theta
offsets as joint home positions. The model-coordinate joint limits are the
physical limits plus these fixed offsets.

Collision boxes are attached to every robot body before the body is added
to the `rigidBodyTree`. They provide a simplified collision representation,
as requested, rather than a detailed CAD model.

## 5. Two-finger-gripper frame

Frame 6 is the no-end-effector endpoint. The gripper TCP is defined at the
centre between the closed fingertips, with its z axis continuing along the
tool direction. Its fixed transform is

\[
{}^6T_{TCP}=T_z(L_g),
\]

where `L_g` is the distance from frame 6 to the fingertip centre. Measurement
of the Group 11 two-finger gripper confirmed `L_g = 67 mm`.

## 6. Forward-kinematics checks

At the teaching-scene zero configuration, the frame-6 position in the
MATLAB model is

\[
p_{06}=[198.670,\;0.000,\;230.710]^T\ \mathrm{mm}.
\]

An independent multiplication of the six mDH matrices matches
`getTransform` exactly. The measured Frobenius-norm difference is
`0.000e+00`.

## 7. CoppeliaSim validation

The validation uses `/Mirobot/Mirobot_link7`, immediately after joint 6,
rather than `/Mirobot/Tip`, which belongs to the vacuum tool in the supplied
joint-control scene. A constant transform accounts for the arbitrary
placement of the CoppeliaSim link-7 reference object along the joint-6 axis.

Nine configurations were checked: the zero configuration, one positive
10-degree movement for each joint and two mixed configurations. The exported
final comparison reports:

- maximum position error: 1.030 mm;
- maximum orientation error: 0.083 deg.

The validation script requires errors below 2 mm and 0.1 deg. It also checks
that every commanded joint configuration is actually reached, then uses the
joint angles read back from CoppeliaSim for the MATLAB forward-kinematics
comparison. It exports the full comparison to
`evidence/task1_coppeliasim_validation_drawn_physical_v2.csv` and raises an
error automatically if either tolerance is exceeded.

## 8. Safe execution order

1. Open the supplied `Mirobot joint space control.ttt` scene.
2. Confirm that the ZeroMQ Remote API server is available on port 23000.
3. Run `task1_visualise_and_check.m` to build both trees, check the manual
   forward kinematics and export the mDH and collision-model evidence.
4. Run `task1_validate_coppeliasim.m` to perform the nine-pose comparison.
5. Insert the group's final labelled joint-frame diagram into the report or
   presentation.

The legacy simulation script attached to `/Mirobot` opens COM8 and attempts
to send simulated angles to a physical robot. The validation script detects
and disables this bridge for the current unsaved scene session. It does not
overwrite the supplied `.ttt` file.

## 9. Evidence files

- `evidence/task1_mdh_frames_drawn_physical_v2.png`: labelled mDH frames;
- `evidence/task1_mdh_table_without_end_effector_drawn_physical_v2.csv`:
  six-row model ending at frame 6;
- `evidence/task1_mdh_table_with_two_finger_gripper_drawn_physical_v2.csv`:
  seven-row table including the fixed gripper TCP transform;
- `evidence/task1_collision_model_no_ee_drawn_physical_v2.png`: collision model;
- `evidence/task1_mdh_table_drawn_physical_v2.csv`: final numerical table;
- `evidence/task1_coppeliasim_validation_drawn_physical_v2.csv`: validation data;
- `evidence/task1_collision_model_two_finger_gripper_drawn_physical_v2.png`:
  model using the confirmed 67 mm TCP distance.
- `evidence/task1_joint_frame_skeleton_drawn_physical_v2.png`: simplified
  robot skeleton with frames `{0}`–`{6}` and the gripper TCP.
- `evidence/task1_solid_robot_with_gripper_drawn_physical_v2.png`: coloured
  solid robot schematic with the two-finger gripper and TCP coordinate axes.
- `evidence/task1_coppeliasim_fk_comparison_drawn_physical_v2.png`: 3-D
  MATLAB/CoppeliaSim frame-6 comparison and validation errors.

## 10. Demonstration points

During the presentation, state the mDH convention before showing the table.
Explain that the fixed offsets align the selected frame definition with the
CoppeliaSim zero configuration. Show one single-joint test and one mixed
configuration, then report the maximum validation errors. Finally, show the
measured two-finger-gripper TCP frame and identify the measurement used for
`L_g`.
