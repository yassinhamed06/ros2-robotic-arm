# Lab 3 - Robot Arm Kinematics

## 1. Robot Dimensions

The robot is a 4-DOF articulated robotic arm.

| Component | Length (m) |
|---|---:|
| Base | 0.071 |
| L1 | 0.100 |
| L2 | 0.128 |
| L3 | 0.070 |
| End effector | 0.110 |
| Grasp center from wrist | 0.0825 |

Joint 1 rotates around the Z-axis.
Joints 2, 3 and 4 rotate around parallel Y-axes
in the arm's rotating plane.

## 2. Denavit-Hartenberg Parameters

Using the standard DH convention:

| Joint | theta | d (m) | a (m) | alpha |
|---|---|---:|---:|---:|
| 1 | q1 | 0.171 | 0 | -90 deg |
| 2 | q2 | 0 | 0.128 | 0 |
| 3 | q3 | 0 | 0.070 | 0 |
| 4 | q4 | 0 | 0.110 | 0 |

The first DH frame is placed at shoulder height:

d1 = 0.071 + 0.100 = 0.171 m

For the grasp center, replace a4 with 0.0825 m.

## 3. Transformation Matrix

The standard DH transformation is:

A(i) = RotZ(theta) * TransZ(d)
       * TransX(a) * RotX(alpha)

Using c = cos(theta), s = sin(theta),
ca = cos(alpha), sa = sin(alpha):

    | c  -s*ca   s*sa   a*c |
A = | s   c*ca  -c*sa   a*s |
    | 0   sa      ca      d |
    | 0   0       0       1 |

The overall transformation is:

T = A1 * A2 * A3 * A4

The position is obtained from the last column
of T. The DH tool-frame orientation differs
from the URDF tool-frame orientation by a fixed
frame rotation.

## 4. Forward Kinematics

Let:

H = 0.171
a = 0.128
b = 0.070
t = tool length

The radial distance is:

r = a*cos(q2)
  + b*cos(q2 + q3)
  + t*cos(q2 + q3 + q4)

The Cartesian coordinates are:

x = r*cos(q1)

y = r*sin(q1)

z = H - a*sin(q2)
      - b*sin(q2 + q3)
      - t*sin(q2 + q3 + q4)

These equations are implemented in kinematics.py.

At q1 = q2 = q3 = q4 = 0:

End-effector tip:
(x, y, z) = (0.308, 0, 0.171) m

Grasp center:
(x, y, z) = (0.2805, 0, 0.171) m

## 5. Inverse Kinematics

Given a target position (x, y, z):

Step 1: Calculate the base rotation.

q1 = atan2(y, x)

Step 2: Calculate the planar coordinates.

r = sqrt(x^2 + y^2)
h = H - z

Step 3: Select the tool pitch phi.

phi = q2 + q3 + q4

Calculate the wrist position:

rw = r - t*cos(phi)
hw = h - t*sin(phi)

Step 4: Apply the cosine rule.

D = (rw^2 + hw^2 - a^2 - b^2)/(2*a*b)

If D is outside [-1, 1], the selected pitch
does not produce a reachable solution.

The two elbow configurations are:

q3 = +acos(D)
q3 = -acos(D)

Step 5: Calculate the shoulder angle.

q2 = atan2(hw, rw)
     - atan2(b*sin(q3), a + b*cos(q3))

Step 6: Calculate the wrist angle.

q4 = phi - q2 - q3

Step 7: Validate the solution using FK
and check all joint limits.

The IK algorithm tries horizontal tool pitch
first, then searches other pitch angles if
necessary.

The action server uses position-based IK.
Quaternion orientation is not enforced.

## 6. Joint Limits

| Joint | Minimum (rad) | Maximum (rad) |
|---|---:|---:|
| q1 | -pi/4 | pi/4 |
| q2 | -pi/4 | pi/4 |
| q3 | -1.57 | 1.57 |
| q4 | -1.57 | 1.57 |

## 7. Singularities and Unreachable Targets

The implementation rejects targets at the
base-axis singularity and avoids the fully
straight elbow and wrist configuration.

Solutions outside the joint limits are rejected.

If no valid IK solution is found, the action
server aborts the goal and returns success=False.

The implemented checks are not an exhaustive
Jacobian-based singularity analysis.

## 8. Pick-and-Place Application

The action server uses the grasp center as
the reference point for pick and drop targets.

Current position is calculated using FK
and the measured Gazebo joint states.

The feedback distance is:

distance_mm = 1000 * sqrt(
    (xt - x)^2 +
    (yt - y)^2 +
    (zt - z)^2
)

The arrival tolerance is 3 mm.

The physical servos receive trajectory commands
through the serial bridge. Position feedback
comes from Gazebo, not physical servo sensors.

## 9. Validation

The following tests were performed:

- Forward kinematics validation.
- Inverse kinematics validation.
- Autonomous pick-and-place in Gazebo.
- Synchronization with two physical servos.
- Unreachable target rejection.
- Action cancellation.
