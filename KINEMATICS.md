# Robot Arm Kinematics - Lab 3

## 1. Robot Dimensions

Our robot is a 4-DOF robotic arm. The first
joint rotates around the Z-axis, while the
other three joints rotate around the Y-axis
in the arm's moving plane.

These are the dimensions we used:

| Part | Length (m) |
|---|---:|
| Base | 0.071 |
| L1 | 0.100 |
| L2 | 0.128 |
| L3 | 0.070 |
| End effector | 0.110 |

The total height up to the shoulder joint is:

H = 0.071 + 0.100 = 0.171 m

## 2. DH Parameters

We used the Denavit-Hartenberg method to
represent the relationship between the
robot's joints and links.

| Joint | theta | d (m) | a (m) | alpha |
|---|---|---:|---:|---:|
| 1 | q1 | 0.171 | 0 | -90 deg |
| 2 | q2 | 0 | 0.128 | 0 |
| 3 | q3 | 0 | 0.070 | 0 |
| 4 | q4 | 0 | 0.110 | 0 |

The first joint rotates the whole arm.
The remaining joints control its movement
in the vertical plane.

## 3. Transformation Matrix

For each joint, we use the standard DH
transformation matrix:

    | c  -s*ca   s*sa   a*c |
A = | s   c*ca  -c*sa   a*s |
    | 0   sa      ca      d |
    | 0   0       0       1 |

Where:

- c = cos(theta)
- s = sin(theta)
- ca = cos(alpha)
- sa = sin(alpha)

The final transformation is obtained by
multiplying the four matrices:

T = A1 * A2 * A3 * A4

The last column gives the position of the
end effector. The DH tool frame and the URDF
tool frame have a fixed orientation offset.

## 4. Forward Kinematics (FK)

The main idea of forward kinematics is to
calculate the position of the end effector
when the joint angles are known.

First, we calculate the horizontal distance
between the base axis and the end effector.

Let:

a = 0.128 m
b = 0.070 m
t = tool length

r = a*cos(q2)
  + b*cos(q2 + q3)
  + t*cos(q2 + q3 + q4)

Since the first joint rotates around the
Z-axis, we can calculate X and Y using:

x = r*cos(q1)

y = r*sin(q1)

The height is calculated using:

z = H - a*sin(q2)
      - b*sin(q2 + q3)
      - t*sin(q2 + q3 + q4)

For example, when all joint angles are zero:

x = 0.128 + 0.070 + 0.110 = 0.308 m
y = 0
z = 0.171 m

So the end-effector tip position is:

(0.308, 0, 0.171)

We used these equations in kinematics.py.

For pick-and-place, we use the center of
the gripper instead of its tip. This point
is 0.0825 m away from the wrist.

## 5. Inverse Kinematics (IK)

Inverse kinematics is basically the opposite
of forward kinematics.

Instead of knowing the angles, we know the
position we want the robot to reach, and
we need to calculate the joint angles.

We solved this using geometry.

### Step 1: Base Angle

The first joint angle is calculated from
the target X and Y coordinates.

q1 = atan2(y, x)

### Step 2: Planar Distance

After calculating q1, we can treat the
remaining joints as a planar robot.

r = sqrt(x^2 + y^2)

h = H - z

### Step 3: Wrist Position

Let phi be the tool pitch.

phi = q2 + q3 + q4

We subtract the tool length from the target
to find the wrist position.

rw = r - t*cos(phi)

hw = h - t*sin(phi)

### Step 4: Elbow Angle

Using the cosine rule:

D = (rw^2 + hw^2 - a^2 - b^2)/(2*a*b)

q3 = +/- acos(D)

The positive and negative solutions give
two possible elbow configurations.

If D is outside the range from -1 to 1,
there is no valid solution for that pitch.

### Step 5: Shoulder Angle

After calculating q3, we can find q2:

q2 = atan2(hw, rw)
     - atan2(b*sin(q3), a + b*cos(q3))

### Step 6: Wrist Angle

Finally, we calculate the remaining angle:

q4 = phi - q2 - q3

The program tries a horizontal tool pitch
first, then other pitch angles if needed.

After finding a solution, we check the joint
limits and use FK again to make sure that
the calculated angles reach the target.

We only use the target position in our IK.
A full quaternion orientation is not required
for our implementation.

## 6. Joint Limits

We used the following limits to prevent
invalid joint commands.

| Joint | Minimum (rad) | Maximum (rad) |
|---|---:|---:|
| q1 | -pi/4 | pi/4 |
| q2 | -pi/4 | pi/4 |
| q3 | -1.57 | 1.57 |
| q4 | -1.57 | 1.57 |

The program also checks for the base-axis
singularity and avoids the fully straight
elbow and wrist configuration.

These are basic singularity checks, not a
complete Jacobian analysis.

If the program cannot find a valid solution,
the action is aborted.

## 7. How We Used FK and IK in Lab 3

When the action server receives a pick or
drop position, it uses IK to calculate the
required joint angles.

These angles are then sent to the joint
trajectory controller.

While the robot is moving, we read the
current joint angles from Gazebo through
the /joint_states topic.

We use FK to calculate the current gripper
position and compare it with the target.

The distance is calculated as:

distance = sqrt(
    (xt - x)^2 +
    (yt - y)^2 +
    (zt - z)^2
)

We multiply the distance by 1000 to send
the feedback in millimeters.

The robot is considered to have reached
the target within a tolerance of 3 mm.

## 8. Testing

We tested the FK and IK calculations before
using them in the action server.

After that, we tested the complete
pick-and-place sequence in Gazebo, including
the feedback, unreachable positions and
action cancellation.

We also connected two real servo motors
using Arduino and the serial bridge.

The physical motors receive movement
commands, but the position feedback used
by FK comes from Gazebo.

MoveIt 2 was implemented separately as
the second bonus.
