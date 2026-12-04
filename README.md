# ROS 2 Robotic Arm

## 1. Project Overview

This project implements a four-joint robotic arm using ROS 2,
Gazebo, RViz2, and Arduino Uno.

The robotic arm can be controlled through a graphical user
interface (GUI). The first two joints are connected to physical
servo motors, while all four joints are simulated.

## 2. Software Requirements

- Ubuntu 22.04
- ROS 2 Humble
- Gazebo Fortress
- RViz2
- ROS 2 Control
- Python 3
- Tkinter
- PySerial
- Arduino IDE
- Arduino Servo Library

## 3. Hardware Components

- Arduino Uno
- 2 x SG90 180-degree position servo motors
- 5V 2A external power supply
- Breadboard
- Jumper wires
- USB cable

## 4. System Architecture

The GUI publishes joint trajectory commands to:

/arm_controller/joint_trajectory

The trajectory controller moves the simulated robotic arm.

The serial bridge receives the same commands, converts radians
to servo angles, and sends the angles and movement duration
to Arduino through USB serial communication.

RViz2 displays the simulated robot using joint states.

## 5. Project Structure

    arm_description/
        urdf/
        launch/
        rviz/

    arm_simulation/
        worlds/
        config/
        launch/

    arm_control/
        arm_control/

    arduino/
        servo_control/
            servo_control.ino

## 6. Arduino Wiring

| Connection | Arduino / Power Supply |
|------------|------------------------|
| Servo 1 Signal | D9 |
| Servo 2 Signal | D10 |
| Servo VCC | External 5V |
| Servo GND | External GND |
| Arduino GND | External GND |

The Arduino is powered through USB.
The servos are powered by the external 5V 2A power supply.

Both systems share a common ground.

## 7. Build the Workspace

Place the project files inside ~/ros2_ws/src.

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
```

## 8. Simulation Only Mode

```bash
ros2 launch arm_simulation full_system.launch.py
```

This launches Gazebo, RViz2, the ROS 2 controllers,
and the control GUI.

## 9. Full System Mode

Upload servo_control.ino to Arduino Uno using Arduino IDE.

Connect Arduino through USB and connect the external
servo power supply.

```bash
ros2 launch arm_simulation full_system.launch.py hardware:=true
```

This also launches the serial bridge and enables physical
servo control.

## 10. Joint Limits

| Joint | Minimum (rad) | Maximum (rad) |
|-------|---------------|---------------|
| Joint 1 | -0.78 | 0.78 |
| Joint 2 | -0.78 | 0.78 |
| Joint 3 | -1.57 | 1.57 |
| Joint 4 | -1.57 | 1.57 |

The physical servo commands are limited to 45-135 degrees.

## 11. Speed Control

The GUI allows the user to select a movement duration
between 1 and 10 seconds.

Arduino gradually changes the commanded servo positions
during the selected movement duration.

## 12. Automatic Reconnection

The serial bridge automatically detects the Arduino
and attempts to reconnect if the USB cable is disconnected.

## 13. Testing Results

- URDF visualization: Passed
- Gazebo simulation: Passed
- ROS 2 controllers: Passed
- GUI control: Passed
- Arduino communication: Passed
- Automatic reconnection: Passed
- Individual servo movement: Passed
- Combined servo movement: Passed
- Joint limits: Passed
- Speed control: Passed
- Visual synchronization: Passed
- Unified launch file: Passed

## 14. Current Limitations

- Only the first two joints have physical servo motors.
- Physical servo position feedback is not returned to ROS 2.
- Synchronization was verified visually.
- Exact physical angle accuracy has not been measured.

## 15. Conclusion

The project demonstrates the integration of ROS 2 simulation,
robot visualization, graphical control, and physical servo
control through Arduino serial communication.
## 16. Communication Protocol

Transport: USB Serial using PySerial.

Baud rate: 9600.

Message format: CSV (Comma-Separated Values).

Format:

angle1,angle2,duration_ms

Example:

119,61,5000

This command moves:
- Servo 1 to 119 degrees.
- Servo 2 to 61 degrees.
- Both servos over a duration of 5000 milliseconds.

Each message ends with a newline character.

Arduino responses:
- OK: Valid command accepted.
- ERROR: Invalid command rejected.

The ROS 2 serial bridge converts radians to degrees
using the following equation:

Servo angle = (Radians * 180 / pi) + 90

Servo angles are limited to 45-135 degrees.
Movement duration is limited to 1000-10000 ms.


---

# Lab 3 - Autonomous Pick-and-Place

## Features

- Updated 4-DOF robotic arm dimensions.
- Two-finger gripper.
- Forward and inverse kinematics.
- Custom ROS 2 PickAndPlace action.
- Autonomous pick-and-place state machine.
- Real-time distance and status feedback.
- Unreachable target handling.
- Action cancellation.
- Arduino and two physical servo motors.
- DH parameters and mathematical derivation.
- MoveIt 2 motion planning and execution.

## Requirements

- Ubuntu 22.04
- ROS 2 Humble
- Gazebo Fortress
- RViz2
- Arduino Uno
- Two 180-degree servo motors
- External 5V power supply
- MoveIt 2 (Bonus)

## Packages

| Package | Purpose |
|---|---|
| arm_description | Robot URDF model |
| arm_simulation | Gazebo and controllers |
| arm_control | FK, IK, action server and serial bridge |
| arm_interfaces | Custom action definition |
| arm_moveit_config | MoveIt 2 configuration |

## Build

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
```

## Running Autonomous Pick-and-Place

Terminal 1:

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch arm_simulation full_system.launch.py
```

For physical servo synchronization, use this
launch command instead:

```bash
ros2 launch arm_simulation full_system.launch.py hardware:=true
```

Terminal 2:

```bash
source ~/ros2_ws/install/setup.bash
ros2 run arm_control pick_and_place_server
```

Terminal 3:

```bash
source ~/ros2_ws/install/setup.bash
ros2 action send_goal /pick_and_place arm_interfaces/action/PickAndPlace "{pick_pose: {position: {x: 0.270, y: 0.0, z: 0.171}}, drop_pose: {position: {x: 0.230, y: 0.140, z: 0.205}}}" --feedback
```

## Action Feedback

| Status | Operation |
|---|---|
| 0 | Moving to object |
| 1 | Gripping object |
| 2 | Moving object |
| 3 | Dropping object |

Distance feedback is measured in millimeters
using forward kinematics and Gazebo joint states.

The action returns success=True when all
four stages complete successfully.

## Bonus 1 - Kinematics Derivation

See [KINEMATICS.md](KINEMATICS.md) for:

- Denavit-Hartenberg parameters.
- Transformation matrices.
- Forward kinematics derivation.
- Inverse kinematics derivation.
- Joint limits and singularities.

## Bonus 2 - MoveIt 2

Install MoveIt 2:

```bash
sudo apt install ros-humble-moveit
```

Build the workspace again after installation.

Stop the previous simulation and action server
before starting the MoveIt demonstration.

Terminal 1:

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch arm_simulation simulation.launch.py
```

Terminal 2:

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch arm_moveit_config move_group.launch.py
```

Terminal 3:

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch arm_moveit_config moveit_rviz.launch.py
```

Select the arm planning group in RViz,
choose a valid goal state, plan and execute.

## Testing

- [x] Forward kinematics
- [x] Inverse kinematics
- [x] Custom action interface
- [x] Autonomous pick-and-place
- [x] Distance and status feedback
- [x] Successful action result
- [x] Unreachable target handling
- [x] Action cancellation
- [x] Arduino servo synchronization
- [x] MoveIt 2 motion planning
- [x] MoveIt 2 execution in Gazebo

## Limitations

Physical servo positions are not measured directly.
Feedback is obtained from Gazebo joint states.

The gripper is implemented in simulation.

MoveIt 2 was tested separately from the custom
pick-and-place action server, using Gazebo only.

The custom IK uses position targets without
enforcing a complete tool orientation.

## Project Branches

- main: Lab 2
- lab3: Lab 3 including both bonuses
