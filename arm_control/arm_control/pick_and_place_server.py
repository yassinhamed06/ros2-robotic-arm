import math
import time
from threading import Lock

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, GoalResponse, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import qos_profile_sensor_data

from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from arm_interfaces.action import PickAndPlace
from arm_control.kinematics import (
    forward_kinematics,
    inverse_kinematics,
    GRASP_LENGTH
)


class PickAndPlaceServer(Node):

    def __init__(self):
        super().__init__('pick_and_place_server')

        self.group = ReentrantCallbackGroup()

        self.joint_names = [
            'joint1', 'joint2', 'joint3', 'joint4'
        ]

        self.positions = {}
        self.state_time = 0.0
        self.busy = False
        self.lock = Lock()

        self.arm_pub = self.create_publisher(
            JointTrajectory,
            '/arm_controller/joint_trajectory',
            10
        )

        self.gripper_pub = self.create_publisher(
            Float64MultiArray,
            '/gripper_controller/commands',
            10
        )

        self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_callback,
            qos_profile_sensor_data,
            callback_group=self.group
        )

        self.server = ActionServer(
            self,
            PickAndPlace,
            '/pick_and_place',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
            callback_group=self.group
        )

        self.get_logger().info('Pick and Place Server Ready')

    def joint_callback(self, msg):
        self.positions = dict(zip(msg.name, msg.position))
        self.state_time = time.monotonic()


    def goal_callback(self, goal_request):
        with self.lock:
            if self.busy:
                return GoalResponse.REJECT

            self.busy = True

        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        return CancelResponse.ACCEPT

    def send_feedback(self, goal_handle, status, distance):
        feedback = PickAndPlace.Feedback()
        feedback.status = int(status)
        feedback.distance = int(round(distance * 1000))
        goal_handle.publish_feedback(feedback)

    def send_arm(self, angles, duration=3):
        msg = JointTrajectory()
        msg.joint_names = self.joint_names

        point = JointTrajectoryPoint()
        point.positions = [float(q) for q in angles]
        point.time_from_start.sec = duration

        msg.points = [point]
        self.arm_pub.publish(msg)

    def send_gripper(self, closed):
        msg = Float64MultiArray()

        if closed:
            msg.data = [0.0095, 0.0095]
        else:
            msg.data = [0.0, 0.0]

        self.gripper_pub.publish(msg)

    def move_arm(self, goal_handle, angles, target, status):

        self.send_arm(angles, duration=3)

        start = time.monotonic()

        while rclpy.ok():

            if goal_handle.is_cancel_requested:
                raise InterruptedError("Goal canceled")

            elapsed = time.monotonic() - start

            if elapsed > 15:
                raise RuntimeError("Movement timeout")

            positions = self.positions.copy()

            if (all(j in positions for j in self.joint_names)
                    and time.monotonic() - self.state_time < 1.0):

                current = [
                    positions[j] for j in self.joint_names
                ]

                xyz = forward_kinematics(
                    current, GRASP_LENGTH
                )

                distance = math.dist(xyz, target)

                self.send_feedback(
                    goal_handle, status, distance
                )

                if distance <= 0.003 and elapsed >= 3:
                    return

            time.sleep(0.1)

        raise RuntimeError("ROS shutdown")

    def move_gripper(self, goal_handle, closed, status):

        self.send_gripper(closed)

        target = 0.0095 if closed else 0.0

        fingers = [
            'right_finger_joint',
            'left_finger_joint'
        ]

        start = time.monotonic()

        while rclpy.ok():

            if goal_handle.is_cancel_requested:
                raise InterruptedError("Goal canceled")

            elapsed = time.monotonic() - start

            if elapsed > 5:
                raise RuntimeError("Gripper timeout")

            self.send_feedback(goal_handle, status, 0)

            positions = self.positions.copy()

            if (all(j in positions for j in fingers)
                    and time.monotonic() - self.state_time < 1.0):

                reached = all(
                    abs(positions[j] - target) <= 0.002
                    for j in fingers
                )

                if reached and elapsed >= 0.5:
                    return

            time.sleep(0.1)

        raise RuntimeError("ROS shutdown")

    def execute_callback(self, goal_handle):

        result = PickAndPlace.Result()
        result.success = False

        try:
            goal = goal_handle.request

            pick = (
                goal.pick_pose.position.x,
                goal.pick_pose.position.y,
                goal.pick_pose.position.z
            )

            drop = (
                goal.drop_pose.position.x,
                goal.drop_pose.position.y,
                goal.drop_pose.position.z
            )

            pick_angles = inverse_kinematics(
                *pick, tool_length=GRASP_LENGTH
            )

            drop_angles = inverse_kinematics(
                *drop, tool_length=GRASP_LENGTH
            )

            # Status 0: Moving to object
            self.get_logger().info('Moving to object')
            self.move_arm(
                goal_handle, pick_angles, pick, 0
            )

            # Status 1: Gripping object
            self.get_logger().info('Gripping object')
            self.move_gripper(goal_handle, True, 1)

            # Status 2: Moving object
            self.get_logger().info('Moving object')
            self.move_arm(
                goal_handle, drop_angles, drop, 2
            )

            # Status 3: Dropping object
            self.get_logger().info('Dropping object')
            self.move_gripper(goal_handle, False, 3)

            goal_handle.succeed()
            result.success = True

        except InterruptedError:
            self.stop_movement()
            goal_handle.canceled()

        except Exception as e:
            self.get_logger().error(str(e))
            goal_handle.abort()

        finally:
            with self.lock:
                self.busy = False

        return result
    def stop_movement(self):
        positions = self.positions.copy()

        if all(j in positions for j in self.joint_names):
            angles = [
                positions[j] for j in self.joint_names
            ]
            self.send_arm(angles, duration=1)

        fingers = [
            'right_finger_joint',
            'left_finger_joint'
        ]

        if all(j in positions for j in fingers):
            msg = Float64MultiArray()
            msg.data = [positions[j] for j in fingers]
            self.gripper_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)

    node = PickAndPlaceServer()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
