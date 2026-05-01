"""
Bridge between MoveIt's FollowJointTrajectory interface and QArm hardware topics.

Solves two mismatches:
  1. MoveIt sends FollowJointTrajectory actions; hardware listens on /qarm/joint_position_cmd.
  2. Hardware publishes joint names (base_joint, shoulder_joint, …); URDF/MoveIt expects
     (YAW, SHOULDER, ELBOW, WRIST).
"""

import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from control_msgs.action import FollowJointTrajectory
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


# URDF/MoveIt joint name -> index in the [YAW, SHOULDER, ELBOW, WRIST] command array
URDF_TO_IDX = {'YAW': 0, 'SHOULDER': 1, 'ELBOW': 2, 'WRIST': 3}

# qarm_hardware joint name -> URDF joint name
HW_TO_URDF = {
    'base_joint':     'YAW',
    'shoulder_joint': 'SHOULDER',
    'arm_joint':      'ELBOW',
    'wrist_joint':    'WRIST',
}

# Tolerance (rad) used in the post-trajectory settle check
GOAL_TOLERANCE = 0.05
SETTLE_TIMEOUT = 2.0


class MoveitQArmBridge(Node):

    def __init__(self):
        super().__init__('moveit_qarm_bridge')
        self._cb_group = ReentrantCallbackGroup()
        self._joint_positions = [0.0, 0.0, 0.0, 0.0]  # indexed by URDF_TO_IDX

        self._js_sub = self.create_subscription(
            JointState, '/qarm/joint_states',
            self._joint_states_cb, 10, callback_group=self._cb_group)

        self._js_pub = self.create_publisher(JointState, '/joint_states', 10)
        self._cmd_pub = self.create_publisher(
            Float64MultiArray, '/qarm/joint_position_cmd', 10)

        self._fjt_server = ActionServer(
            self,
            FollowJointTrajectory,
            'quanser_ee_controller/follow_joint_trajectory',
            execute_callback=self._execute_trajectory,
            goal_callback=lambda _: GoalResponse.ACCEPT,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=self._cb_group,
        )
        self.get_logger().info('moveit_qarm_bridge ready.')

    # ------------------------------------------------------------------
    # Joint state remapping
    # ------------------------------------------------------------------

    def _joint_states_cb(self, msg: JointState):
        """Remap hardware joint names to URDF names and republish for MoveIt."""
        remapped = JointState()
        # Restamp with current ROS time so MoveIt's current_state_monitor always
        # sees a fresh timestamp regardless of latency in the hardware pub/sub chain.
        remapped.header.stamp = self.get_clock().now().to_msg()
        remapped.header.frame_id = msg.header.frame_id
        for i, name in enumerate(msg.name):
            urdf_name = HW_TO_URDF.get(name)
            if urdf_name is None:
                continue
            pos = msg.position[i] if i < len(msg.position) else 0.0
            vel = msg.velocity[i] if i < len(msg.velocity) else 0.0
            eff = msg.effort[i] if i < len(msg.effort) else 0.0
            remapped.name.append(urdf_name)
            remapped.position.append(pos)
            remapped.velocity.append(vel)
            remapped.effort.append(eff)
            idx = URDF_TO_IDX.get(urdf_name)
            if idx is not None:
                self._joint_positions[idx] = pos
        self._js_pub.publish(remapped)

    # ------------------------------------------------------------------
    # Trajectory execution
    # ------------------------------------------------------------------

    def _execute_trajectory(self, goal_handle):
        traj = goal_handle.request.trajectory
        joint_names = traj.joint_names
        points = traj.points

        if not points:
            goal_handle.succeed()
            return FollowJointTrajectory.Result()

        feedback = FollowJointTrajectory.Feedback()
        feedback.joint_names = list(URDF_TO_IDX.keys())  # canonical order

        # Detect whether the planner stamped the trajectory with timing
        last_t = points[-1].time_from_start
        has_time = last_t.sec > 0 or last_t.nanosec > 0
        default_dt = 0.1  # seconds between points when no timing is provided

        start = self.get_clock().now()
        cmd = list(self._joint_positions)

        for point in points:
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                result = FollowJointTrajectory.Result()
                result.error_code = FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED
                return result

            # Build [YAW, SHOULDER, ELBOW, WRIST] command from this waypoint
            cmd = list(self._joint_positions)
            for i, jname in enumerate(joint_names):
                idx = URDF_TO_IDX.get(jname)
                if idx is not None and i < len(point.positions):
                    cmd[idx] = point.positions[i]

            # Wait until the waypoint's scheduled time
            if has_time:
                target = start + Duration(
                    seconds=point.time_from_start.sec,
                    nanoseconds=point.time_from_start.nanosec)
                wait = (target - self.get_clock().now()).nanoseconds / 1e9
            else:
                wait = default_dt
            if wait > 0.0:
                time.sleep(wait)

            # Forward command to qarm_hardware
            hw_msg = Float64MultiArray()
            hw_msg.data = [float(v) for v in cmd]
            self._cmd_pub.publish(hw_msg)

            # Report feedback to MoveIt
            feedback.desired.positions = [float(cmd[URDF_TO_IDX[n]])
                                           for n in feedback.joint_names]
            feedback.actual.positions = list(self._joint_positions)
            feedback.error.positions = [d - a for d, a in
                                        zip(feedback.desired.positions,
                                            feedback.actual.positions)]
            goal_handle.publish_feedback(feedback)

        # Wait for the arm to settle at the final position
        final = [float(cmd[URDF_TO_IDX[n]]) for n in feedback.joint_names]
        deadline = time.time() + SETTLE_TIMEOUT
        while time.time() < deadline:
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                result = FollowJointTrajectory.Result()
                result.error_code = FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED
                return result
            errors = [abs(self._joint_positions[URDF_TO_IDX[n]] - final[i])
                      for i, n in enumerate(feedback.joint_names)]
            if all(e < GOAL_TOLERANCE for e in errors):
                break
            time.sleep(0.05)

        goal_handle.succeed()
        result = FollowJointTrajectory.Result()
        result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
        return result


def main(args=None):
    rclpy.init(args=args)
    node = MoveitQArmBridge()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
