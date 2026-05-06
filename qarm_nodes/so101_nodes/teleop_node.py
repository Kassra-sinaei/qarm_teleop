#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64, Float64MultiArray
import numpy as np
import time

# Import your custom SO-101 hardware classes
from so101_nodes.leader import ArmConfig
from so101_nodes.servo import FTServo

class SO101ToQArmTeleop(Node):
    def __init__(self):
        super().__init__('so101_to_qarm_teleop')
        
        # 1. Initialize ROS 2 Publishers for QArm
        self.cmd_pub = self.create_publisher(
            Float64MultiArray,
            '/qarm/joint_position_cmd',
            10
        )
        self.gripper_pub = self.create_publisher(
            Float64,
            '/qarm/gripper_cmd',
            10
        )
        self.led_pub = self.create_publisher(
            Float64MultiArray,
            '/qarm/led_cmd',
            10
        )
        
        # 2. Initialize the SO-101 Leader Arm
        self.get_logger().info("Connecting to SO-101 Leader Arm...")
        self.leader_config = ArmConfig()
        self.leader_arm = FTServo(config=self.leader_config, follower=False)
        
        # 3. Configure Torques: Relax everything, but freeze Joint 4
        self.freeze_wrist_pitch()

        # 4. Calibration Parameters (TUNE THESE!)
        # QArm joints: ['YAW', 'SHOULDER', 'ELBOW', 'WRIST']
        # Mapped from SO-101 indices: [0, 1, 2, 4]
        
        # If a joint moves backwards relative to the QArm, change 1.0 to -1.0
        self.joint_signs = [1.0, 1.0, 1.0, 1.0] 
        
        # If the "zero" physical position of the SO-101 doesn't match the QArm, add an offset (in radians)
        self.joint_offsets = [0.0, 0.0, 0.0, 0.0]

        # 5. Start the control loop (~50Hz)
        self.timer = self.create_timer(0.02, self.control_loop)

        # Publish green LED once subscribers have connected
        self.led_startup_timer = self.create_timer(0.5, self._publish_startup_led)
        self.get_logger().info("Teleop Bridge Active. Move the SO-101!")

    def _publish_startup_led(self):
        msg = Float64MultiArray()
        msg.data = [0.0, 1.0, 0.0]  # green
        self.led_pub.publish(msg)
        self.led_startup_timer.cancel()

    def freeze_wrist_pitch(self):
        """Disables torque for backdrivability, but locks the 4th joint (Wrist Pitch)."""
        # Disable all torques first so the arm goes limp
        self.leader_arm.arm_disable()
        time.sleep(0.1)
        
        # Enable torque ONLY for ID 4 (Wrist Pitch)
        # Note: write1ByteTxRx args are (ID, Address, Value). Address 40 is Torque Enable for STS servos.
        self.leader_arm.packetHandler.write1ByteTxRx(4, 40, 1)
        
        # Calculate the raw encoder value for 0 radians on joint index 3 (ID 4)
        min_enc = self.leader_config.min_encoder[3]
        max_enc = self.leader_config.max_encoder[3]
        min_rad = self.leader_config.min_theta[3]
        max_rad = self.leader_config.max_theta[3]
        
        target_rad = 0.5 * (min_rad + max_rad)  
        zero_encoder_val = int((target_rad - min_rad) * (max_enc - min_enc) / (max_rad - min_rad) + min_enc)
        
        # Send the command to freeze it (ID 4, position, speed, acceleration)
        self.leader_arm.packetHandler.WritePosEx(4, zero_encoder_val, 1500, 254)
        self.get_logger().info("Joint 4 (Wrist Pitch) has been frozen at 0 rad.")

    def control_loop(self):
        # Read current physical angles from the SO-101
        theta, _ = self.leader_arm.get_pose()

        # Extract the 4 main spatial joints, skipping joint 3 (the frozen wrist pitch)
        # SO-101 Indices: 0=Yaw, 1=Shoulder, 2=Elbow, 4=Wrist Roll
        raw_joints = [theta[0], theta[1], theta[2], theta[4]]

        # Apply kinematic mappings
        mapped_positions = []
        for i in range(4):
            mapped_val = (raw_joints[i] * self.joint_signs[i]) + self.joint_offsets[i]
            mapped_positions.append(mapped_val)

        # Publish joint position command
        arm_msg = Float64MultiArray()
        arm_msg.data = mapped_positions
        self.cmd_pub.publish(arm_msg)

        # Map SO-101 joint 5 (gripper) to QArm gripper [0.0 open, 1.0 closed]
        gripper_val = float(np.interp(
            theta[5],
            [self.leader_config.max_theta[5], self.leader_config.min_theta[5]],
            [0.0, 1.0]
        ))
        gripper_msg = Float64()
        gripper_msg.data = gripper_val
        self.gripper_pub.publish(gripper_msg)

        self.get_logger().info(f"Joints: {mapped_positions}  Gripper: {gripper_val:.3f}")

    def destroy_node(self):
        if rclpy.ok():
            try:
                led_msg = Float64MultiArray()
                led_msg.data = [0.0, 0.0, 0.0]
                self.led_pub.publish(led_msg)
            except Exception:
                pass
        try:
            self.leader_arm.close()
        except Exception:
            pass
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    teleop_node = SO101ToQArmTeleop()
    
    try:
        rclpy.spin(teleop_node)
    except KeyboardInterrupt:
        teleop_node.get_logger().info("Shutting down teleop bridge...")
    finally:
        teleop_node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()