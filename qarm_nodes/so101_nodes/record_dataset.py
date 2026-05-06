#!/usr/bin/env python3
"""
Record a LeRobot-compatible dataset by teleoperating the QArm
with the SO-101 leader arm.

Keyboard controls (OpenCV window must be in focus):
  R  —  start a new episode
  S  —  stop and save the current episode
  Q  —  quit (consolidates the dataset before exit)
"""
import cv2
import pyrealsense2 as rs
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64, Float64MultiArray
from sensor_msgs.msg import JointState
import torch
import numpy as np
import time
from typing import Optional
from pathlib import Path
from lerobot.datasets.lerobot_dataset import LeRobotDataset

from so101_nodes.leader import ArmConfig
from so101_nodes.servo import FTServo

# ---------------------------------------------------------------------------
# Configuration — edit before running
# ---------------------------------------------------------------------------
REPO_ID          = ""   # Hugging Face repo ID
ROOT_DIR         = ""   # Local path to save dataset
FPS              = 30
TASK_DESCRIPTION = ""   # Task description (= language instruction)

# Kinematic calibration — must match teleop_node.py
# Flip a sign to -1.0 if a QArm joint moves in the wrong direction.
JOINT_SIGNS   = [-1.0,  1.0,  1.0,  -1.0]   # [yaw, shoulder, elbow, wrist]
JOINT_OFFSETS = [0.0,  0.2,  0.0,  0.0]    # radians

# Side Camera: Intel RealSense D435I
CAMERA_RS_CFG = dict(
    camera_type="realsense",
    device_index=7,     # check with lsusb | grep 8086 and $ v4l2-ctl --list-devices
    width=640, height=480, fps=FPS,
    rs_serial="243522074115",   # Update to your camera
)

# Gripper Camera: Intel RealSense D415
CAMERA_CV_CFG = dict(
    camera_type="realsense",
    device_index=0,     # check with lsusb | grep 8086 and $ v4l2-ctl --list-devices
    width=640, height=480, fps=FPS,
    rs_serial="051222060976",   # Update to your camera
)


# ---------------------------------------------------------------------------
# Camera wrapper (from record_data.py)
# ---------------------------------------------------------------------------
class CameraSource:
    """Thin wrapper around OpenCV or RealSense colour streams."""

    def __init__(self, camera_type: str, device_index: int,
                 width: int, height: int, fps: int,
                 rs_serial: Optional[str] = None):
        self.camera_type = camera_type
        self.cap = None
        self.pipeline = None
        self.first_frame = None

        if camera_type == "realsense":
            self._init_realsense(rs_serial, width, height, fps)
        else:
            self._init_opencv(device_index, width, height, fps)

        if self.first_frame is None:
            raise RuntimeError("Camera did not produce a frame during init.")
        self.frame_shape = self.first_frame.shape   # (H, W, C)

    def _init_realsense(self, serial, width, height, fps):
        self.pipeline = rs.pipeline()
        cfg = rs.config()
        if serial:
            cfg.enable_device(serial)
        cfg.enable_stream(rs.stream.color, width, height, rs.format.bgr8, fps)
        self.pipeline.start(cfg)
        for _ in range(5):                          # warm-up frames
            frames = self.pipeline.wait_for_frames()
            cf = frames.get_color_frame()
            if cf:
                self.first_frame = np.asanyarray(cf.get_data())
        if self.first_frame is None:
            self.pipeline.stop()
            raise RuntimeError("RealSense warm-up failed.")

    def _init_opencv(self, index, width, height, fps):
        self.cap = cv2.VideoCapture(index)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH,  width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        self.cap.set(cv2.CAP_PROP_FPS,          fps)
        ret, frame = self.cap.read()
        if not ret:
            raise RuntimeError("OpenCV camera not found.")
        self.first_frame = frame

    def read(self):
        if self.camera_type == "realsense":
            frames = self.pipeline.wait_for_frames()
            cf = frames.get_color_frame()
            if not cf:
                return False, None
            return True, np.asanyarray(cf.get_data())
        return self.cap.read()

    def release(self):
        if self.pipeline:
            self.pipeline.stop()
        if self.cap:
            self.cap.release()


class QArmRecorderNode(Node):
    """
    Minimal ROS 2 node that publishes QArm commands and reads back joint
    feedback for the observation.state field of the dataset.

    Feedback topics — adjust if your QArm driver uses different names:
      /qarm/joint_position   (Float64MultiArray, 4 joints)
      /qarm/gripper_position (Float64, 0=open … 1=closed)
    """

    def __init__(self):
        super().__init__('qarm_dataset_recorder')

        # Command publishers (mirrors teleop_node.py)
        self.cmd_pub     = self.create_publisher(Float64MultiArray, '/qarm/joint_position_cmd', 10)
        self.gripper_pub = self.create_publisher(Float64,           '/qarm/gripper_cmd',        10)
        self.led_pub     = self.create_publisher(Float64MultiArray, '/qarm/led_cmd',            10)

        # Latest QArm feedback — populated by subscribers below
        self.qarm_joints  = np.zeros(4, dtype=np.float32)  # [yaw, shoulder, elbow, wrist]
        self.qarm_gripper = np.float32(0.0)                # 0=open, 1=closed

        self.create_subscription(JointState, '/qarm/joint_states',
                                 self._cb_joints,  10)

    def _cb_joints(self, msg: JointState):
        if len(msg.position) >= 5:
            self.qarm_joints[:] = msg.position[:4]
            self.qarm_gripper = np.float32(msg.position[4])
        elif len(msg.position) >= 4:
            self.qarm_joints[:] = msg.position[:4]

    def publish_cmd(self, arm_positions: list, gripper_val: float):
        arm_msg = Float64MultiArray()
        arm_msg.data = list(arm_positions)
        self.cmd_pub.publish(arm_msg)

        grip_msg = Float64()
        grip_msg.data = float(gripper_val)
        self.gripper_pub.publish(grip_msg)

    def publish_led(self, r: float, g: float, b: float):
        msg = Float64MultiArray()
        msg.data = [float(r), float(g), float(b)]
        self.led_pub.publish(msg)


def freeze_wrist_pitch(leader: FTServo, cfg: ArmConfig):
    """Back-drive all SO-101 joints freely except Joint 4 (Wrist Pitch),
    which is locked at its neutral position because the QArm has no
    corresponding DOF."""
    leader.arm_disable()
    time.sleep(0.1)

    # Torque Enable register (addr 40) for servo ID 4
    leader.packetHandler.write1ByteTxRx(4, 40, 1)

    # Lock at the midpoint of the encoder range (≈ 0 rad on the QArm axis)
    min_enc = cfg.min_encoder[3]
    max_enc = cfg.max_encoder[3]
    min_rad = cfg.min_theta[3]
    max_rad = cfg.max_theta[3]
    target_rad = 0.5 * (min_rad + max_rad)
    target_enc = int((target_rad - min_rad) * (max_enc - min_enc) / (max_rad - min_rad) + min_enc)
    leader.packetHandler.WritePosEx(4, target_enc, 1500, 254)
    print("Joint 4 (Wrist Pitch) frozen at neutral.")


def read_leader(leader: FTServo, cfg: ArmConfig):
    """Return (arm_positions[4], gripper_val) from the SO-101 leader arm.

    SO-101 joint mapping → QArm:
      index 0 → Yaw
      index 1 → Shoulder
      index 2 → Elbow
      index 4 → Wrist Roll   (index 3 is the frozen Wrist Pitch — skipped)
      index 5 → Gripper
    """
    theta, _ = leader.get_pose()
    raw = [theta[0], theta[1], theta[2], theta[4]]
    arm = [(raw[i] * JOINT_SIGNS[i]) + JOINT_OFFSETS[i] for i in range(4)]
    gripper = float(np.interp(
        theta[5],
        [cfg.min_theta[5], cfg.max_theta[5]],
        [1.0, 0.0],
    ))
    return arm, gripper


def init_dataset(cam_rs: CameraSource, cam_cv: CameraSource) -> LeRobotDataset:
    H_rs, W_rs, C_rs = cam_rs.frame_shape
    H_cv, W_cv, C_cv = cam_cv.frame_shape
    dataset_path = Path(ROOT_DIR)

    if dataset_path.exists():
        print(f"Resuming existing dataset from {ROOT_DIR} ...")
        return LeRobotDataset.resume(repo_id=REPO_ID, root=ROOT_DIR)

    print("Creating new dataset ...")
    return LeRobotDataset.create(
        repo_id=REPO_ID,
        fps=FPS,
        root=ROOT_DIR,
        features={
            "observation.images.realsense": {
                "dtype": "video",
                "shape": (C_rs, H_rs, W_rs),
                "names": ["channel", "height", "width"],
            },
            "observation.images.opencv": {
                "dtype": "video",
                "shape": (C_cv, H_cv, W_cv),
                "names": ["channel", "height", "width"],
            },
            # QArm state from hardware feedback: 4 arm joints + 1 gripper
            "observation.state": {
                "dtype": "float32",
                "shape": (5,),
                "names": ["yaw", "shoulder", "elbow", "wrist", "gripper"],
            },
            # Leader-arm commands sent to the QArm: same layout
            "action": {
                "dtype": "float32",
                "shape": (5,),
                "names": ["yaw", "shoulder", "elbow", "wrist", "gripper"],
            },
        },
    )


def main():
    rclpy.init()
    node = QArmRecorderNode()

    print("Connecting to SO-101 leader arm ...")
    leader_cfg = ArmConfig()
    leader     = FTServo(config=leader_cfg, follower=False)
    freeze_wrist_pitch(leader, leader_cfg)

    print("Initialising cameras ...")
    cam_rs = CameraSource(**CAMERA_RS_CFG)
    cam_cv = CameraSource(**CAMERA_CV_CFG)
    print(f"  RealSense : {cam_rs.frame_shape[1]}x{cam_rs.frame_shape[0]}")
    print(f"  OpenCV    : {cam_cv.frame_shape[1]}x{cam_cv.frame_shape[0]}")

    dataset     = init_dataset(cam_rs, cam_cv)
    episode_idx = dataset.num_episodes
    recording   = False

    node.publish_led(0, 1, 0)   # green = ready
    print(f"\nReady — next episode index: {episode_idx}")
    print("  R = start episode   |   S = stop/save   |   Q = quit\n")

    cv2.namedWindow("RealSense", cv2.WINDOW_AUTOSIZE | cv2.WINDOW_GUI_NORMAL)
    cv2.namedWindow("OpenCV Camera", cv2.WINDOW_AUTOSIZE | cv2.WINDOW_GUI_NORMAL)

    loop_period = 1.0 / FPS

    try:
        while rclpy.ok():
            t0 = time.time()

            rclpy.spin_once(node, timeout_sec=0.0)

            # --- Read leader arm ---
            arm_pos, gripper_val = read_leader(leader, leader_cfg)

            # --- Send commands to QArm ---
            node.publish_cmd(arm_pos, gripper_val)

            # --- Read cameras ---
            ret_rs, frame_rs = cam_rs.read()
            ret_cv, frame_cv = cam_cv.read()
            if not (ret_rs and ret_cv):
                print("Camera read failed — exiting.")
                break

            # --- Record frame ---
            if recording:
                action = np.array(arm_pos + [gripper_val], dtype=np.float32)
                state  = np.concatenate(
                    [node.qarm_joints, [node.qarm_gripper]]
                ).astype(np.float32)

                rs_rgb = cv2.cvtColor(frame_rs, cv2.COLOR_BGR2RGB)
                cv_rgb = cv2.cvtColor(frame_cv, cv2.COLOR_BGR2RGB)

                dataset.add_frame({
                    "observation.images.realsense": torch.from_numpy(rs_rgb).permute(2, 0, 1),
                    "observation.images.opencv":    torch.from_numpy(cv_rgb).permute(2, 0, 1),
                    "observation.state": torch.from_numpy(state),
                    "action":            torch.from_numpy(action),
                    "task":              TASK_DESCRIPTION,
                })

            # --- Display (red dot = recording) ---
            disp_rs = cv2.resize(frame_rs.copy(), (640, 480))
            disp_cv = cv2.resize(frame_cv.copy(), (640, 480))
            if recording:
                cv2.circle(disp_rs, (30, 30), 15, (0, 0, 255), -1)
                cv2.circle(disp_cv, (30, 30), 15, (0, 0, 255), -1)
            cv2.imshow("RealSense",     disp_rs)
            cv2.imshow("OpenCV Camera", disp_cv)

            # --- Keyboard input ---
            key = cv2.waitKey(1) & 0xFF

            if key == ord('q'):
                break
            elif key == ord('r') and not recording:
                recording = True
                node.publish_led(1, 0, 0)   # red = recording
                print(f"[REC] Episode {episode_idx} started ...")
            elif key == ord('s') and recording:
                print(f"[SAV] Saving episode {episode_idx} ...")
                dataset.save_episode()
                episode_idx += 1
                recording   = False
                node.publish_led(0, 1, 0)   # green = ready
                print(f"      Ready for episode {episode_idx}.")

            # --- FPS limiter ---
            spare = loop_period - (time.time() - t0)
            if spare > 0:
                time.sleep(spare)

    except KeyboardInterrupt:
        print("\nInterrupted.")

    finally:
        print("Consolidating dataset (encoding videos) ...")
        try:
            dataset.consolidate()
        except AttributeError:
            dataset.finalize()          # older LeRobot API fallback

        node.publish_led(0, 0, 0)       # LEDs off
        try:
            leader.close()
        except Exception:
            pass
        cam_rs.release()
        cam_cv.release()
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()
        print(f"Done. Dataset saved to: {ROOT_DIR}")


if __name__ == "__main__":
    main()
