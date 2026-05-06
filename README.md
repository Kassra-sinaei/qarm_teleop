# QArm ROS 2 Packages

A minimal yet comprehensive ROS 2 stack for controlling the Quanser QArm and integrating it with LeRobot for dataset recording.

This source repository contains 4 packages:
- `qarm_interfaces`: Custom interfaces (copied from Quanser academic resources).
- `qarm_nodes`: Hardware interfaces and ROS 2 nodes (modified from Quanser academic resources).
- `quanser_description`: Robot URDF description package.
- `quanser_moveit_config`: MoveIt 2 configuration for the QArm.

## Dependencies & Installation

### ROS 2 & MoveIt
This repository requires a working installation of **ROS 2**, **MoveIt 2**, **ros2 control** and **ros2 controllers**. 

*Note: Natively, ROS 2 packages from Quanser often require `image_transport`, but we are not using it here. Instead, images are acquired directly using `pyrealsense2`.*

### Quanser SDK
The Quanser SDK installation is the most critical step:
1. Download the Quanser SDK from [GitHub](https://github.com/quanser/quanser_sdk). 
2. Install it on your Ubuntu system following their official guidelines.
3. Ensure the Python path for the Quanser SDK is correctly set up in your environment.

## Running the Robot

To launch the robot with MoveIt and RViz, use the provided launch file in the MoveIt config package:
```bash
ros2 launch quanser_moveit_config demo.launch.py 
```
Note that because of the lack of freedom in the attitude of the End-Effector, the IK solver only minimzes the position error of the End-Effector and not its orientation. 

## LeRobot Hugging Face Integration

This package integrates with Hugging Face's LeRobot for creating and recording datasets.

### Environment Setup
1. Create a Conda environment for the LeRobot integration.
2. Install Lerobot package following the [instructions](https://huggingface.co/docs/lerobot/installation).
3. Install the **ftservo** Python SDK [github link](https://github.com/ftservo/FTServo_Python.git)
4. Verify that the conda environment works with ROS 2 `rclpy` (source your ROS 2 overlay inside conda env).
5. Install `pyrealsense2` in this environment to interface with the Realsense camera.

### Recording a Dataset

**1. Hardware Configuration**
Check the `qarm_nodes/so101_nodes/leader.py` file, which maps the radians to encoder values for the SO-101 leader arm. You must verify these values and match them with your physical hardware before proceeding. Also make sure the port name for the usb device is correctly set. (use `lerobot-find-port`)

**2. Running the Nodes**
Open two separate terminals to start data collection:

Terminal 1: Launch the QArm hardware interface.
```bash
ros2 run qarm_nodes qarm_hardware
```

Terminal 2: Activate your conda environment and run the dataset recording script.
```bash
# Ensure conda env is activated
python qarm_nodes/so101_nodes/record_dataset.py
```

### Operation Instructions

Control the data collection flow using the CV2 window and observe the physical LED on the robot:

- **🟢 Green LED:** The robot is currently being teleoperated, but it is **not recording**.
- **Press `R`:** Starts recording logic. The robot's LED changes to **🔴 Red**.
- **Press `S`:** Saves the current episode. The episode consolidation takes **~20 seconds**, and the robot will completely freeze during this process. Do not move it until the LED turns back to **🟢 Green**, indicating the robot is ready again.
- **Press `Q`:** Safely stops the code and closes the dataset.
