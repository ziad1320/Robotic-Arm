# 3R Robotic Arm: Kinematics & Gazebo Harmonic Simulation

This repository contains a full ROS 2 Jazzy workspace for simulating a 3-DOF planar robotic arm. It includes custom communication services, an Analytical and Numerical Inverse Kinematics (IK) solver, and a full 3D physics simulation using the new Gazebo Harmonic and `gz_ros2_control`.

**run lab7.py first to test the maths**

##  Prerequisites & System Setup

This project was built and tested on **Ubuntu 24.04 (via Windows WSL2)** using **ROS 2 Jazzy**. 

Before building the workspace, you must install several system-level dependencies for Gazebo Harmonic, ROS 2 Control, and a stable middleware (CycloneDDS) to bypass a known FastDDS crash in Jazzy.

Run these commands in your terminal:

```bash
# 1. Update your system
sudo apt update && sudo apt upgrade -y

# 2. Install ROS 2 Control and Gazebo Harmonic Bridges
sudo apt install ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-ros2controlcli -y
sudo apt install ros-jazzy-ros-gz ros-jazzy-gz-ros2-control -y

# 3. Install CycloneDDS (Required to prevent C++ controller crashes)
sudo apt install ros-jazzy-rmw-cyclonedds-cpp -y
```

## Workspace Build Instructions

Once your system is prepped, you can build the packages.

(Note for WSL/Windows Users: Ensure all files, especially ```bash rrr_arm_msgs/srv/ComputeIK.srv```, are saved with Linux (LF) line endings, not Windows (CRLF), or the C++ message compiler will fail).

```bash 
# Navigate to your workspace
cd ~/ros2_ws

# Optional: If you have a Python Virtual Environment in your src folder, 
# tell colcon to ignore it so it doesn't throw Cython errors
touch src/robo_venv/COLCON_IGNORE

# Build the entire workspace
colcon build

# Source the workspace
source install/setup.bash
```

## How to Run the Simulation

Because we are using CycloneDDS as our middleware, you must export the ```bash RMW_IMPLEMENTATION``` variable in every terminal before running the ROS commands so the nodes can communicate.

You will need **three separate terminals:**

**Terminal 1: Launch the Physics World**

This boots up Gazebo Harmonic, loads the ```bash controllers.yaml```, and spawns the URDF robot with simulated physics.

```bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
source ~/ros2_ws/install/setup.bash
ros2 launch rrr_arm_gazebo rrr_arm.launch.py
```

**Terminal 2: Start the Python IK Brain**

This starts the Inverse Kinematics service node. It listens for target coordinates, calculates the required joint angles, and publishes them to the Gazebo controllers.

```bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
source ~/ros2_ws/install/setup.bash
ros2 run rrr_arm_ik ik_service_node
```

**Terminal 3: Send a Target Command**

Use this terminal to send specific ```bash (X, Y, Z)``` coordinates to the arm. Keep Terminals 1 and 2 running, and simply re-run this command with different values to see the arm move.

```bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
source ~/ros2_ws/install/setup.bash
ros2 service call /compute_ik rrr_arm_msgs/srv/ComputeIK "{target_x: 0.8, target_y: 0.2, target_z: 0.3}"
```