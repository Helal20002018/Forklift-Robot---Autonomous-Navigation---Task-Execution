# Forklift Robot – Autonomous Navigation & Task Execution

## 📌 Project Overview

This project implements an **autonomous forklift robot (Fork\_Bot)** capable of navigating, lifting, and placing objects at predefined positions.
Using **ROS 2 Jazzy**, **Gazebo Harmonic**, and **ROS Behavior Trees**, the robot autonomously executes a sequence of tasks including navigation, lifting, waiting, lowering, and returning to the home pose.

## 🔧 My Contributions

* **Navigation & Mapping**: Integrated RPLiDAR-based SLAM for obstacle detection and autonomous navigation.
* **Behavior Tree Control**: Implemented ROS Behavior Trees to manage multi-step task execution.
* **Task Sequencing**:

  1. Navigate to the first pose → lift the object → wait 10 seconds
  2. Navigate to the second pose → lower the object → wait 10 seconds
  3. Repeat until all positions are completed
  4. Return to the **home pose** automatically
* **Simulation**: Developed and tested the system in **Gazebo Harmonic** before deployment.

## 🛠️ Tools & Technologies

* **Frameworks**: ROS 2 Jazzy, BehaviorTree.python
* **Simulation**: Gazebo Harmonic and rviz2
* **Navigation**: Nav2 + SLAM with RPLiDAR A1
* **Programming**: Python & C++ for control scripts

## 🚀 Features

* Fully autonomous **navigation and mapping**
* Intelligent **task coordination** using behavior trees
* Forklift actions (lift / lower) integrated with navigation
* Modular ROS 2 launch system for flexibility and testing

## ▶️ How to Run the Project

Open **three terminals** and run:

```bash
# Terminal 1: Spawn the robot in Gazebo
ros2 launch fork_bot spawn_robot.launch.py

# Terminal 2: Start the navigation stack
ros2 launch fork_bot navigation.launch.py

# Terminal 3: Run the behavior tree controller
ros2 launch behavior_tree_bot behavior_tree.launch.py
```

The robot will:

* Visit five predefined positions
* Perform lift/lower actions with 10-second waits
* Return to the home pose at the end of the sequence

## ✅ Outcome

* Successfully implemented a **task-based forklift robot** using ROS Behavior Trees.
* Achieved **autonomous navigation and mapping** with LiDAR and Nav2.
* Demonstrated **seamless coordination** of navigation + manipulation tasks.
* Built a **scalable framework** for warehouse automation scenarios.
