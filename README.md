# social_navigation_bt

![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C?style=flat-square&logo=c%2B%2B)
![BehaviorTree.CPP](https://img.shields.io/badge/BehaviorTree.CPP-v4-blue?style=flat-square)
![ROS](https://img.shields.io/badge/ROS-22314E?style=flat-square&logo=ros)
![License](https://img.shields.io/badge/License-MIT-green?style=flat-square)

Socially aware robot navigation package built in **C++** with **BehaviorTree.CPP v4** and **ROS**. Provides modular condition and action nodes for human-robot path conflict resolution using Pan-Tilt head tracking, yielding maneuvers, and trajectory recovery.

> **About availability:** Some files or hardware-driver packages are part of collaborative institutional research projects and are not public due to ongoing research and institutional policies.

---

## Key Features

- **Modular BehaviorTree.CPP Nodes:** Custom thread-safe node implementations.
- **Execution Flow:** Uses a `ReactiveFallback` root so social conflict-resolution subtrees immediately resume remaining mission progress once the path clears.
- **Yielding & Recovery:** Stores executed retreat displacements and heading changes on the BehaviorTree Blackboard so the robot can cleanly undo yielding maneuvers.
- **Hardware Safety:** Integrates front 2D, rear sonar, odometry, velocity slew-rate limiting, and stale-sensor watchdogs.
- **PTU Tracking:** Includes `PTUManager` to enable/disable Pan-Tilt head tracking based on active human detections.

---

## Execution Overview

```mermaid
flowchart TD
    Root["RootTree (ReactiveFallback)"] --> Social["SocialInteractionTree (Fallback)"]
    Root --> Drive["DriveStraightConstant / NavigateToGoal"]

    Social --> Close["Immediate Zone: StopBase + Audio Prompt"]
    Social --> Frontal["Frontal Conflict: Side Clearance Check (/scan)"]
    Social --> Lateral["Lateral Conflict: Arc Yield or In-Place Orientation"]

    Frontal -->|Side Clear| Arc["ReverseInArc -> WaitUntilClearRot -> ForwardInArc"]
    Frontal -->|Confined Space| Linear["MoveStraightBack -> WaitUntilClear -> MoveStraightForward"]
```

---

## Custom BehaviorTree.CPP Nodes

| Type | Node Name | Role |
| :--- | :--- | :--- |
| **Condition** | `IsHumanInRegion` / `IsRegionClear` | Evaluates whether `/uv_human/base_link_pose` occupies or clears a configured interaction region. |
| **Condition** | `IsHumanApproaching` / `IsHumanStill` | Checks pedestrian motion state from `/uv_human/absolute_velocity`. |
| **Condition** | `IsHumanOnSide` | Determines left/right pedestrian lateral offset with dead-band filtering. |
| **Condition** | `IsSideClear` | Verifies lateral obstacle clearance from `/scan` before executing arc maneuvers. |
| **Condition** | `IsAnyHumanPresent` | Watchdog-guarded check for active human pose messages. |
| **Action** | `ReverseInArc` / `ForwardInArc` | Slew-limited curvilinear retreat (rear-sonar guarded) and Blackboard-based recovery. |
| **Action** | `MoveStraightBack` / `MoveStraightForward` | Odometry-tracked linear backup and forward restoration. |
| **Action** | `RotateInPlace` | Closed-loop in-place rotation toward lateral regions when side clearance is unavailable. |
| **Action** | `DriveStraightConstant` | Cruise controller with heading hold and front-scan obstacle pause/resume. |
| **Action** | `StopBase` / `NavigateToGoal` / `PlayAudio` | Cancels `move_base` goals, halts `/cmd_vel`, and triggers `sound_play` voice cues. |

---

## Repository Structure

```text
social_navigation_bt/
├── config/
│   └── social_nav_params.yaml           # Runtime region, velocity, and clearance parameters
├── include/social_navigation_bt/
│   ├── actions.h                        # BT action node declarations
│   ├── conditions.h                     # BT condition node declarations
│   └── utils.h                          # Region helpers & velocity ramp utility
├── launch/
│   └── social_navigation.launch         # ROS launch configuration
├── src/
│   ├── main.cpp                         # Node entry point, BT factory & PTUManager
│   ├── actions.cpp                      # Motion primitives & safety interlocks
│   └── conditions.cpp                   # Human state & clearance evaluators
└── trees/
    ├── social_conflict_r1_r2.xml        # Close-range safety & linear backup tree
    ├── social_conflict_r1_r3.xml        # Frontal corridor conflict resolution tree
    └── social_conflict_r1_r4_r5.xml     # Full frontal + lateral conflict resolution tree
```

---

## Build & Usage

### Prerequisites
- Ubuntu + ROS (`roscpp`, `actionlib`, `move_base_msgs`, `sound_play`, `tf2`)
- [`BehaviorTree.CPP` v4](https://github.com/BehaviorTree/BehaviorTree.CPP)

### Compile & Launch
```bash
cd ~/catkin_ws/src
git clone https://github.com/JHermosillaD/social_navigation_bt.git
cd ~/catkin_ws
catkin build social_navigation_bt
source devel/setup.bash

roslaunch social_navigation_bt social_navigation.launch
```