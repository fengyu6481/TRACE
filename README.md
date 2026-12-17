# TRACE

**Memory-Guided Object Search with Visibility-Aware Reverification for an Indoor Mobile Robot**

TRACE is a research prototype for indoor object search with a JetAuto mobile robot. It combines event-based object memory, a fixed set of observation viewpoints, image-based object detection, and visibility-aware revisits. A stored observation records where and when an object was last confirmed. A search only updates that confirmation after a new image provides evidence.

This repository contains the project source, ROS 2 packages, a local dashboard, deployment scripts, and handoff contracts. Robot captures, maps, databases, logs, local machine images, and personal credentials stay outside version control.

## Project layout

- `ros2_autonomy/trace_autonomy/` contains the ROS 2 autonomy package and launch/configuration files.
- `ros2_autonomy/trace_interfaces/` contains the mission action interface.
- `offboard/src/computer_runtime/` contains the current offboard ROS 2 workspace source and robot-adapter utilities.
- `offboard/dashboard/` contains the local dashboard and search orchestration.
- `offboard/install/setup_humble.sh` installs the Ubuntu and ROS 2 Humble package prerequisites for a local WSL environment.
- `offboard/nav_baseline_1115/` contains supervised mapping, localization, and sampling entry points for the current lab setup.
- `offboard/baselines/2026-11-30_six_point_sampling/README.md` describes the archived six-point sampling baseline. Its runtime archives and captured evidence are intentionally excluded.
- `memory/`, `perception/`, and `task_manager/` contain event ingestion, perception, and task-loop prototypes.
- `team_handoff/` contains observation contracts and offline collaboration references.
- `configs/` contains example configuration.

Files under `offboard/data/` and `data/` are local experiment artifacts and are ignored by Git.

## Runtime model

The current lab setup uses a Windows development computer with WSL 2 and ROS 2 Humble for offboard processing. JetAuto supplies sensors and chassis execution. The actual robot environment, network, ROS domain IDs, maps, and observation points are machine- and session-specific. Configure them locally before launching any robot-connected process.

Do not copy private SSH keys into the repository or its deployment archives. Configure SSH authentication in the local environment and use an SSH host alias such as `jetauto`. The supervised navigation baseline accepts an alternate alias through `TRACE_JETAUTO_HOST`.

## Local dashboard

The dashboard expects a ROS 2 Humble environment and the project Python packages. From a configured WSL environment, run:

```bash
source /opt/ros/humble/setup.bash
source /home/ubuntu/ros2_ws/install/setup.bash
bash offboard/dashboard/run.sh
```

Set `TRACE_ROOT` when running from a different checkout location. Configure the robot connection and local map before starting a robot-connected task. Dashboard utilities can also be run in their local or replay modes where supported.

## ROS 2 packages

Build the autonomy and interface packages in a ROS 2 Humble workspace with their declared ROS dependencies installed:

```bash
cd ros2_autonomy
colcon build --packages-up-to trace_autonomy trace_interfaces
```

Hardware launch files reference the JetAuto ROS workspace and peripherals, so they require a configured robot environment. A successful local package build does not verify robot connectivity, navigation, or the full object-search loop.

## Search outcomes

The system distinguishes `VISIBLE_TARGET`, `CLEAR_NO_TARGET`, `UNOBSERVABLE`, and `NAVIGATION_FAILED`. A detector miss alone does not establish that a region was clearly observed. Unobservable regions remain unresolved until a paired viewpoint or another valid observation provides evidence. Search reports describe only the regions actually checked.

## Status

TRACE is an evolving course-project prototype. Some mapping, navigation, image capture, event storage, and controlled search experiments have been run. Full multi-strategy evaluation and all proposed observation-point acceptance checks remain planned work. Consult the project reports and local evidence when interpreting experimental results.

## License

No project license is currently specified. All rights reserved by default. Add a license before reuse or redistribution is intended.
