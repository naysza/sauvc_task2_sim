# sauvc_task2_sim - SAUVC Task 2 Target Acquisition

Terminal-testable ROS 2 Humble package for the SAUVC Target Acquisition task.

The package follows the same pattern as the Task 1 reference:

- `mock_target_arena_node.py` publishes simulated drum, pinger, depth, and drop confirmation state.
- `task2_bt_executor` subscribes to mock topics and writes values to the BehaviorTree blackboard.
- `SAUVC_Task2_Target_Acquisition.xml` defines the target acquisition behavior.
- Custom C++ BT nodes read/write only blackboard keys. The executor is the only ROS-facing C++ file.

## Task Logic

1. Dive to operational depth.
2. Search for the target zone.
3. Prefer the pinger red drum when acoustic bearing is available.
4. Otherwise prefer the visually detected blue drum.
5. Align above the selected drum.
6. Trigger the ball dropper.
7. Verify drop confirmation.

## Build

```bash
cd /Users/naysagupta/cpp/auv
colcon build --packages-select sauvc_task2_sim --symlink-install
source install/setup.bash
```

## Terminal Test

Terminal 1:

```bash
source /Users/naysagupta/cpp/auv/install/setup.bash
ros2 run sauvc_task2_sim mock_target_arena_node.py
```

Terminal 2:

```bash
source /Users/naysagupta/cpp/auv/install/setup.bash
BT_XML=$(ros2 pkg prefix sauvc_task2_sim)/share/sauvc_task2_sim/bt_trees/SAUVC_Task2_Target_Acquisition.xml
ros2 run sauvc_task2_sim task2_bt_executor --ros-args -p bt_xml_path:=$BT_XML
```

Terminal 3 optional:

```bash
ros2 topic echo /mission/cmd_vel
ros2 topic echo /mission/drop_ball
ros2 topic echo /mission/status
```

In the mock terminal, press `a` then ENTER for an automatic happy-path demo.
