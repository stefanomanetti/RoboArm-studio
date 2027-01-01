#!/bin/bash
# Prepara l'archivio pose SQLite per RViz (idempotente)
source /opt/ros/jazzy/setup.bash
if ! ros2 pkg prefix warehouse_ros_sqlite >/dev/null 2>&1; then
  echo "     Installo warehouse_ros_sqlite (solo la prima volta)..."
  if [ -f /etc/apt/sources.list.d/ros2.list ] && [ -f /etc/apt/sources.list.d/ros2.sources ]; then
    mv /etc/apt/sources.list.d/ros2.list /root/ros2.list.bak
  fi
  apt-get update -qq && apt-get install -y -qq ros-jazzy-warehouse-ros-sqlite >/dev/null
fi
L=/root/colcon_ws/install/mecharm_moveit_config/share/mecharm_moveit_config/launch/moveit_rviz.launch.py
if [ -f "$L" ] && [ ! -f "$L.orig" ]; then cp "$L" "$L.orig"; fi
cat > "$L" <<'PYEOF'
# RViz per mechArm con archivio pose SQLite (Stored States / Stored Scenes)
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder(
        "firefighter", package_name="mecharm_moveit_config"
    ).to_moveit_configs()

    rviz_config = DeclareLaunchArgument(
        "rviz_config",
        default_value=str(moveit_config.package_path / "config/moveit.rviz"),
    )
    warehouse = {
        "warehouse_plugin": "warehouse_ros_sqlite::DatabaseConnection",
        "warehouse_host": "/root/pose_mecharm.sqlite",
        "warehouse_port": 33829,
    }
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        output="log",
        arguments=["-d", LaunchConfiguration("rviz_config")],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.planning_pipelines,
            moveit_config.robot_description_kinematics,
            moveit_config.joint_limits,
            warehouse,
        ],
    )
    return LaunchDescription([rviz_config, rviz])
PYEOF
echo "     Archivio pose: /root/pose_mecharm.sqlite"
