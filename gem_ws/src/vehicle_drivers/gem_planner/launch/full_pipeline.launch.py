"""
full_pipeline.launch.py  –  CS588 Team 6
Launches the complete autonomous driving pipeline on the real GEM e4.

Usage:
  # Full pipeline with VLM (default, requires GPU + model download):
  ros2 launch gem_planner full_pipeline.launch.py

  # VLM in mock/rule-based mode (no GPU needed, VLM node still runs):
  ros2 launch gem_planner full_pipeline.launch.py vlm_backend:=mock

  # No VLM at all – YOLO-only safety decisions:
  ros2 launch gem_planner full_pipeline.launch.py use_vlm:=false

  # Custom waypoints:
  ros2 launch gem_planner full_pipeline.launch.py waypoint_file:=/path/to/track.csv
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # ── args ──────────────────────────────────────────────────────────────────
    cam_topic  = LaunchConfiguration("camera_topic")
    vlm_back   = LaunchConfiguration("vlm_backend")
    vlm_model  = LaunchConfiguration("vlm_model")
    use_vlm    = LaunchConfiguration("use_vlm")
    wp_file    = LaunchConfiguration("waypoint_file")
    wp_mode    = LaunchConfiguration("waypoint_mode")
    veh_name   = LaunchConfiguration("vehicle_name")

    args = [
        DeclareLaunchArgument("camera_topic",
            default_value="/zed2/zed_node/rgb/image_rect_color"),
        DeclareLaunchArgument("vlm_backend",  default_value="paligemma"),
        DeclareLaunchArgument("vlm_model",
            default_value="google/paligemma2-3b-ft-docci-448"),
        DeclareLaunchArgument("use_vlm",      default_value="true",
            description="Set false to run YOLO-only (no VLM node, no VLM watchdog)"),
        DeclareLaunchArgument("waypoint_file", default_value=""),
        DeclareLaunchArgument("waypoint_mode", default_value="cartesian"),
        DeclareLaunchArgument("vehicle_name",  default_value="gem_e4"),
    ]

    # ── nodes ─────────────────────────────────────────────────────────────────
    yolo_node = Node(
        package="gem_yolo",
        executable="yolo_node",
        name="yolo_node",
        output="screen",
        parameters=[{
            "camera_topic": cam_topic,
            "model":        "yolov8m.pt",
            "confidence":   0.45,
        }],
    )

    vlm_node = Node(
        package="gem_vlm",
        executable="vlm_node",
        name="vlm_node",
        output="screen",
        condition=IfCondition(use_vlm),
        parameters=[{
            "camera_topic":   cam_topic,
            "backend":        vlm_back,
            "model_id":       vlm_model,
            "max_new_tokens": 5,
            "publish_rate":   2.0,
        }],
    )

    safety_node = Node(
        package="gem_safety",
        executable="safety_layer",
        name="safety_layer_node",
        output="screen",
        parameters=[{
            "use_vlm": use_vlm,
        }],
    )

    state_machine_node = Node(
        package="gem_planner",
        executable="state_machine",
        name="state_machine_node",
        output="screen",
        parameters=[{
            "speed_proceed":    2.5,
            "speed_slow":       1.0,
            "speed_yield":      0.5,
            "min_stop_hold_s":  2.0,
            "downgrade_hold_s": 1.5,
        }],
    )

    planner_node = Node(
        package="gem_planner",
        executable="trajectory_planner",
        name="trajectory_planner_node",
        output="screen",
        parameters=[{
            "waypoint_mode":  wp_mode,
            "waypoint_file":  wp_file,
            "vehicle_name":   veh_name,
            "lookahead_base": 3.0,
            "lookahead_gain": 0.5,
        }],
    )

    return LaunchDescription(args + [
        yolo_node,
        vlm_node,
        safety_node,
        state_machine_node,
        planner_node,
    ])
