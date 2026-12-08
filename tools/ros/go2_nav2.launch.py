"""Run one SLAM or Nav2 episode on the existing Go2 relay (V1 factory_hall & V2 factory_v2)."""
import json
import os
from pathlib import Path
import sys

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler,
    Shutdown,
)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
SITE = ROOT / "sites/factory_hall/site.json"  # preserved for V1 callers
SIM = {"use_sim_time": True}

SITE_PROFILES = {
    "factory_hall": {
        "live_domain": "42",
        "replay_domain": "43",
        "slam_yaml": HERE / "go2_slam.yaml",
        "nav2_yaml": HERE / "go2_nav2.yaml",
        "profile_json": ROOT / "sites/factory_hall/site.json",
        "profile_key": "nav2",
        "default_supervisor": False,
    },
    "factory_v2": {
        "live_domain": "45",
        "replay_domain": "46",
        "slam_yaml": HERE / "go2_slam_factory_v2.yaml",
        "nav2_yaml": HERE / "go2_nav2_factory_v2.yaml",
        "profile_json": ROOT / "sites/factory_v2/nav2/nav2_calibration.json",
        "profile_key": None,
        "default_supervisor": True,
    },
}


def load_nav2_profile(site_name: str) -> tuple[dict, Path, dict]:
    if site_name not in SITE_PROFILES:
        raise ValueError(f"Unsupported site {site_name!r}; expected one of {sorted(SITE_PROFILES)}")
    spec = SITE_PROFILES[site_name]
    raw = json.loads(spec["profile_json"].read_text(encoding="utf-8"))
    profile = raw[spec["profile_key"]] if spec["profile_key"] else raw
    return spec, spec["profile_json"].parent, profile


def episode(context):
    mode = LaunchConfiguration("mode").perform(context)
    site_name = LaunchConfiguration("site").perform(context) or "factory_hall"
    use_supervisor_arg = LaunchConfiguration("use_supervisor").perform(context) or "auto"
    backend_url = LaunchConfiguration("backend_url").perform(context) or ""

    if site_name not in SITE_PROFILES:
        raise ValueError(f"Unsupported site {site_name!r}; expected factory_hall or factory_v2")
    spec = SITE_PROFILES[site_name]
    live_domain = spec["live_domain"]
    replay_domain = spec["replay_domain"]
    domain = os.environ.get("ROS_DOMAIN_ID")
    if domain not in (live_domain, replay_domain):
        raise ValueError(
            f"For site={site_name}, set ROS_DOMAIN_ID={live_domain} (live) or {replay_domain} (replay)"
        )

    use_supervisor = (
        spec["default_supervisor"]
        if use_supervisor_arg == "auto"
        else use_supervisor_arg.lower() in ("1", "true", "yes")
    )
    drive = mode == "navigation" and domain == live_domain

    # Keep single /cmd_vel publisher invariant: when obstacle_supervisor drives /cmd_vel
    # in Factory V2 navigation, nav2_episode runs as clock watchdog only.
    guard_cmd = [sys.executable, str(HERE / "nav2_episode.py"), "--site", site_name]
    if drive and not use_supervisor:
        guard_cmd.append("--drive")
    guard = ExecuteProcess(cmd=guard_cmd, output="screen")

    if mode == "mapping":
        nodes = [Node(package="slam_toolbox", executable="async_slam_toolbox_node",
                      name="slam_toolbox", parameters=[str(spec["slam_yaml"]), SIM],
                      output="screen")]
    elif mode == "navigation":
        _spec, profile_dir, profile = load_nav2_profile(site_name)
        map_override = LaunchConfiguration("map").perform(context)
        initial_override = LaunchConfiguration("initial_pose").perform(context)
        if domain == live_domain and (map_override or initial_override not in ("", "spawn")):
            raise ValueError("Save the live map and initial pose in the site profile")
        map_file = Path(map_override) if map_override else (
            profile_dir / profile["map_yaml"] if profile.get("map_yaml") else None)
        if map_file is None or not map_file.is_file():
            raise ValueError("Save the LiDAR map and calibrate the site first")
        if initial_override == "spawn":
            initial = profile["calibration"]["map_pose_at_factory_spawn"]
        else:
            initial = json.loads(initial_override) if initial_override else profile["initial_pose"]
        if initial is None:
            raise ValueError("Set a measured initial pose in the map frame")
        params = str(spec["nav2_yaml"])
        nodes = [
            Node(package="nav2_map_server", executable="map_server", name="map_server",
                 parameters=[SIM, {"yaml_filename": str(map_file.resolve())}], output="screen"),
            Node(package="nav2_amcl", executable="amcl", name="amcl", output="screen",
                 parameters=[params, {"set_initial_pose": True, "initial_pose": {
                     "x": float(initial["x"]), "y": float(initial["y"]), "z": 0.0,
                     "yaw": float(initial["yaw_rad"])}}]),
            Node(package="nav2_planner", executable="planner_server", name="planner_server",
                 parameters=[params], output="screen"),
            Node(package="nav2_controller", executable="controller_server", name="controller_server",
                 parameters=[params], output="screen", remappings=[("cmd_vel", "/go2/nav2_cmd_vel")]),
            Node(package="nav2_bt_navigator", executable="bt_navigator", name="bt_navigator",
                 parameters=[params, {
                     "default_nav_to_pose_bt_xml": str(HERE / "go2_navigate.xml"),
                     "default_nav_through_poses_bt_xml": str(HERE / "go2_navigate_through.xml"),
                 }],
                 output="screen"),
            Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
                 name="lifecycle_manager_navigation", output="screen",
                 parameters=[SIM, {"autostart": True, "node_names": [
                     "map_server", "amcl", "planner_server", "controller_server", "bt_navigator"]}]),
        ]
        if use_supervisor:
            sup_cmd = [
                sys.executable, str(HERE / "obstacle_supervisor.py"),
                "--cmd-vel-type", "twist_stamped",
            ]
            if drive:
                sup_cmd.append("--drive")
            if backend_url:
                sup_cmd.extend(["--backend-url", backend_url])
            nodes.append(ExecuteProcess(cmd=sup_cmd, output="screen"))
    else:
        raise ValueError("Mode must be mapping or navigation")
    processes = [guard, *nodes]
    return [
        *[RegisterEventHandler(OnProcessExit(
            target_action=process, on_exit=[Shutdown(reason="Go2 episode process exited")],
        )) for process in processes],
        *processes,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("mode", choices=["mapping", "navigation"]),
        DeclareLaunchArgument("site", default_value="factory_hall",
                              choices=["factory_hall", "factory_v2"],
                              description="Site profile (default: factory_hall for V1 compatibility)"),
        DeclareLaunchArgument("map", default_value="", description="Replay-only map YAML override"),
        DeclareLaunchArgument("initial_pose", default_value="", description="spawn or replay-only JSON pose"),
        DeclareLaunchArgument("use_supervisor", default_value="auto",
                              description="auto (true for factory_v2, false for factory_hall), true, or false"),
        DeclareLaunchArgument("backend_url", default_value="",
                              description="Optional Backend API base URL for supervisor event reporting"),
        OpaqueFunction(function=episode),
    ])
