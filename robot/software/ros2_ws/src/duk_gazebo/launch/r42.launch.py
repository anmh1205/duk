"""Run the R42 CAD reference pose in Gazebo Harmonic, with ROS 2 observation.

Static geometry only. Never substitute an open dynamic URDF tree for the
two closed four-bar legs. ROS reference transforms are not live joint states.
"""

import shutil
import tempfile
from pathlib import Path
from xml.etree import ElementTree as ET

WORLD = "duk_r42_world"
MODEL = "duk_r42"
REFERENCE_NAMESPACE = "/duk/r42/reference"


def reference_description(cad_dir):
    """Fixed-transform CAD snapshot for a separate, explicitly reference TF tree."""
    cad_dir = Path(cad_dir).resolve()
    root = ET.parse(cad_dir / "fixture-tree.urdf").getroot()
    root.set("name", "duk_r42_reference")
    for joint in root.findall("joint"):
        joint.set("type", "fixed")
        for child in list(joint):
            if child.tag not in {"origin", "parent", "child"}:
                joint.remove(child)
    for mesh in root.findall(".//mesh"):
        path = (cad_dir / mesh.attrib["filename"]).resolve(strict=True)
        if not path.is_relative_to(cad_dir):
            raise ValueError("Mesh must be local to the selected R42 CAD directory")
        mesh.set("filename", path.as_uri())
    # Use a distinct TF topic for this zero-pose description, not /tf_static.
    ET.SubElement(root, "link", name="world")
    anchor = ET.SubElement(root, "joint", name="r42_reference_anchor", type="fixed")
    ET.SubElement(anchor, "parent", link="world")
    ET.SubElement(anchor, "child", link="base_link")
    return ET.tostring(root, encoding="unicode")


def prepare(cad_dir, output_dir, mode):
    """Build static inputs without starting ROS or Gazebo."""
    from duk_description.r42 import build_r42_model

    if mode != "static":
        raise ValueError("Only the R42 static CAD reference is supported")
    model = build_r42_model(cad_dir, mode=mode)
    if model.get("name") != MODEL or model.findtext("static") not in {"true", "1"}:
        raise ValueError("Refusing to launch a model other than the static R42")
    reference = reference_description(cad_dir)
    root = ET.Element("sdf", version="1.10")
    world = ET.SubElement(root, "world", name=WORLD)
    physics = ET.SubElement(
        world, "physics", name="r42_reference_physics", type="ignored"
    )
    ET.SubElement(physics, "max_step_size").text = "0.002"
    ET.SubElement(physics, "real_time_factor").text = "1.0"
    for library, cls in [
        ("physics", "Physics"),
        ("scene-broadcaster", "SceneBroadcaster"),
    ]:
        ET.SubElement(
            world,
            "plugin",
            filename=f"gz-sim-{library}-system",
            name=f"gz::sim::systems::{cls}",
        )
    scene = ET.SubElement(world, "scene")
    ET.SubElement(scene, "ambient").text = "0.7 0.7 0.7 1"
    light = ET.SubElement(
        world, "light", name="r42_reference_light", type="directional"
    )
    ET.SubElement(light, "diffuse").text = "0.9 0.9 0.9 1"
    ET.SubElement(light, "direction").text = "-0.5 0 -1"
    world.append(model)
    output_dir.mkdir(parents=True, exist_ok=True)
    run = Path(tempfile.mkdtemp(prefix="r42-static-", dir=output_dir))
    world_path = run / "r42.world.sdf"
    ET.indent(root)
    ET.ElementTree(root).write(world_path, encoding="utf-8", xml_declaration=True)
    return world_path, reference


def supervise(action, label, *, clean_exit_ends_launch=False):
    """Fail the ROS launch if a required child stops unexpectedly."""
    from launch.actions import RegisterEventHandler, Shutdown
    from launch.event_handlers import OnProcessExit

    def on_exit(event, context):
        if context.is_shutdown:
            return None
        if clean_exit_ends_launch and event.returncode == 0:
            return [Shutdown(reason=f"{label} finished")]
        # A normal Shutdown does not propagate a process failure. A launch
        # exception stops its peers and makes the CLI return nonzero.
        raise RuntimeError(f"R42 {label} exited unexpectedly (code {event.returncode})")

    return RegisterEventHandler(OnProcessExit(target_action=action, on_exit=on_exit))


def start(context):
    from launch.actions import ExecuteProcess
    from launch.substitutions import LaunchConfiguration
    from launch_ros.actions import Node
    from launch_ros.parameter_descriptions import ParameterValue

    def arg(name):
        return LaunchConfiguration(name).perform(context)

    gui = arg("gui") == "true"
    executable = shutil.which("gz")
    if executable is None:
        raise RuntimeError("Gazebo Harmonic executable 'gz' is not on PATH")
    path, reference = prepare(
        Path(arg("cad_dir")), Path(arg("output_dir")), arg("mode")
    )
    # Harmonic's combined server/GUI wrapper can discard a child's exit
    # status. Supervise the two processes directly so a crashed server is
    # never mistaken for a clean GUI close.
    gazebo = ExecuteProcess(
        cmd=[executable, "sim", "-s", "-r", "-v", "3", str(path)], output="screen"
    )
    gazebo_gui = (
        ExecuteProcess(
            cmd=[executable, "sim", "-g", "-v", "3", str(path)], output="screen"
        )
        if gui
        else None
    )
    gz_clock = f"/world/{WORLD}/clock"
    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="r42_clock_bridge",
        namespace="/duk/r42",
        arguments=[f"{gz_clock}@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
        remappings=[(gz_clock, "/clock")],
        output="screen",
    )
    reference_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="reference_state_publisher",
        namespace=REFERENCE_NAMESPACE,
        parameters=[
            {
                "robot_description": ParameterValue(reference, value_type=str),
                "use_sim_time": True,
            }
        ],
        remappings=[
            ("/tf_static", f"{REFERENCE_NAMESPACE}/tf_static"),
            ("/tf", f"{REFERENCE_NAMESPACE}/tf"),
        ],
        output="screen",
    )
    handlers = [
        supervise(gazebo, "Gazebo server"),
        supervise(bridge, "clock bridge"),
        supervise(reference_state_publisher, "reference state publisher"),
    ]
    processes = [gazebo, bridge, reference_state_publisher]
    if gazebo_gui is not None:
        handlers.append(
            supervise(gazebo_gui, "Gazebo GUI", clean_exit_ends_launch=True)
        )
        processes.append(gazebo_gui)
    return handlers + processes


def generate_launch_description():
    from launch import LaunchDescription
    from launch.actions import DeclareLaunchArgument, OpaqueFunction

    return LaunchDescription(
        [
            DeclareLaunchArgument("cad_dir"),
            DeclareLaunchArgument("output_dir"),
            DeclareLaunchArgument(
                "gui", default_value="false", choices=["false", "true"]
            ),
            DeclareLaunchArgument("mode", default_value="static", choices=["static"]),
            OpaqueFunction(function=start),
        ]
    )
