#!/usr/bin/env python3
"""Build Go2 + D1-550 combined URDF. Keeps original D1-only files unchanged."""
from __future__ import annotations

import argparse
import os
import sys
import xml.etree.ElementTree as ET


D1_PREFIX = "d1_"
ARM_JOINTS = [
    "Joint1", "Joint2", "Joint3", "Joint4", "Joint5", "Joint6", "Joint_L", "Joint_R",
]
LEG_JOINTS = [
    "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
    "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
    "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint",
    "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint",
]
MOUNT_XYZ = "0.02 0 0.068"


def _local(tag: str) -> str:
    return tag.split("}", 1)[-1]


def _rewrite_d1_names(root: ET.Element) -> None:
    link_map = {}
    for link in list(root.findall("link")):
        name = link.get("name")
        if name == "world":
            root.remove(link)
            continue
        new = D1_PREFIX + name
        link_map[name] = new
        link.set("name", new)

    for joint in list(root.findall("joint")):
        name = joint.get("name")
        if name == "world_to_base":
            root.remove(joint)
            continue
        joint.set("name", D1_PREFIX + name)
        parent = joint.find("parent")
        child = joint.find("child")
        if parent is not None:
            parent.set("link", link_map.get(parent.get("link"), parent.get("link")))
        if child is not None:
            child.set("link", link_map.get(child.get("link"), child.get("link")))

    for gazebo in list(root.findall("gazebo")):
        ref = gazebo.get("reference")
        if ref in ("world",):
            root.remove(gazebo)
            continue
        if ref:
            gazebo.set("reference", link_map.get(ref, D1_PREFIX + ref if not ref.startswith(D1_PREFIX) else ref))
        # Drop the D1-only trajectory / joint-state plugins; the combined model adds its own.
        plugins = [child for child in list(gazebo) if _local(child.tag) == "plugin"]
        if plugins and not gazebo.get("reference"):
            root.remove(gazebo)
            continue
        for plugin in plugins:
            gazebo.remove(plugin)


def _simplify_d1_collisions(root: ET.Element) -> None:
    """Mesh collisions are expensive on this VM; keep visuals and use simple boxes."""
    boxes = {
        "d1_base_link": ("0 0 0.04", "0.08 0.08 0.08"),
        "d1_Empty_Link1": ("0 0 0.03", "0.07 0.07 0.07"),
        "d1_Empty_Link2": ("0 0.02 0.13", "0.06 0.06 0.27"),
        "d1_Empty_Link3": ("0.02 0.02 0.03", "0.07 0.06 0.08"),
        "d1_Empty_Link4": ("0.08 0 0", "0.16 0.05 0.05"),
        "d1_Empty_Link5": ("0.04 0.02 0", "0.09 0.05 0.05"),
        # Keep the palm behind the fingers so a top-down grasp does not press the cube.
        "d1_Empty_Link6": ("0.028 0 0.005", "0.054 0.050 0.036"),
        "d1_Empty_Link_L": ("0.024 -0.001 0.000", "0.048 0.012 0.024"),
        "d1_Empty_Link_R": ("0.024 0.001 0.000", "0.048 0.012 0.024"),
    }
    for link in root.findall("link"):
        spec = boxes.get(link.get("name"))
        if not spec:
            continue
        xyz, size = spec
        for collision in link.findall("collision"):
            origin = collision.find("origin")
            if origin is None:
                origin = ET.SubElement(collision, "origin")
            origin.set("xyz", xyz)
            origin.set("rpy", "0 0 0")
            geom = collision.find("geometry")
            if geom is None:
                geom = ET.SubElement(collision, "geometry")
            for child in list(geom):
                geom.remove(child)
            box = ET.SubElement(geom, "box")
            box.set("size", size)


def _drop_copied_go2_camera_sensor(go2: ET.Element) -> None:
    """Keep the official front_camera pose, but let the combined model own the sensor.

    The standalone Go2 URDF publishes /go2/front_camera/*. The pick-place demo
    subscribes to /go2_d1/front_camera/*, so copied Go2 camera plugins are removed
    before the combined sensor is added.
    """
    for gazebo in list(go2.findall("gazebo")):
        if gazebo.get("reference") != "front_camera":
            continue
        sensors = [child for child in list(gazebo) if _local(child.tag) == "sensor"]
        if any(sensor.get("type") == "camera" for sensor in sensors):
            go2.remove(gazebo)


def _ensure_camera_link(go2: ET.Element) -> None:
    camera = None
    for link in go2.findall("link"):
        if link.get("name") == "front_camera":
            camera = link
            break
    if camera is None:
        camera = ET.SubElement(go2, "link", {"name": "front_camera"})
        joint = ET.SubElement(go2, "joint", {"name": "front_camera_joint", "type": "fixed"})
        ET.SubElement(joint, "origin", {"xyz": "0.32715 -0.00003 0.04297", "rpy": "0 0 0"})
        ET.SubElement(joint, "parent", {"link": "base"})
        ET.SubElement(joint, "child", {"link": "front_camera"})
    if camera.find("inertial") is None:
        inertial = ET.SubElement(camera, "inertial")
        ET.SubElement(inertial, "origin", {"xyz": "0 0 0", "rpy": "0 0 0"})
        ET.SubElement(inertial, "mass", {"value": "0.01"})
        ET.SubElement(inertial, "inertia", {
            "ixx": "1e-5", "ixy": "0", "ixz": "0",
            "iyy": "1e-5", "iyz": "0", "izz": "1e-5",
        })
    if camera.find("visual") is None:
        visual = ET.SubElement(camera, "visual")
        ET.SubElement(visual, "origin", {"xyz": "0 0 0", "rpy": "0 0 0"})
        geom = ET.SubElement(visual, "geometry")
        ET.SubElement(geom, "box", {"size": "0.02 0.04 0.02"})
        mat = ET.SubElement(visual, "material", {"name": "go2_camera_black"})
        ET.SubElement(mat, "color", {"rgba": "0.05 0.05 0.05 1"})


def _fix_zero_mass(go2: ET.Element) -> None:
    for link in go2.findall("link"):
        inertial = link.find("inertial")
        if inertial is None:
            inertial = ET.SubElement(link, "inertial")
            ET.SubElement(inertial, "origin", {"xyz": "0 0 0", "rpy": "0 0 0"})
            ET.SubElement(inertial, "mass", {"value": "0.001"})
            ET.SubElement(inertial, "inertia", {
                "ixx": "1e-6", "ixy": "0", "ixz": "0",
                "iyy": "1e-6", "iyz": "0", "izz": "1e-6",
            })
            continue
        mass = inertial.find("mass")
        if mass is None:
            ET.SubElement(inertial, "mass", {"value": "0.001"})
        elif float(mass.get("value", "0")) <= 0.0:
            mass.set("value", "0.001")
        inertia = inertial.find("inertia")
        if inertia is None:
            ET.SubElement(inertial, "inertia", {
                "ixx": "1e-6", "ixy": "0", "ixz": "0",
                "iyy": "1e-6", "iyz": "0", "izz": "1e-6",
            })
        else:
            for key in ("ixx", "iyy", "izz"):
                if float(inertia.get(key, "0")) <= 0.0:
                    inertia.set(key, "1e-6")


# Head pan / pitch joint names used by the demo and the Gazebo plugin.
HEAD_YAW_JOINT = "Head_lower_joint"
HEAD_PITCH_JOINT = "front_camera_joint"
# Nominal downward tilt baked into the pitch joint origin rpy.
HEAD_BASE_PITCH = 0.90


def _add_head_actuation(robot: ET.Element) -> None:
    """Turn the Go2 head into an actuated pan/tilt that carries the camera.

    Root cause of the recorded "front camera freeze": with the camera welded to
    the body at a fixed 0.90 rad tilt, the 80x64 deg FOV loses the red cube and
    the arm entirely from the carry phase onward, so every stored frame is the
    same static table+floor render (the Gazebo sensor itself keeps publishing,
    verified with a raw wire monitor plus an in-FOV cube injection test).
    Making the head aim at the cube keeps the view informative and live.

    Head_lower_joint becomes the pan (yaw, base frame +Z) joint and
    front_camera_joint becomes the pitch joint, re-parented to Head_lower.
    The pitch origin keeps the 0.90 rad nominal tilt so joint angle 0 matches
    the previous fixed camera pose; the plugin drives both by position.
    """
    yaw = None
    for joint in robot.findall("joint"):
        if joint.get("name") == HEAD_YAW_JOINT:
            yaw = joint
            break
    if yaw is not None:
        yaw.set("type", "revolute")
        axis = yaw.find("axis")
        if axis is None:
            axis = ET.SubElement(yaw, "axis")
        axis.set("xyz", "0 0 1")
        limit = yaw.find("limit")
        if limit is None:
            limit = ET.SubElement(yaw, "limit")
        limit.set("lower", "-1.55")
        limit.set("upper", "1.55")
        limit.set("effort", "5.0")
        limit.set("velocity", "3.0")
        # The stock head links carry a 0.001 kg inertia, which makes any
        # position controller numerically explosive. Give the head a sane
        # mass (gravity is disabled model-wide anyway).
        for link in robot.findall("link"):
            if link.get("name") != "Head_lower":
                continue
            inertial = link.find("inertial")
            if inertial is None:
                continue
            mass = inertial.find("mass")
            if mass is not None:
                mass.set("value", "0.5")
            inertia = inertial.find("inertia")
            if inertia is not None:
                for key in ("ixx", "iyy", "izz"):
                    inertia.set(key, "1.2e-3")

    pitch = None
    for joint in robot.findall("joint"):
        if joint.get("name") == HEAD_PITCH_JOINT:
            pitch = joint
            break
    if pitch is None or yaw is None:
        # Fall back to the old fixed-camera behaviour if the head joints are
        # missing, but still apply the downward tilt.
        _pitch_front_camera_fallback(robot)
        return
    pitch.set("type", "revolute")
    # The stock camera link has a 0.02 kg / 1e-5 inertia; that is too stiff for
    # a PD loop at the 1 ms sim step, so give the head-mounted camera mass the
    # controller can actually hold without oscillating.
    for link in robot.findall("link"):
        if link.get("name") != "front_camera":
            continue
        inertial = link.find("inertial")
        if inertial is None:
            continue
        mass = inertial.find("mass")
        if mass is not None:
            mass.set("value", "0.05")
        inertia = inertial.find("inertia")
        if inertia is not None:
            for key in ("ixx", "iyy", "izz"):
                inertia.set(key, "4e-4")
    parent = pitch.find("parent")
    if parent is not None:
        parent.set("link", "Head_lower")
    origin = pitch.find("origin")
    if origin is None:
        origin = ET.SubElement(pitch, "origin")
    # Camera offset relative to Head_lower (base-frame 0.32715,-0.00003,0.04297
    # minus Head_lower origin 0.293,0,-0.06).
    origin.set("xyz", "0.03415 -0.00003 0.10297")
    origin.set("rpy", f"0 {HEAD_BASE_PITCH} 0")
    axis = pitch.find("axis")
    if axis is None:
        axis = ET.SubElement(pitch, "axis")
    axis.set("xyz", "0 1 0")
    limit = pitch.find("limit")
    if limit is None:
        limit = ET.SubElement(pitch, "limit")
    limit.set("lower", "-0.85")
    limit.set("upper", "0.45")
    limit.set("effort", "5.0")
    limit.set("velocity", "3.0")
    dynamics = pitch.find("dynamics")
    if dynamics is None:
        dynamics = ET.SubElement(pitch, "dynamics")
    dynamics.set("damping", "0.1")


def _pitch_front_camera_fallback(robot: ET.Element) -> None:
    for joint in robot.findall("joint"):
        if joint.get("name") != HEAD_PITCH_JOINT:
            continue
        origin = joint.find("origin")
        if origin is None:
            origin = ET.SubElement(joint, "origin")
        origin.set("rpy", f"0 {HEAD_BASE_PITCH} 0")
        return


def _pitch_front_camera(robot: ET.Element) -> None:
    """Deprecated alias: the tilt now lives in _add_head_actuation."""
    return


def _append_gazebo(robot: ET.Element) -> None:
    actuated = LEG_JOINTS + [D1_PREFIX + name for name in ARM_JOINTS] + [HEAD_YAW_JOINT, HEAD_PITCH_JOINT]
    for joint in robot.findall("joint"):
        name = joint.get("name", "")
        if name in ("d1_Joint4", "d1_Joint5", "d1_Joint6"):
            limit = joint.find("limit")
            if limit is not None:
                limit.set("effort", "4")

    # Gravity off on the robot so position control can hold the arm.
    # The cube keeps gravity and is grasped by finger contact.
    finger_links = {"d1_Empty_Link_L", "d1_Empty_Link_R"}
    for link in robot.findall("link"):
        name = link.get("name")
        gazebo = ET.SubElement(robot, "gazebo", {"reference": name})
        ET.SubElement(gazebo, "gravity").text = "0"
        ET.SubElement(gazebo, "selfCollide").text = "0"
        if name in finger_links:
            ET.SubElement(gazebo, "mu1").text = "4.0"
            ET.SubElement(gazebo, "mu2").text = "4.0"
            ET.SubElement(gazebo, "kp").text = "1000000.0"
            ET.SubElement(gazebo, "kd").text = "100.0"
            ET.SubElement(gazebo, "minDepth").text = "0.001"

    base_gz = ET.SubElement(robot, "gazebo", {"reference": "base"})
    ET.SubElement(base_gz, "kinematic").text = "1"
    ET.SubElement(base_gz, "gravity").text = "0"

    camera = ET.SubElement(robot, "gazebo", {"reference": "front_camera"})
    sensor = ET.SubElement(camera, "sensor", {"name": "front_camera", "type": "camera"})
    ET.SubElement(sensor, "always_on").text = "true"
    ET.SubElement(sensor, "update_rate").text = "10"
    ET.SubElement(sensor, "visualize").text = "false"
    cam = ET.SubElement(sensor, "camera", {"name": "front"})
    ET.SubElement(cam, "horizontal_fov").text = "1.396"
    image = ET.SubElement(cam, "image")
    ET.SubElement(image, "width").text = "320"
    ET.SubElement(image, "height").text = "240"
    ET.SubElement(image, "format").text = "R8G8B8"
    clip = ET.SubElement(cam, "clip")
    ET.SubElement(clip, "near").text = "0.05"
    ET.SubElement(clip, "far").text = "8.0"
    plugin = ET.SubElement(sensor, "plugin", {
        "name": "front_camera_controller",
        "filename": "libgazebo_ros_camera.so",
    })
    ros = ET.SubElement(plugin, "ros")
    ET.SubElement(ros, "namespace").text = "/go2_d1"
    ET.SubElement(ros, "remapping").text = "image_raw:=front_camera/image_raw"
    ET.SubElement(ros, "remapping").text = "camera_info:=front_camera/camera_info"
    ET.SubElement(plugin, "camera_name").text = "front_camera"
    ET.SubElement(plugin, "frame_name").text = "front_camera"

    block = ET.SubElement(robot, "gazebo")
    traj = ET.SubElement(block, "plugin", {
        "name": "go2_d1_joint_position_control",
        "filename": "libgo2_d1_joint_position_control.so",
    })
    ros = ET.SubElement(traj, "ros")
    ET.SubElement(ros, "namespace").text = "/"
    ET.SubElement(traj, "topic").text = "/go2_d1/set_joint_trajectory"

    js = ET.SubElement(block, "plugin", {
        "name": "gazebo_ros_joint_state_publisher",
        "filename": "libgazebo_ros_joint_state_publisher.so",
    })
    ros = ET.SubElement(js, "ros")
    ET.SubElement(ros, "namespace").text = "/"
    ET.SubElement(ros, "remapping").text = "joint_states:=/joint_states"
    ET.SubElement(js, "update_rate").text = "30"
    for joint in actuated:
        ET.SubElement(js, "joint_name").text = joint

    p3d = ET.SubElement(block, "plugin", {
        "name": "gazebo_ros_p3d",
        "filename": "libgazebo_ros_p3d.so",
    })
    ros = ET.SubElement(p3d, "ros")
    ET.SubElement(ros, "namespace").text = "/"
    ET.SubElement(ros, "remapping").text = "odom:=/go2_d1/odom"
    ET.SubElement(p3d, "body_name").text = "base"
    ET.SubElement(p3d, "frame_name").text = "world"
    ET.SubElement(p3d, "update_rate").text = "20"


def build(go2_urdf: str, d1_urdf: str, output: str) -> None:
    go2 = ET.parse(go2_urdf).getroot()
    d1 = ET.parse(d1_urdf).getroot()
    go2.set("name", "go2_d1")

    _fix_zero_mass(go2)
    _drop_copied_go2_camera_sensor(go2)
    _ensure_camera_link(go2)
    _add_head_actuation(go2)
    _rewrite_d1_names(d1)
    _simplify_d1_collisions(d1)

    for child in list(d1):
        go2.append(child)

    mount = ET.SubElement(go2, "joint", {"name": "go2_d1_mount", "type": "fixed", "dont_collapse": "true"})
    ET.SubElement(mount, "origin", {"xyz": MOUNT_XYZ, "rpy": "0 0 0"})
    ET.SubElement(mount, "parent", {"link": "base"})
    ET.SubElement(mount, "child", {"link": "d1_base_link"})

    grasp = ET.SubElement(go2, "link", {"name": "d1_grasp_frame"})
    inertial = ET.SubElement(grasp, "inertial")
    ET.SubElement(inertial, "origin", {"xyz": "0 0 0", "rpy": "0 0 0"})
    ET.SubElement(inertial, "mass", {"value": "0.001"})
    ET.SubElement(inertial, "inertia", {
        "ixx": "1e-6", "ixy": "0", "ixz": "0",
        "iyy": "1e-6", "iyz": "0", "izz": "1e-6",
    })
    gj = ET.SubElement(go2, "joint", {"name": "d1_grasp_joint", "type": "fixed", "dont_collapse": "true"})
    ET.SubElement(gj, "origin", {"xyz": "0.098 0 0.003", "rpy": "0 0 0"})
    ET.SubElement(gj, "parent", {"link": "d1_Empty_Link6"})
    ET.SubElement(gj, "child", {"link": "d1_grasp_frame"})

    _append_gazebo(go2)

    os.makedirs(os.path.dirname(output) or ".", exist_ok=True)
    tree = ET.ElementTree(go2)
    # spawn_entity.py rejects a Unicode robot_description that still has an
    # XML encoding declaration, so write a plain URDF fragment.
    tree.write(output, encoding="unicode", xml_declaration=False)
    print(f"Wrote combined URDF: {output}")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--go2-urdf", required=True)
    parser.add_argument("--d1-urdf", required=True)
    parser.add_argument("--output", required=True)
    args = parser.parse_args()
    if not os.path.isfile(args.go2_urdf):
        sys.exit(f"Go2 URDF not found: {args.go2_urdf}")
    if not os.path.isfile(args.d1_urdf):
        sys.exit(f"D1 URDF not found: {args.d1_urdf}")
    build(args.go2_urdf, args.d1_urdf, args.output)


if __name__ == "__main__":
    main()
