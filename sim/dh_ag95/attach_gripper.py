#!/usr/bin/env python3
"""Mount the DH AG95 onto a UR arm URDF and make the fingers + UR arm joints position-controlled."""

import sys
import xml.etree.ElementTree as ET

SKIP_LINKS = {"world", "gripper_root_link", "ee_link"}
SKIP_JOINTS = {"world_fixed", "ee_fixed_joint", "gripper_base_joint"}

ACTUATED_GRIPPER = (
    "gripper_finger1_joint",
    "gripper_finger2_joint",
    "gripper_finger1_inner_knuckle_joint",
    "gripper_finger2_inner_knuckle_joint",
    "gripper_finger1_finger_tip_joint",
    "gripper_finger2_finger_tip_joint",
    "gripper_finger1_finger_joint",
    "gripper_finger2_finger_joint",
)

UR_JOINTS = (
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
)

COLORS = {
    "base_link.STL": "0.44 0.45 0.47 1",
    "crank_Link.STL": "0.28 0.29 0.31 1",
    "proximal_phalanx_Link.STL": "0.50 0.51 0.53 1",
    "rod_Link.STL": "0.18 0.19 0.20 1",
    "distal_phalanx_Link.STL": "0.56 0.57 0.59 1",
}


def mesh_file(filename: str) -> str:
    return filename.replace("\\", "/").rsplit("/", 1)[-1]


def paint(visual: ET.Element, rgba: str, name: str) -> None:
    material = visual.find("material")
    if material is None:
        material = ET.SubElement(visual, "material", {"name": name})
    else:
        material.set("name", name)
    color = material.find("color")
    if color is None:
        color = ET.SubElement(material, "color")
    color.set("rgba", rgba)


def stabilize(link: ET.Element) -> None:
    inertial = link.find("inertial")
    if inertial is None:
        return
    mass = inertial.find("mass")
    if mass is not None and float(mass.get("value", "0")) < 0.05:
        mass.set("value", "0.05")
    inertia = inertial.find("inertia")
    if inertia is None:
        return
    for key in ("ixx", "iyy", "izz"):
        value = abs(float(inertia.get(key, "0")))
        inertia.set(key, f"{max(value, 0.002):.6g}")
    for key in ("ixy", "ixz", "iyz", "iyx", "izx", "izy"):
        if inertia.get(key) is not None:
            inertia.set(key, "0")


def hold_arm(joint: ET.Element) -> None:
    if joint.get("type") == "fixed" or joint.get("name") in ACTUATED_GRIPPER:
        return
    axis = joint.find("axis")
    if axis is None:
        return
    dynamics = axis.find("dynamics")
    if dynamics is None:
        dynamics = ET.SubElement(axis, "dynamics")
    dynamics.set("damping", "8")
    dynamics.set("friction", "2")


def add_position_controller(
    root: ET.Element,
    joint_name: str,
    topic: str,
    p_gain: str = "200",
    d_gain: str = "10",
    cmd_limit: str = "3.14",
) -> None:
    gazebo = ET.SubElement(root, "gazebo")
    plugin = ET.SubElement(
        gazebo,
        "plugin",
        {
            "filename": "gz-sim-joint-position-controller-system",
            "name": "gz::sim::systems::JointPositionController",
        },
    )
    ET.SubElement(plugin, "joint_name").text = joint_name
    ET.SubElement(plugin, "topic").text = topic
    ET.SubElement(plugin, "p_gain").text = p_gain
    ET.SubElement(plugin, "i_gain").text = "0"
    ET.SubElement(plugin, "d_gain").text = d_gain
    ET.SubElement(plugin, "cmd_max").text = cmd_limit
    ET.SubElement(plugin, "cmd_min").text = f"-{cmd_limit}"


def add_ur_joint_controllers(root: ET.Element) -> None:
    for jn in UR_JOINTS:
        add_position_controller(root, jn, f"/gz/ur/joint/{jn}/cmd_pos")


def attach(arm_path: str, gripper_path: str, mesh_dir: str) -> None:
    arm = ET.parse(arm_path)
    grip = ET.parse(gripper_path)
    root = arm.getroot()
    grip_root = grip.getroot()

    parent = next(
        (
            name
            for name in ("tool0", "flange", "wrist_3_link")
            if root.find(f"link[@name='{name}']") is not None
        ),
        None,
    )
    if parent is None:
        raise SystemExit("The arm URDF has no tool0 frame to mount the gripper on.")

    for joint in root.findall("joint"):
        hold_arm(joint)

    for link in grip_root.findall("link"):
        if link.get("name") in SKIP_LINKS:
            continue
        stabilize(link)
        for visual in link.findall("visual"):
            mesh = visual.find("geometry/mesh")
            if mesh is None:
                continue
            filename = mesh_file(mesh.get("filename", ""))
            mesh.set("filename", f"file://{mesh_dir}/{filename}")
            mesh.set("scale", "0.001 0.001 0.001")
            paint(visual, COLORS.get(filename, "0.7 0.7 0.72 1"), f"dh_{filename}")
        for mesh in link.findall("collision/geometry/mesh"):
            filename = mesh_file(mesh.get("filename", ""))
            mesh.set("filename", f"file://{mesh_dir}/{filename}")
            mesh.set("scale", "0.001 0.001 0.001")
        root.append(link)

    present = set()
    for joint in grip_root.findall("joint"):
        if joint.get("name") in SKIP_JOINTS:
            continue
        mimic = joint.find("mimic")
        if mimic is not None:
            joint.remove(mimic)
        if joint.get("type") == "continuous":
            joint.set("type", "revolute")
        present.add(joint.get("name"))
        root.append(joint)

    mount = ET.SubElement(root, "joint", {"name": "dh_gripper_mount", "type": "fixed"})
    ET.SubElement(mount, "origin", {"xyz": "0 0 0", "rpy": "0 0 0"})
    ET.SubElement(mount, "parent", {"link": parent})
    ET.SubElement(mount, "child", {"link": "gripper_base_link"})

    for name in ACTUATED_GRIPPER:
        if name not in present:
            raise SystemExit(f"DH gripper URDF is missing {name}.")
        add_position_controller(
            root,
            name,
            f"/gripper/{name}",
            p_gain="2500",
            d_gain="60",
            cmd_limit="50.0",
        )

    add_ur_joint_controllers(root)

    for link in root.findall("link"):
        link_name = link.get("name", "")
        tag = ET.SubElement(root, "gazebo", {"reference": link_name})
        ET.SubElement(tag, "gravity").text = "false"
        if any(k in link_name for k in ("finger_tip", "distal_phalanx", "finger")):
            ET.SubElement(tag, "mu1").text = "2.5"
            ET.SubElement(tag, "mu2").text = "2.5"
            ET.SubElement(tag, "kp").text = "10000000.0"
            ET.SubElement(tag, "kd").text = "1000.0"
            #ET.SubElement(tag, "minDepth").text = "0.001"

    arm.write(arm_path)


def main() -> None:
    if len(sys.argv) != 4:
        raise SystemExit("usage: attach_gripper.py ARM.urdf GRIPPER.urdf MESH_DIR")
    attach(sys.argv[1], sys.argv[2], sys.argv[3])


if __name__ == "__main__":
    main()