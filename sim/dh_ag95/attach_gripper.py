#!/usr/bin/env python3
"""Mount the DH AG95 onto a UR arm URDF and configure smooth, firm position control for Gazebo Harmonic 8.15."""

import sys
import xml.etree.ElementTree as ET

SKIP_LINKS = {"world", "gripper_root_link", "ee_link"}
SKIP_JOINTS = {"world_fixed", "ee_fixed_joint", "gripper_base_joint"}

# Remove collisions on internal 4-bar linkage parts so tight .STL meshes cannot self-collide and splay the fingers.
NO_COLLISION_LINKS = {
    "gripper_finger1_knuckle_link",
    "gripper_finger2_knuckle_link",
    "gripper_finger1_finger_link",
    "gripper_finger2_finger_link",
    "gripper_finger1_inner_knuckle_link",
    "gripper_finger2_inner_knuckle_link",
}

GRIPPER_JOINTS = (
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

# Match UR5e URDF effort limits (150 N·m on base/elbow, 28 N·m on wrists).
UR_PID = {
    "shoulder_pan_joint": ("1000", "0", "50", "150.0"),
    "shoulder_lift_joint": ("1000", "0", "50", "150.0"),
    "elbow_joint": ("1000", "0", "50", "150.0"),
    "wrist_1_joint": ("400", "0", "20", "28.0"),
    "wrist_2_joint": ("400", "0", "20", "28.0"),
    "wrist_3_joint": ("400", "0", "20", "28.0"),
}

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
    # Keep the 0.002 floor so explicit 1 kHz PID stays smooth without jitter.
    for key in ("ixx", "iyy", "izz"):
        value = abs(float(inertia.get(key, "0")))
        inertia.set(key, f"{max(value, 0.002):.6g}")
    for key in ("ixy", "ixz", "iyz", "iyx", "izx", "izy"):
        if inertia.get(key) is not None:
            inertia.set(key, "0")


def set_joint_dynamics(joint: ET.Element, damping: str, friction: str) -> None:
    if joint.get("type") == "fixed":
        return
    axis = joint.find("axis")
    if axis is not None:
        bad_dyn = axis.find("dynamics")
        if bad_dyn is not None:
            axis.remove(bad_dyn)

    dynamics = joint.find("dynamics")
    if dynamics is None:
        dynamics = ET.SubElement(joint, "dynamics")
    dynamics.set("damping", damping)
    dynamics.set("friction", friction)


def ensure_gripper_limits(joint: ET.Element, min_effort: float = 40.0) -> None:
    if joint.get("type") == "continuous":
        joint.set("type", "revolute")
    if joint.get("type") == "fixed":
        return
    limit = joint.find("limit")
    if limit is None:
        ET.SubElement(
            joint,
            "limit",
            {
                "lower": "-3.14159",
                "upper": "3.14159",
                "effort": f"{min_effort:.1f}",
                "velocity": "2.0",
            },
        )
        return
    if float(limit.get("effort", "0")) < min_effort:
        limit.set("effort", f"{min_effort:.1f}")
    if limit.get("velocity") is None:
        limit.set("velocity", "2.0")
    if joint.get("type") == "revolute":
        if limit.get("lower") is None:
            limit.set("lower", "-3.14159")
        if limit.get("upper") is None:
            limit.set("upper", "3.14159")


def add_position_controller(
    root: ET.Element,
    joint_name: str,
    topic: str,
    p_gain: str = "1000",
    i_gain: str = "0",
    d_gain: str = "50",
    cmd_limit: str = "150.0",
    initial_position: str = "0.0",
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
    ET.SubElement(plugin, "i_gain").text = i_gain
    ET.SubElement(plugin, "d_gain").text = d_gain
    ET.SubElement(plugin, "cmd_max").text = cmd_limit
    ET.SubElement(plugin, "cmd_min").text = f"-{cmd_limit}"
    ET.SubElement(plugin, "initial_position").text = initial_position


def add_ur_joint_controllers(root: ET.Element) -> None:
    for jn in UR_JOINTS:
        p_gain, i_gain, d_gain, cmd_limit = UR_PID[jn]
        add_position_controller(
            root,
            jn,
            f"/gz/ur/joint/{jn}/cmd_pos",
            p_gain=p_gain,
            i_gain=i_gain,
            d_gain=d_gain,
            cmd_limit=cmd_limit,
            initial_position="0.0",
        )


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
        if joint.get("name") not in GRIPPER_JOINTS:
            set_joint_dynamics(joint, damping="1.0", friction="0.1")

    for link in grip_root.findall("link"):
        link_name = link.get("name", "")
        if link_name in SKIP_LINKS:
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
        if link_name in NO_COLLISION_LINKS:
            for col in list(link.findall("collision")):
                link.remove(col)
        else:
            for mesh in link.findall("collision/geometry/mesh"):
                filename = mesh_file(mesh.get("filename", ""))
                mesh.set("filename", f"file://{mesh_dir}/{filename}")
                mesh.set("scale", "0.001 0.001 0.001")
        root.append(link)

    present: dict[str, ET.Element] = {}
    for joint in grip_root.findall("joint"):
        jname = joint.get("name", "")
        if jname in SKIP_JOINTS:
            continue
        # Preserve <mimic> for gz-sim + bullet-featherstone
        ensure_gripper_limits(joint, min_effort=40.0)
        set_joint_dynamics(joint, damping="0.5", friction="0.05")
        present[jname] = joint
        root.append(joint)

    mount = ET.SubElement(root, "joint", {"name": "dh_gripper_mount", "type": "fixed"})
    ET.SubElement(mount, "origin", {"xyz": "0 0 0", "rpy": "0 0 0"})
    ET.SubElement(mount, "parent", {"link": parent})
    ET.SubElement(mount, "child", {"link": "gripper_base_link"})

    for name in GRIPPER_JOINTS:
        if name not in present:
            raise SystemExit(f"DH gripper URDF is missing {name}.")
        # Drive only the non-mimic leader joint (gripper_finger1_joint).
        if present[name].find("mimic") is None:
            add_position_controller(
                root,
                name,
                f"/gripper/{name}",
                p_gain="2250",
                i_gain="0",
                d_gain="15",
                cmd_limit="40.0",
                initial_position="0.0",
            )

    add_ur_joint_controllers(root)

    for link in root.findall("link"):
        link_name = link.get("name", "")
        tag = ET.SubElement(root, "gazebo", {"reference": link_name})
        ET.SubElement(tag, "gravity").text = "false"
        if any(k in link_name for k in ("finger_tip", "distal_phalanx")):
            ET.SubElement(tag, "mu1").text = "5"
            ET.SubElement(tag, "mu2").text = "5"

    arm.write(arm_path)


def main() -> None:
    if len(sys.argv) != 4:
        raise SystemExit("usage: attach_gripper.py ARM.urdf GRIPPER.urdf MESH_DIR")
    attach(sys.argv[1], sys.argv[2], sys.argv[3])


if __name__ == "__main__":
    main()