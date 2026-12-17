#!/usr/bin/env python3

from __future__ import annotations

import shlex
import subprocess
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path


DOCS_DIR = Path(__file__).resolve().parent
PACKAGE_DIR = DOCS_DIR.parent
WORKSPACE_DIR = PACKAGE_DIR.parents[2]
SETUP_BASH = WORKSPACE_DIR / "install" / "setup.bash"
XACRO_FILE = PACKAGE_DIR / "urdf" / "hsky_unified.urdf.xacro"

GROUPED_GV = DOCS_DIR / "hsky_model_grouped.gv"
GROUPED_PDF = DOCS_DIR / "hsky_model_grouped.pdf"
GROUPED_PNG = DOCS_DIR / "hsky_model_grouped.png"
STALE_OUTPUTS = (
    DOCS_DIR / "hsky_model_only.urdf",
    DOCS_DIR / "hsky_model_only.gv",
    DOCS_DIR / "hsky_model_only.pdf",
)


CATEGORY_STYLES = {
    "Platform": {
        "cluster_fill": "#FFF4CC",
        "cluster_border": "#D89E00",
        "font": "#6E5200",
        "link_fill": "#FFF8E0",
        "joint_fill": "#FFFDF4",
    },
    "Arm": {
        "cluster_fill": "#DDEEFF",
        "cluster_border": "#3E7CB1",
        "font": "#1F4E79",
        "link_fill": "#EEF6FF",
        "joint_fill": "#F7FBFF",
    },
    "Sensor": {
        "cluster_fill": "#DDF3E4",
        "cluster_border": "#4E9B68",
        "font": "#245437",
        "link_fill": "#ECF8F0",
        "joint_fill": "#F7FCF8",
    },
    "Structure": {
        "cluster_fill": "#F8E1D9",
        "cluster_border": "#B8643C",
        "font": "#6E3B23",
        "link_fill": "#FCEDE8",
        "joint_fill": "#FFF7F3",
    },
}


PLATFORM_LINKS = {
    "base_footprint",
    "base_link",
    "base_body_link",
    "base_inertial_link",
    "base_payload_mount_link",
    "front_left_wheel_link",
    "front_right_wheel_link",
    "rear_left_wheel_link",
    "rear_right_wheel_link",
    "front_bumper_mount_link",
    "front_bumper_link",
    "rear_bumper_mount_link",
    "rear_bumper_link",
}

PLATFORM_JOINTS = {
    "base_footprint_joint",
    "base_body_joint",
    "base_inertial_joint",
    "base_payload_mount_joint",
    "front_left_wheel_joint",
    "front_right_wheel_joint",
    "rear_left_wheel_joint",
    "rear_right_wheel_joint",
    "front_bumper_mount_joint",
    "front_bumper_joint",
    "rear_bumper_mount_joint",
    "rear_bumper_joint",
}

STRUCTURE_LINKS = {
    "hokuyo_bracket_mount_link",
    "hokuyo_bracket_link",
    "hokuyo_mount_link",
    "top_frame_link",
    "ouster_stand_mount_link",
    "ouster_stand_link",
    "ouster_brace_link",
    "ouster_ped_mount_link",
    "ouster_ped_link",
    "ouster_mount_link",
    "arm_mount_link",
    "arm_flange_link",
    "gripper_adapter_link",
    "wrist_camera_bracket_link",
}

STRUCTURE_JOINTS = {
    "hokuyo_bracket_mount_joint",
    "hokuyo_bracket_joint",
    "hokuyo_mount_joint",
    "top_frame_joint",
    "top_frame_ouster_stand_mount_joint",
    "top_frame_ouster_stand_joint",
    "top_frame_ouster_brace_joint",
    "top_frame_ouster_ped_mount_joint",
    "top_frame_ouster_ped_joint",
    "top_frame_ouster_mount_joint",
    "top_frame_arm_mount_link_joint",
    "arm_flange_joint",
    "gripper_adapter_joint",
    "wrist_camera_bracket_joint",
}

SENSOR_PREFIXES = (
    "base_imu",
    "front_hokuyo",
    "ouster",
    "os_lidar",
    "os_imu",
    "wrist_camera",
)


def run_bash(command: str) -> None:
    bash_command = (
        f"set -eo pipefail; "
        f"source {shlex.quote(str(SETUP_BASH))}; "
        f"{command}"
    )
    subprocess.run(["bash", "-lc", bash_command], cwd=WORKSPACE_DIR, check=True)


def q(path: Path) -> str:
    return shlex.quote(str(path))


def classify_link(name: str) -> str:
    if name in STRUCTURE_LINKS:
        return "Structure"
    if name.startswith(SENSOR_PREFIXES):
        return "Sensor"
    if name == "tool0" or name.startswith("arm_") or name.startswith("gripper_"):
        return "Arm"
    if name in PLATFORM_LINKS:
        return "Platform"
    return "Platform"


def classify_joint(name: str) -> str:
    if name in STRUCTURE_JOINTS:
        return "Structure"
    if name.startswith(SENSOR_PREFIXES):
        return "Sensor"
    if name == "tool0_joint" or name.startswith("arm_") or name.startswith("gripper_"):
        return "Arm"
    if name in PLATFORM_JOINTS:
        return "Platform"
    return "Platform"


def format_scalar(token: str) -> str:
    value = float(token)
    if abs(value) < 1e-9:
        value = 0.0
    formatted = f"{value:.4f}".rstrip("0").rstrip(".")
    return formatted if formatted else "0"


def format_vector(raw_value: str | None) -> str:
    if not raw_value:
        return "0 0 0"
    return " ".join(format_scalar(token) for token in raw_value.split())


def escape_graphviz_label(value: str) -> str:
    return value.replace("\\", "\\\\").replace('"', '\\"').replace("\n", "\\n")


def node_attrs(name: str, category: str, is_joint: bool, label: str | None = None) -> str:
    style = CATEGORY_STYLES[category]
    fill = style["joint_fill"] if is_joint else style["link_fill"]
    shape = "ellipse" if is_joint else "box"
    text = escape_graphviz_label(label or name)
    return (
        f'"{name}" [shape={shape}, style="filled,rounded", '
        f'fillcolor="{fill}", color="{style["cluster_border"]}", '
        f'fontcolor="{style["font"]}", penwidth=1.3, label="{text}"];'
    )


def parse_urdf(urdf_path: Path) -> tuple[list[str], list[dict[str, str]]]:
    root = ET.parse(urdf_path).getroot()
    links = [link.attrib["name"] for link in root.findall("link")]
    joints = []
    for joint in root.findall("joint"):
        parent = joint.find("parent")
        child = joint.find("child")
        if parent is None or child is None:
            continue
        origin = joint.find("origin")
        joints.append(
            {
                "name": joint.attrib["name"],
                "type": joint.attrib.get("type", "fixed"),
                "parent": parent.attrib["link"],
                "child": child.attrib["link"],
                "xyz": format_vector(None if origin is None else origin.attrib.get("xyz")),
                "rpy": format_vector(None if origin is None else origin.attrib.get("rpy")),
            }
        )
    return links, joints


def build_grouped_graph(links: list[str], joints: list[dict[str, str]]) -> str:
    grouped_nodes: dict[str, list[tuple[str, bool]]] = {
        "Platform": [],
        "Arm": [],
        "Sensor": [],
        "Structure": [],
    }

    seen_nodes: set[str] = set()
    for link in links:
        category = classify_link(link)
        grouped_nodes[category].append((link, False))
        seen_nodes.add(link)

    for joint in joints:
        name = joint["name"]
        if name in seen_nodes:
            continue
        category = classify_joint(name)
        grouped_nodes[category].append((name, True))
        seen_nodes.add(name)

    lines = [
        "digraph G {",
        '  graph [rankdir=TB, compound=true, newrank=true, splines=true, overlap=false, '
        'labelloc=t, labeljust=l, fontsize=22, fontname="Helvetica", '
        'label="hsky_description model structure\\nGrouped as Platform / Arm / Sensor / Structure\\nJoint nodes show parent-to-child xyz / rpy offsets"];',
        '  node [fontname="Helvetica", fontsize=10, margin="0.08,0.04"];',
        '  edge [color="#666666", penwidth=1.0, arrowsize=0.6];',
        "",
    ]

    for category in ("Platform", "Arm", "Sensor", "Structure"):
        style = CATEGORY_STYLES[category]
        lines.extend(
            [
                f"  subgraph cluster_{category.lower()} {{",
                f'    label="{category}";',
                '    style="rounded,filled";',
                f'    fillcolor="{style["cluster_fill"]}";',
                f'    color="{style["cluster_border"]}";',
                f'    fontcolor="{style["font"]}";',
                "    penwidth=2.0;",
            ]
        )
        for node_name, is_joint in grouped_nodes[category]:
            label = None
            if is_joint:
                joint = next(j for j in joints if j["name"] == node_name)
                label = (
                    f'{joint["name"]}\n'
                    f'xyz: {joint["xyz"]}\n'
                    f'rpy: {joint["rpy"]}'
                )
            lines.append(f"    {node_attrs(node_name, category, is_joint, label)}")
        lines.append("  }")
        lines.append("")

    for joint in joints:
        lines.append(f'  "{joint["parent"]}" -> "{joint["name"]}";')
        lines.append(f'  "{joint["name"]}" -> "{joint["child"]}";')

    lines.append("}")
    lines.append("")
    return "\n".join(lines)


def cleanup_stale_outputs() -> None:
    for path in STALE_OUTPUTS:
        path.unlink(missing_ok=True)


def write_grouped_output() -> None:
    with tempfile.TemporaryDirectory(prefix="hsky_model_graph_") as temp_dir_name:
        temp_dir = Path(temp_dir_name)
        expanded_urdf = temp_dir / "expanded_model.urdf"

        run_bash(f"xacro {q(XACRO_FILE)} backend:=gazebo use_control:=false > {q(expanded_urdf)}")
        links, joints = parse_urdf(expanded_urdf)
        GROUPED_GV.write_text(build_grouped_graph(links, joints), encoding="utf-8")
        subprocess.run(["dot", "-Tpdf", str(GROUPED_GV), "-o", str(GROUPED_PDF)], cwd=DOCS_DIR, check=True)
        subprocess.run(["dot", "-Tpng", str(GROUPED_GV), "-o", str(GROUPED_PNG)], cwd=DOCS_DIR, check=True)


def main() -> None:
    if not SETUP_BASH.exists():
        raise SystemExit(f"Missing setup file: {SETUP_BASH}")

    cleanup_stale_outputs()
    write_grouped_output()

    print(f"Wrote {GROUPED_GV}")
    print(f"Wrote {GROUPED_PDF}")
    print(f"Wrote {GROUPED_PNG}")


if __name__ == "__main__":
    main()
