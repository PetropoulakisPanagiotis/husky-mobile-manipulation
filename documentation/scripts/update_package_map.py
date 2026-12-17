"""Refresh the offline package graph in system_architecture.html from ROS manifests."""

import argparse
import json
import os
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parents[2]
PAGE = ROOT / "documentation/system_architecture.html"
START = '<script id="package-manifests" type="application/json">\n'


def manifest_paths():
    if (ROOT / ".git").exists():
        # Include new packages and let Git exclude ignored build outputs.
        files = subprocess.check_output(
            ["git", "ls-files", "-z", "--cached", "--others", "--exclude-standard",
             "--", "ros2_ws/src/**/package.xml"], cwd=ROOT, text=True,
        )
        yield from filter(None, files.split("\0"))
        return

    # Source archives have no Git index. Ignore local colcon output trees.
    for folder, dirs, files in os.walk(ROOT / "ros2_ws/src"):
        dirs[:] = [d for d in dirs if not d.startswith(".") and d not in {"build", "install", "log"}]
        if "package.xml" in files:
            yield (Path(folder) / "package.xml").relative_to(ROOT).as_posix()


def graph_data():
    manifests = {}
    for path in manifest_paths():
        manifest_path = ROOT / path
        if not manifest_path.is_file():
            continue
        manifest = ET.parse(manifest_path).getroot()
        name = manifest.findtext("name").strip()
        if name in manifests:
            raise ValueError(f"Duplicate package {name} in {path} and {manifests[name][0]}")
        manifests[name] = (path, manifest)

    packages = {}
    for name, (path, manifest) in sorted(manifests.items()):
        uses = {}
        for tag in manifest:
            if tag.tag != "depend" and not tag.tag.endswith("_depend"):
                continue
            target = (tag.text or "").strip()
            if target not in manifests:
                continue
            declaration = tag.tag
            if tag.get("condition"):
                declaration += f" if {tag.get('condition')}"
            uses.setdefault(target, []).append(declaration)
        description = manifest.find("description")
        packages[name] = {
            "manifest": path,
            "description": " ".join("".join(description.itertext()).split()) if description is not None else "",
            "uses": uses,
        }
    # Keep one package per line so manifest changes produce small, reviewable diffs.
    return "{\n" + ",\n".join(
        f"  {json.dumps(name)}: {json.dumps(data, sort_keys=True)}" for name, data in packages.items()
    ).replace("<", "\\u003c") + "\n}\n"


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="Report stale data without writing the page")
    args = parser.parse_args()
    before, _, embedded = PAGE.read_text().partition(START)
    if not embedded or "</script>" not in embedded:
        raise SystemExit(f"Missing package graph in {PAGE.name}")
    previous, after = embedded.split("</script>", 1)
    current = graph_data()
    if current != previous:
        if args.check:
            raise SystemExit("Package map is stale. Run documentation/scripts/update_package_map.py with Python.")
        PAGE.write_text(before + START + current + "</script>" + after)
