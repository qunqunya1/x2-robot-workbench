"""Build an explicitly UNVERIFIED old-X2 / vendor OmniPicker candidate.

The old-X2 arm joints and other link inertias are preserved exactly. Only the
terminal wrist links are replaced; the 1.4 wrist/adaptor is an explicit donor
assumption, not evidence of mechanical compatibility with the old X2.
"""
import copy
import hashlib
import json
import os
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
VENDOR = ROOT/"models/vendor_agibot_x2"
OUTPUT = ROOT/"models/omnipicker_candidate"


def pose(origin):
    t = np.eye(4)
    t[:3, 3] = np.fromstring(origin.get("xyz", "0 0 0"), sep=" ")
    t[:3, :3] = Rotation.from_euler("xyz", np.fromstring(origin.get("rpy", "0 0 0"), sep=" ")).as_matrix()
    return t


def build():
    OUTPUT.mkdir(exist_ok=True)
    (OUTPUT/"meshes").mkdir(exist_ok=True)
    donor_path = VENDOR/"X2_URDF-v1.4.0/X2-Ultra_omnipicker.urdf"
    donor = ET.parse(donor_path).getroot()
    shutil.copyfile(VENDOR/"LICENSE", OUTPUT/"LICENSE")
    (OUTPUT/"NOTICE.txt").write_text(
        "Derived candidate from AgibotTech/agibot_x2_urdf (Mulan PSL v2). "
        "Modified locally: old-X2 arm plus donor 1.4 wrist/tool, frozen gripper, "
        "adjusted collision geometry. NOT an official old-X2 OmniPicker model.\n", encoding="utf-8")
    source_manifest = json.loads((VENDOR/"download_manifest.json").read_text(encoding="utf-8"))
    mounts = {}
    removed, replacements, files = {}, {}, {}

    def donor_meshes(element):
        for mesh in element.findall(".//mesh"):
            source = donor_path.parent/mesh.get("filename")
            name = "op1_"+source.name
            destination = OUTPUT/"meshes"/name
            if not destination.exists():
                shutil.copyfile(source, destination)
            mesh.set("filename", "./meshes/"+name)
            files[name] = hashlib.sha256(destination.read_bytes()).hexdigest()

    for basename in ("x2_ultra", "x2_ultra_simple_collision"):
        source = ROOT/"models"/(basename+".urdf")
        root = ET.parse(source).getroot()
        root.set("name", "x2_ultra_omnipicker_UNVERIFIED_CANDIDATE")
        root.insert(0, ET.Comment("UNVERIFIED old-X2 candidate: donor 1.4 wrist/adaptor, zero-angle frozen gripper; no real-robot validation."))
        # Original body assets remain references to the unchanged vendor 1.3
        # files. New tool assets get unique prefixes, including base_link.
        for mesh in root.findall(".//mesh"):
            path = (source.parent/mesh.get("filename")).resolve()
            mesh.set("filename", os.path.relpath(path, OUTPUT).replace("\\", "/"))
        for side, prefix in (("left", "L_"), ("right", "R_")):
            name = side+"_wrist_roll_link"
            original = root.find(f"link[@name='{name}']")
            removed[side] = ET.tostring(original.find("inertial"), encoding="unicode")
            replacement = copy.deepcopy(donor.find(f"link[@name='{name}']"))
            replacements[side] = ET.tostring(replacement.find("inertial"), encoding="unicode")
            # Published donor's right collision references its dummy-hand
            # mesh rather than the extension shown in its visual. Make the
            # candidate collision match the extension geometry, and record it.
            if side == "right":
                replacement.find("collision/geometry/mesh").set(
                    "filename", replacement.find("visual/geometry/mesh").get("filename"))
            donor_meshes(replacement)
            index = list(root).index(original)
            root.remove(original); root.insert(index, replacement)
            mount = donor.find(f"joint[@name='{prefix}omnipicker_joint']")
            mounts[side] = pose(mount.find("origin")).tolist()
        for element in donor:
            if not element.get("name", "").startswith(("L_", "R_")) and element.get("name") not in ("left_claw_joint", "right_claw_joint"):
                continue
            if element.tag not in ("link", "joint"):
                continue
            addition = copy.deepcopy(element)
            if addition.tag == "joint":
                # Explicit zero-angle snapshot. No guessed opening-percent
                # to joint-angle law, no mimic/loop actuator implementation.
                addition.set("type", "fixed")
                for tag in ("axis", "limit", "mimic", "dynamics"):
                    for child in addition.findall(tag):
                        addition.remove(child)
            if addition.tag == "link" and addition.get("name").endswith("omnipicker_base_link"):
                # Vendor has a base visual but no base collision.
                collision = ET.SubElement(addition, "collision")
                collision.append(copy.deepcopy(addition.find("visual/origin")))
                collision.append(copy.deepcopy(addition.find("visual/geometry")))
            donor_meshes(addition)
            root.append(addition)
        # Keep sensor mount reference distinct from the uncalibrated grasp TCP.
        for side, prefix in (("left", "L_"), ("right", "R_")):
            ET.SubElement(root, "link", name=side+"_tool_mount")
            joint = ET.SubElement(root, "joint", name=side+"_tool_mount_fixed", type="fixed")
            ET.SubElement(joint, "parent", link=prefix+"omnipicker_base_link")
            ET.SubElement(joint, "child", link=side+"_tool_mount")
            ET.SubElement(joint, "origin", xyz="0 0 0", rpy="0 0 0")
        filename = basename+"_omnipicker_candidate.urdf"
        ET.indent(root, space="  ")
        ET.ElementTree(root).write(OUTPUT/filename, encoding="utf-8", xml_declaration=True)
    tool_masses = {}
    for side, prefix in (("left", "L_"), ("right", "R_")):
        tool_masses[side] = sum(float(l.find("inertial/mass").get("value")) for l in donor.findall("link")
                                if l.get("name", "").startswith(prefix) and l.find("inertial/mass") is not None)
    manifest = dict(status="UNVERIFIED_CANDIDATE", real_robot_model_ready=False,
                    user_hardware="X2 Ultra (not -N), original OmniPicker and adaptor",
                    arm_source="local vendor X2_URDF-v1.3.0; all arm joints unchanged",
                    donor_repository=source_manifest["repository"], donor_commit=source_manifest["commit"],
                    donor_urdf=str(donor_path.relative_to(ROOT)),
                    donor_urdf_sha256=hashlib.sha256(donor_path.read_bytes()).hexdigest(),
                    compatibility_assumptions=["1.4 terminal wrist extension inertia/geometry used on 1.3 wrist frame",
                                               "1.4 original mounting transforms used for old-X2 adaptor",
                                               "all gripper joints frozen at vendor zero angle"],
                    required_before_real_use=["verify original-X2 bare wrist/adaptor inertia and geometry",
                                               "verify left/right original mounting transforms",
                                               "calibrate actual finger/tool TCP and workpiece payload",
                                               "implement measured gripper opening if fingers move"],
                    changes=["removed original terminal link geometry AND inertia before replacement",
                             "right donor wrist collision changed to extension visual mesh",
                             "base housing collision copied from source visual geometry",
                             "gripper joints made fixed at zero; no opening controller"],
                    removed_terminal_inertial_xml=removed, donor_terminal_inertial_xml=replacements,
                    gripper_only_mass_kg=tool_masses, wrist_from_tool_mount=mounts,
                    grasp_tcp_calibrated=False, asset_sha256=files,
                    original_sha256={p.name: hashlib.sha256(p.read_bytes()).hexdigest()
                                     for p in (ROOT/"models/x2_ultra.urdf", ROOT/"models/x2_ultra_simple_collision.urdf")})
    (OUTPUT/"manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8")
    cfg = dict(calibration_confirmed=False, sensor_convention="environment_on_robot",
               wrist_from_sensor=mounts, note="CANDIDATE: vendor 1.4 tool mount on old-X2; not a verified physical flange/sensor or grasp TCP")
    (ROOT/"configs/virtual_flange_sensor_omnipicker_candidate.json").write_text(
        json.dumps(cfg, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(dict(output=str(OUTPUT), status=manifest["status"], gripper_only_mass_kg=tool_masses), ensure_ascii=True))


if __name__ == "__main__":
    build()
