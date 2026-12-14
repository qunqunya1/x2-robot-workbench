"""Prepare the user-selected end-effector and explicit wrist collision policy."""
import hashlib
import json
import os
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT/"models/omnipicker_candidate"
OUT = ROOT/"models/x2_ultra_omnipicker"


def write(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")


def main():
    OUT.mkdir(exist_ok=True)
    pairs = [{"body1": s+"_wrist_yaw_link", "body2": s+"_wrist_roll_link",
              "reason": "nested wrist housings separated by the pitch joint; single convex collision proxies overlap"}
             for s in ("left", "right")]
    write(OUT/"collision_policy.json", dict(excluded_pairs=pairs,
          scope="Only these two same-arm mechanical wrist housing pairs. Their obstacle, gripper and opposite-arm contacts remain enabled.",
          limitation="Internal yaw-to-roll housing contact is not simulated. Joint limits remain enforced."))
    srdf = ET.Element("robot", name="x2_ultra_omnipicker")
    for pair in pairs:
        ET.SubElement(srdf, "disable_collisions", link1=pair["body1"], link2=pair["body2"], reason="Adjacent")
    ET.ElementTree(srdf).write(OUT/"x2_ultra_omnipicker.srdf", encoding="utf-8", xml_declaration=True)
    hashes = {}
    for source, target in (("x2_ultra_omnipicker_candidate.urdf", "x2_ultra_omnipicker.urdf"),
                           ("x2_ultra_simple_collision_omnipicker_candidate.urdf", "x2_ultra_omnipicker_simple_collision.urdf")):
        root = ET.parse(SOURCE/source).getroot()
        root.set("name", "x2_ultra_omnipicker")
        root.insert(0, ET.Comment("User selected shared original OmniPicker assembly; zero-angle fixed fingers. Collision policy/SRDF excludes two internal wrist housing pairs."))
        for mesh in root.findall(".//mesh"):
            path = (SOURCE/mesh.get("filename")).resolve()
            mesh.set("filename", os.path.relpath(path, OUT).replace("\\", "/"))
        ET.indent(root, space="  ")
        path = OUT/target
        ET.ElementTree(root).write(path, encoding="utf-8", xml_declaration=True)
        hashes[target] = hashlib.sha256(path.read_bytes()).hexdigest()
    manifest = json.loads((SOURCE/"manifest.json").read_text(encoding="utf-8"))
    manifest.update(status="USER_SELECTED_ASSEMBLY",
                    compatibility_basis="User confirms original OmniPicker/shared assembly for Ultra and Ultra-N and authorizes replacement",
                    application_model_activated=False, hardware_validated=False,
                    terminal_inertia_basis="vendor 1.4 extension as selected assembly approximation; no real inertia identification",
                    collision_method="unchanged meshes with two explicit internal wrist housing exclusions; no global collision disable",
                    collision_policy="collision_policy.json", generated_urdf_sha256=hashes)
    write(OUT/"manifest.json", manifest)
    for name in ("LICENSE", "NOTICE.txt"):
        shutil.copyfile(SOURCE/name, OUT/name)
    write(OUT/"convex_decomposition_attempt.json", dict(status="stopped_before_completion",
          reason="Optional detailed decomposition too costly for the local interface validation; not used as evidence.",
          tool="CoACD 1.0.14", threshold_m=.001, collision_approximation_is_not_verified=True))
    print("SELECTED_ASSEMBLY_PREPARED", str(OUT))


if __name__ == "__main__":
    main()
