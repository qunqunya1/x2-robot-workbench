"""Optional offline convex-decomposition experiment; never selects the model."""
import copy
import hashlib
import importlib.metadata
import json
import os
from pathlib import Path
import shutil
import struct
import xml.etree.ElementTree as ET

import coacd
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT/"models/omnipicker_candidate"
OUT = ROOT/"models/omnipicker_convex_experiment"
OPTIONS = dict(threshold=.001, real_metric=True, preprocess_mode="auto", resolution=2000,
               mcts_nodes=12, mcts_iterations=100, mcts_max_depth=3, seed=20261029)
STL_DTYPE = np.dtype([("normal", "<f4", 3), ("v", "<f4", (3, 3)), ("attr", "<u2")])


def read_stl(path):
    raw = path.read_bytes()
    count = struct.unpack("<I", raw[80:84])[0]
    if len(raw) != 84+count*50:
        raise ValueError("Expected binary STL: "+str(path))
    triangles = np.frombuffer(raw, dtype=STL_DTYPE, offset=84)["v"]
    vertices, indices = np.unique(triangles.reshape(-1, 3), axis=0, return_inverse=True)
    return vertices.astype(float), indices.reshape(-1, 3).astype(np.int32)


def write_stl(path, vertices, faces):
    v = vertices[faces]
    normals = np.cross(v[:, 1]-v[:, 0], v[:, 2]-v[:, 0])
    normals /= np.maximum(np.linalg.norm(normals, axis=1, keepdims=True), 1e-20)
    data = np.zeros(len(faces), dtype=STL_DTYPE)
    data["normal"], data["v"] = normals, v
    path.write_bytes(b"CoACD compound wrist collision".ljust(80, b" ")+struct.pack("<I", len(faces))+data.tobytes())


def relative(path):
    return os.path.relpath(path, OUT).replace("\\", "/")


def build():
    OUT.mkdir(exist_ok=True)
    (OUT/"collision_meshes").mkdir(exist_ok=True)
    cache_path = OUT/"decomposition.json"
    records = json.loads(cache_path.read_text(encoding="utf-8")) if cache_path.exists() else {}
    original = ET.parse(SOURCE/"x2_ultra_simple_collision_omnipicker_candidate.urdf").getroot()
    for side in ("left", "right"):
        for part in ("wrist_yaw", "wrist_roll"):
            link_name = side+"_"+part+"_link"
            mesh = original.find(f"link[@name='{link_name}']/collision/geometry/mesh")
            source = (SOURCE/mesh.get("filename")).resolve()
            digest = hashlib.sha256(source.read_bytes()).hexdigest()
            cached = records.get(link_name)
            if cached and cached["source_sha256"] == digest and cached["options"] == OPTIONS:
                if all((OUT/p).exists() for p in cached["parts"]):
                    continue
            vertices, faces = read_stl(source)
            print("DECOMPOSE", link_name, "triangles", len(faces), flush=True)
            parts = coacd.run_coacd(coacd.Mesh(vertices, faces), **OPTIONS)
            filenames = []
            for k, (v, f) in enumerate(parts):
                path = OUT/"collision_meshes"/f"{link_name}_{k:03d}.stl"
                write_stl(path, v, f)
                filenames.append(relative(path))
            records[link_name] = dict(source=str(source.relative_to(ROOT)), source_sha256=digest,
                                      source_triangles=len(faces), options=OPTIONS, parts=filenames,
                                      coacd_version=importlib.metadata.version("coacd"))
            cache_path.write_text(json.dumps(records, indent=2), encoding="utf-8")
            print("DECOMPOSED", link_name, "parts", len(parts), flush=True)
    files = {}
    for source_name, dest_name in (
        ("x2_ultra_omnipicker_candidate.urdf", "x2_ultra_omnipicker.urdf"),
        ("x2_ultra_simple_collision_omnipicker_candidate.urdf", "x2_ultra_omnipicker_simple_collision.urdf")):
        root = ET.parse(SOURCE/source_name).getroot()
        root.set("name", "x2_ultra_omnipicker")
        root.insert(0, ET.Comment("User selected shared original OmniPicker assembly; fixed vendor-zero finger snapshot; no hardware actuation."))
        for mesh in root.findall(".//mesh"):
            mesh.set("filename", relative((SOURCE/mesh.get("filename")).resolve()))
        for name, record in records.items():
            link = root.find(f"link[@name='{name}']")
            collisions = link.findall("collision")
            template = collisions[0]
            for c in collisions:
                link.remove(c)
            for filename in record["parts"]:
                collision = ET.SubElement(link, "collision")
                if template.find("origin") is not None:
                    collision.append(copy.deepcopy(template.find("origin")))
                geometry = ET.SubElement(collision, "geometry")
                ET.SubElement(geometry, "mesh", filename=filename)
        ET.indent(root, space="  ")
        target = OUT/dest_name
        ET.ElementTree(root).write(target, encoding="utf-8", xml_declaration=True)
        files[dest_name] = hashlib.sha256(target.read_bytes()).hexdigest()
    manifest = json.loads((SOURCE/"manifest.json").read_text(encoding="utf-8"))
    manifest.update(status="USER_SELECTED_ASSEMBLY", compatibility_basis="User confirms original OmniPicker/shared assembly for Ultra and Ultra-N and authorizes replacement",
                    application_model_activated=False, hardware_validated=False,
                    # User confirmation is an installation basis, not an inertia measurement.
                    terminal_inertia_basis="vendor 1.4 extension retained as selected assembly approximation; no real inertia identification",
                    collision_method="CoACD multi-convex wrist meshes, 1mm concavity target; no contact exclusions",
                    collision_meshes=records, generated_urdf_sha256=files)
    (OUT/"manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8")
    for name in ("LICENSE", "NOTICE.txt"):
        shutil.copyfile(SOURCE/name, OUT/name)
    print("ASSEMBLY_BUILT", str(OUT), flush=True)


if __name__ == "__main__":
    build()
