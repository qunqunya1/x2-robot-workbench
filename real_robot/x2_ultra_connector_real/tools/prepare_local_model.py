"""Copy only the kinematic URDF from the user's existing model archive."""
import hashlib
import json
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SOURCE = Path.home() / "Downloads" / "X2_URDF-v1.3.0.zip"


def main():
    out = ROOT / "models"
    out.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(SOURCE) as archive:
        data = archive.read("X2_URDF-v1.3.0/x2_ultra.urdf")
        readme = archive.read("X2_URDF-v1.3.0/README.md")
    target = out / "x2_ultra.urdf"
    if target.exists() and target.read_bytes() != data:
        raise RuntimeError("Existing model differs; refusing to overwrite")
    target.write_bytes(data)
    (out / "VENDOR_README.md").write_bytes(readme)
    manifest = dict(
        source_archive=str(SOURCE),
        source_member="X2_URDF-v1.3.0/x2_ultra.urdf",
        model_sha256=hashlib.sha256(data).hexdigest(),
        robot_model="X2 Ultra (original flagship, not Ultra -N)",
        reference="https://github.com/AgibotTech/agibot_x2_urdf",
        firmware_compatibility_verified=False,
        scope="Local kinematics only; no meshes, drivers or vendor executables loaded",
        tcp_calibrated=False,
    )
    (out / "provenance.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(manifest, ensure_ascii=True, indent=2))


if __name__ == "__main__":
    main()
