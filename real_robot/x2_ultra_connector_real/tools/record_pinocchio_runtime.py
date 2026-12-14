"""Save installed runtime versions and a conda explicit lock without changes."""
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import platform
import sys

import cv2
import matplotlib
import mujoco
import numpy
import PIL
import pinocchio
import scipy

ROOT = Path(__file__).resolve().parents[1]


if __name__ == "__main__":
    prefix = Path(sys.prefix)
    records = [json.loads(p.read_text(encoding="utf-8")) for p in sorted((prefix/"conda-meta").glob("*.json"))]
    packages = [{k: row.get(k) for k in ("name", "version", "build", "channel")} for row in records]
    urls = [row["url"] for row in records if row.get("url", "").startswith("https://conda.anaconda.org/conda-forge/")]
    (ROOT/"configs/pinocchio-conda-explicit.txt").write_text("# win-64 environment; pip extras listed in environment-pinocchio.yml\n@EXPLICIT\n"+"\n".join(urls)+"\n", encoding="utf-8")
    archive = prefix.parent/"micromamba.tar.bz2"
    report = dict(recorded_at_utc=datetime.now(timezone.utc).isoformat(), environment_prefix=str(prefix), executable=sys.executable,
                  platform=platform.platform(), python_version=sys.version,
                  library_versions=dict(pinocchio=pinocchio.__version__, mujoco=mujoco.__version__, numpy=numpy.__version__,
                                        scipy=scipy.__version__, opencv=cv2.__version__, matplotlib=matplotlib.__version__, pillow=PIL.__version__),
                  conda_packages=packages, conda_explicit_url_count=len(urls),
                  manager_archive_sha256=hashlib.sha256(archive.read_bytes()).hexdigest() if archive.exists() else None,
                  source_documentation="https://stack-of-tasks.github.io/pinocchio/download.html",
                  installed_outside_existing_training_environment=True, global_shell_initialisation_performed=False)
    (ROOT/"configs/pinocchio_runtime.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps({k: report[k] for k in ("environment_prefix", "python_version", "library_versions", "conda_explicit_url_count")}, indent=2))
