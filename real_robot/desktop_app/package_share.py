"""Build a Windows share ZIP from the current workbench build and runtime files."""

import argparse
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile


DESKTOP = Path(__file__).resolve().parent
PROJECT = DESKTOP.parents[1]
BRIDGE = "real_robot/x2_ultra_connector_real/x2_kinematics/aimdk_bridge"
BUILD_FILES = (
    "X2Control.exe", "X2Control.exe.config", "X2AskPass.exe", "X2AskPass.exe.config",
    "Microsoft.Web.WebView2.Core.dll", "Microsoft.Web.WebView2.WinForms.dll",
    "WebView2Loader.dll", "WebView2-LICENSE.txt",
)
RUNTIME_FILES = (
    "real_robot/desktop_app/robot_service.sh",
    "real_robot/desktop_app/teleop_ssh.sh",
    "real_robot/desktop_app/teleop_replay.py",
    "real_robot/desktop_app/install_replay_deps.ps1",
    "real_robot/x2_ultra_connector_real/open_robot_panel.ps1",
    "real_robot/x2_ultra_connector_real/models/x2_ultra_simple_collision.urdf",
    "real_robot/x2_ultra_connector_real/models/vendor_agibot_x2/LICENSE",
    BRIDGE + "/desktop_embed.js",
    BRIDGE + "/panel_assets/panel_layout.js",
    BRIDGE + "/panel_assets/styles.css",
)
SHELL_FILES = (
    "appearance.js", "index.html", "prototype.css", "teleop_replay.js",
    "teleop.js", "workbench.css", "workbench.js", "X2Robot.ico",
)
SHARE_FILES = (
    "启动工作台.cmd", "配置SSH密码.cmd", "安装回放依赖.cmd",
    "setup_ssh.ps1", "setup_replay.ps1", "使用说明.txt",
)


def package(build: Path, output: Path):
    files = {name: PROJECT / name for name in RUNTIME_FILES}
    files.update({f"real_robot/desktop_app/bin/{name}": build / name for name in BUILD_FILES})
    files.update({f"real_robot/desktop_app/shell/{name}": DESKTOP / "shell" / name for name in SHELL_FILES})
    files.update({name: DESKTOP / "distribution" / name for name in SHARE_FILES})
    for path in files.values():
        if not path.is_file():
            raise FileNotFoundError(path)
    output.parent.mkdir(parents=True, exist_ok=True)
    pending = output.with_suffix(".zip.part")
    try:
        with ZipFile(pending, "w", compression=ZIP_DEFLATED, compresslevel=6) as archive:
            for name, path in sorted(files.items()):
                entry = "X2Workbench/" + name
                if path.suffix.lower() in {".cmd", ".txt"} and name in SHARE_FILES:
                    encoding = "utf-8-sig" if path.suffix == ".txt" else "ascii"
                    archive.writestr(entry, path.read_text(encoding="utf-8").replace("\n", "\r\n").encode(encoding))
                else:
                    archive.write(path, entry)
        with ZipFile(pending) as archive:
            invalid = archive.testzip()
            if invalid:
                raise ValueError(f"ZIP integrity check failed for {invalid}")
        pending.replace(output)
    finally:
        pending.unlink(missing_ok=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    package(args.build, args.output)
    print(args.output.resolve())


if __name__ == "__main__":
    main()
