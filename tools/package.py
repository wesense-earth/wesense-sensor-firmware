#!/usr/bin/env python3
"""package.py release <dir>: collect the files of every built board.
package.py site <release dir> <site dir>: the web flasher, serving those same files."""
import json, shutil, subprocess, sys
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
BOARDS = {"esp32": "ESP32", "esp32s3": "ESP32-S3", "esp32c3": "ESP32-C3", "esp32c6": "ESP32-C6"}
APP_OFFSET = 0x10000


def run(*command):
    return subprocess.run(command, cwd=REPO, check=True, capture_output=True, text=True).stdout


def release(out):
    out.mkdir(parents=True, exist_ok=True)
    flash = {}
    for board in BOARDS:
        extra = json.loads(run("pio", "project", "metadata", "-e", board, "--json-output"))[board]["extra"]
        images = [(int(i["offset"], 16), Path(i["path"])) for i in extra["flash_images"]]
        images.append((APP_OFFSET, REPO / ".pio" / "build" / board / "firmware.bin"))
        parts = []
        for offset, path in images:
            label = {"firmware.bin": "app"}.get(path.name, path.stem)
            name = f"wesense-{board}-{label}.bin"
            shutil.copy(path, out / name)
            parts.append({"path": name, "offset": offset})
        flash[board] = parts
        merge = [a for p in parts for a in (hex(p["offset"]), str(out / p["path"]))]
        run(str(Path.home() / ".platformio/penv/bin/python"), "-m", "esptool", "--chip", board, "merge-bin",
            "-o", str(out / f"wesense-{board}-factory.bin"), *merge)
    (out / "flash.json").write_text(json.dumps(flash, indent=2) + "\n")
    (out / "build.txt").write_text(run("git", "log", "-1", "--format=%ct"))
    (out / "version.txt").write_text(run("git", "describe", "--tags", "--always"))


def site(files, out):
    shutil.copytree(REPO / "web", out, dirs_exist_ok=True)
    flash = json.loads((files / "flash.json").read_text())
    for parts in flash.values():
        for part in parts:
            shutil.copy(files / part["path"], out / part["path"])
    version = (files / "version.txt").read_text().strip()
    for board, parts in flash.items():   # one each, so the installer refuses any other chip
        manifest = {"name": "WeSense sensor", "version": version,
                    "new_install_prompt_erase": True,   # so settings survive unless the owner ticks erase
                    "builds": [{"chipFamily": BOARDS[board], "parts": parts}]}
        (out / f"manifest-{board}.json").write_text(json.dumps(manifest, indent=2) + "\n")
    tools = out / "esp-web-tools"
    shutil.copytree(out.parent / "node_modules" / "esp-web-tools" / "dist" / "web", tools, dirs_exist_ok=True)


if __name__ == "__main__":
    if len(sys.argv) == 3 and sys.argv[1] == "release":
        release(Path(sys.argv[2]).resolve())
    elif len(sys.argv) == 4 and sys.argv[1] == "site":
        site(Path(sys.argv[2]).resolve(), Path(sys.argv[3]).resolve())
    else:
        sys.exit(__doc__)
