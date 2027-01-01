#!/usr/bin/env python3
"""package.py release <dir>: collect the files of every built board.
package.py fetch <dir>: download every signed release, one folder per version.
package.py site <that dir> <site dir>: the web flasher, offering each of those versions."""
import hashlib, json, re, shutil, subprocess, sys, tempfile, time
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
BOARDS = {"esp32": "ESP32", "esp32s3": "ESP32-S3", "esp32c3": "ESP32-C3", "esp32c5": "ESP32-C5", "esp32c6": "ESP32-C6"}
APP_OFFSET = 0x10000
GITHUB = "wesense-earth/wesense-sensor-firmware"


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


def official_key():
    values = re.search(r"\{([\d,]+)\}", (REPO / "src" / "update_key.h").read_text()).group(1)
    return bytes(int(v) for v in values.split(","))


def verify(files, key_der):
    """Stops unless SHA256SUMS carries the release signature and every file the site serves matches it."""
    with tempfile.NamedTemporaryFile() as key:
        key.write(key_der)
        key.flush()
        ok = subprocess.run(["openssl", "dgst", "-sha256", "-keyform", "DER", "-verify", key.name, "-signature",
                             str(files / "SHA256SUMS.sig"), str(files / "SHA256SUMS")], capture_output=True)
    if ok.returncode:
        sys.exit("package: SHA256SUMS is not signed with the release key")
    sums = {name: digest for digest, name in
            (line.split("  ") for line in (files / "SHA256SUMS").read_text().splitlines())}

    def check(name):
        if name not in sums or hashlib.sha256((files / name).read_bytes()).hexdigest() != sums[name]:
            sys.exit(f"package: {name} does not match the signed release")

    check("flash.json")
    check("version.txt")
    check("build.txt")
    for parts in json.loads((files / "flash.json").read_text()).values():
        for part in parts:
            check(part["path"])   # only names listed in SHA256SUMS pass, so no paths elsewhere


def fetch(out):
    """Releases without SHA256SUMS cannot be checked, so they are not offered."""
    tags = run("gh", "api", "--paginate", f"repos/{GITHUB}/releases", "--jq",
               '.[] | select(.draft | not) | select(any(.assets[]; .name == "SHA256SUMS")) | .tag_name').split()
    if not tags:
        sys.exit("package: no signed release to offer")
    for tag in tags:
        run("gh", "release", "download", tag, "-R", GITHUB, "-D", str(out / tag))


def channel(version):
    return "alpha" if "-alpha" in version else "beta" if "-beta" in version else "production"


def stamp_assets(out):
    """Names the pages' scripts and styles by their content, so a browser never mixes old ones with a new page."""
    assets = ("style.css", "settings.js", "fields.js", "owner.js", "commands.js", "my-sensors.js")
    stamp = hashlib.sha256(b"".join((out / n).read_bytes() for n in assets)).hexdigest()[:8]
    for page, names in (("index.html", ("style.css", "settings.js")), ("settings.js", ("./fields.js", "./owner.js")),
                        ("my-sensors.html", ("style.css", "my-sensors.js")), ("my-sensors.js", ("./owner.js", "./commands.js", "./fields.js"))):
        text = (out / page).read_text()
        for name in names:
            if text.count(name) != 1:
                sys.exit(f"package: expected {name} once in {page}")
            text = text.replace(name, f"{name}?v={stamp}")
        (out / page).write_text(text)


def site(releases, out):
    key = official_key()
    shutil.copytree(REPO / "web", out, dirs_exist_ok=True)
    stamp_assets(out)
    versions = []
    for files in releases.iterdir():
        verify(files, key)
        version = (files / "version.txt").read_text().strip()
        if version != files.name:   # an older signed build cannot pose as another version
            sys.exit(f"package: {files.name} holds the build of {version}")
        target = out / "firmware" / version
        target.mkdir(parents=True, exist_ok=True)
        for board, parts in json.loads((files / "flash.json").read_text()).items():
            for part in parts:
                shutil.copy(files / part["path"], target / part["path"])
            # one manifest per chip, so the installer refuses any other
            manifest = {"name": "WeSense sensor", "version": version,
                        "builds": [{"chipFamily": BOARDS[board], "parts": parts}]}
            (target / f"manifest-{board}.json").write_text(json.dumps(manifest, indent=2) + "\n")
        built = int((files / "build.txt").read_text())
        versions.append((built, {"version": version, "channel": channel(version),
                                 "date": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime(built))}))
    newest_first = [entry for _, entry in sorted(versions, key=lambda v: v[0], reverse=True)]
    (out / "versions.json").write_text(json.dumps(newest_first, indent=2) + "\n")
    library = REPO / "node_modules" / "esptool-js"   # Espressif's flasher, Apache-2.0
    shutil.copy(library / "bundle.js", out / "esptool.js")
    shutil.copy(library / "LICENSE", out / "esptool.LICENSE")


if __name__ == "__main__":
    if len(sys.argv) == 3 and sys.argv[1] == "release":
        release(Path(sys.argv[2]).resolve())
    elif len(sys.argv) == 3 and sys.argv[1] == "fetch":
        fetch(Path(sys.argv[2]).resolve())
    elif len(sys.argv) == 4 and sys.argv[1] == "site":
        site(Path(sys.argv[2]).resolve(), Path(sys.argv[3]).resolve())
    else:
        sys.exit(__doc__)
