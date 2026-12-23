#!/bin/sh
# The web flasher is only built from files that carry the release signature.
cd "$(dirname "$0")/.." && exec python3 - <<'PY'
import json, subprocess, sys, tempfile
from pathlib import Path
sys.path.insert(0, "tools")
import package, release

with tempfile.TemporaryDirectory() as tmp:
    d = Path(tmp)
    key = d / "key.pem"
    subprocess.run(["openssl", "ecparam", "-name", "prime256v1", "-genkey", "-noout", "-out", str(key)], check=True)
    (d / "flash.json").write_text(json.dumps({"esp32": [{"path": "wesense-esp32-app.bin", "offset": 0}]}))
    (d / "version.txt").write_text("v0")
    (d / "build.txt").write_text("1")
    (d / "wesense-esp32-app.bin").write_bytes(b"image")
    release.sign_hashes(key, d)
    package.verify(d, release.public_der(key))

    def refused():
        try:
            package.verify(d, release.public_der(key))
        except SystemExit:
            return True
        return False

    (d / "wesense-esp32-app.bin").write_bytes(b"other")
    assert refused(), "a changed image passed"
    (d / "wesense-esp32-app.bin").write_bytes(b"image")
    (d / "build.txt").write_text("2")
    assert refused(), "a changed build time passed"
    (d / "build.txt").write_text("1")
    (d / "SHA256SUMS").write_bytes((d / "SHA256SUMS").read_bytes() + b"x  y\n")
    assert refused(), "a changed hash list passed"
print("PASS  web flasher refuses files the release key did not sign")
PY
