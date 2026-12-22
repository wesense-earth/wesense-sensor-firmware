#!/usr/bin/env python3
"""Build, sign and send firmware to one WeSense sensor. See OTA.md."""
import argparse, base64, glob, hashlib, os, re, shutil, subprocess, sys, tempfile, time, urllib.error, urllib.request
from pathlib import Path

SKETCH = Path(__file__).resolve().parent.parent
NAME = "wesense-sensor-firmware"
KEY = Path.home() / ".wesense" / "ota_private.pem"
CLI = os.environ.get("ARDUINO_CLI") or "/Applications/Arduino IDE.app/Contents/Resources/app/lib/backend/resources/arduino-cli"


def die(message):
    sys.exit(f"ota: {message}")


def setting(text, name):
    """A #define or '// NAME: value' comment from a device file."""
    m = (re.search(rf'^\s*#define\s+{name}\s+"([^"]*)"', text, re.M)
         or re.search(rf'^\s*#define\s+{name}\s+(\w+)', text, re.M)
         or re.search(rf'^//\s*{name}:\s*(\S+)', text, re.M))
    if not m:
        die(f"the device file has no {name}")
    return m.group(1)


def core_tool(name):
    found = sorted(glob.glob(str(Path.home() / f"Library/Arduino15/packages/esp32/hardware/esp32/*/tools/{name}")))
    if len(found) != 1:
        die(f"expected exactly one installed ESP32 core providing {name}, found {len(found)}")
    return found[0]


def keygen(_):
    if KEY.exists():
        die(f"{KEY} already exists; devices trust it, so it is never overwritten")
    KEY.parent.mkdir(mode=0o700, exist_ok=True)
    old = os.umask(0o077)
    subprocess.run(["openssl", "ecparam", "-name", "prime256v1", "-genkey", "-noout", "-out", str(KEY)], check=True)
    os.umask(old)
    public = subprocess.run(["openssl", "ec", "-in", str(KEY), "-pubout"], check=True, capture_output=True).stdout
    values = ",".join(str(b) for b in public + b"\0")
    (SKETCH / "ota_public_key.h").write_text(f"#pragma once\n#include <stdint.h>\nconst uint8_t OTA_PUBLIC_KEY[] = {{{values}}};\n")
    print(f"Private key: {KEY}  (back this up; never commit it)\nPublic key:  {SKETCH / 'ota_public_key.h'}")


def sign(data):
    """ECDSA P-256 / SHA-256, DER."""
    return subprocess.run(["openssl", "dgst", "-sha256", "-sign", str(KEY)], input=data, check=True, capture_output=True).stdout


def manifest(target, build, image, url):
    body = f"{target}|{build}|{len(image)}|{hashlib.sha256(image).hexdigest()}|{url}"
    return f"{body}|{sign(body.encode()).hex()}"


def build(device, work):
    """Compile the sketch with this device's credentials and return the signed image."""
    text = device.read_text()
    if setting(text, "OTA_ENABLED") != "1":
        die("OTA_ENABLED is not 1: that build could never be updated over the air again")
    if not KEY.exists() or not (SKETCH / "ota_public_key.h").exists():
        die("no signing key: run tools/ota.py keygen")
    src = work / NAME
    shutil.copytree(SKETCH, src, ignore=shutil.ignore_patterns(".*", "venv", "devices", "tools", "tests", "credentials*"))
    shutil.copy(device, src / "credentials.h")
    out = work / "out"
    subprocess.run([CLI, "compile", "--fqbn", setting(text, "OTA_FQBN"), "--output-dir", str(out), str(src)], check=True)
    # A partition table entry is magic AA50, type (0 = app), subtype (0x11 = second OTA slot).
    if b"\xaa\x50\x00\x11" not in (out / f"{NAME}.ino.partitions.bin").read_bytes():
        die("this partition scheme has one app slot; use one with two (e.g. PartitionScheme=min_spiffs)")
    signed = work / "signed.bin"
    subprocess.run([sys.executable, core_tool("bin_signing.py"), "--bin", str(out / f"{NAME}.ino.bin"),
                    "--key", str(KEY), "--out", str(signed)], check=True)
    return text, signed


def push(args):
    with tempfile.TemporaryDirectory() as tmp:
        text, signed = build(args.device, Path(tmp))
        subprocess.run([sys.executable, core_tool("espota.py"), "-r", "-i", args.host,
                        f"--auth={setting(text, 'OTA_PASSWORD')}", "-f", str(signed)], check=True)
    print("Sent. The sensor reports on its status/command topic once the new firmware passes its trial.")


def fetch(url, auth=None):
    request = urllib.request.Request(url, headers={"Authorization": auth} if auth else {})
    try:
        with urllib.request.urlopen(request, timeout=60) as reply:
            return reply.status, reply.read()
    except urllib.error.HTTPError as e:
        return e.code, b""


def pull(args):
    import paho.mqtt.publish
    if not args.url.startswith("https://"):
        die("--url must be https")
    with tempfile.TemporaryDirectory() as tmp:
        text, signed = build(args.device, Path(tmp))
        image = signed.read_bytes()
        name = hashlib.sha256(image).hexdigest() + ".bin"
        signed.chmod(0o640)   # holds passwords: readable by the web server's group, not everyone
        subprocess.run(["scp", "-p", str(signed), f"{args.upload.rstrip('/')}/{name}"], check=True)
    url = f"{args.url.rstrip('/')}/{name}"
    # The image holds your WiFi and MQTT passwords, and anyone on the broker can read the URL.
    status, _ = fetch(url)
    if status != 401:
        die(f"{url} answered {status} without a password, not 401. Delete the file, protect the folder, retry")
    basic = base64.b64encode(f"{setting(text, 'OTA_HTTP_USER')}:{setting(text, 'OTA_HTTP_PASSWORD')}".encode()).decode()
    status, body = fetch(url, "Basic " + basic)
    if status != 200 or body != image:
        die(f"{url} did not return the uploaded file with the device's password (HTTP {status}). "
            "Can the web server's group read it? See OTA.md")
    topic = setting(text, "OTA_TOPIC")
    command = manifest(topic, int(time.time()), image, url)
    paho.mqtt.publish.single(
        f"{topic}/command/system/update", command, qos=1, retain=True,
        hostname=setting(text, "MQTT_SERVER"), port=int(setting(text, "MQTT_PORT")),
        auth={"username": setting(text, "MQTT_USER"), "password": setting(text, "MQTT_PASSWORD")},
        tls={} if setting(text, "MQTT_USE_TLS") == "true" else None)
    print(f"Command sent. Watch {topic}/status/command, then delete {name} from the server.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(required=True)
    sub.add_parser("keygen").set_defaults(run=keygen)
    p = sub.add_parser("push", help="send directly over the local network")
    p.add_argument("device", type=Path)
    p.add_argument("--host", required=True, help="IP address or name.local")
    p.set_defaults(run=push)
    p = sub.add_parser("pull", help="upload to your web server and tell the sensor over MQTT")
    p.add_argument("device", type=Path)
    p.add_argument("--upload", required=True, help="scp destination folder, user@host:/path")
    p.add_argument("--url", required=True, help="https URL of that folder, password protected")
    p.set_defaults(run=pull)
    args = parser.parse_args()
    args.run(args)


if __name__ == "__main__":
    main()
