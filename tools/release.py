#!/usr/bin/env python3
"""Signing keys, signing releases, and pushing a build to a board on your network. See UPDATES.md."""
import argparse, hashlib, os, subprocess, sys, tempfile
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
KEYS = Path.home() / ".wesense"
RELEASE_KEY = KEYS / "ota_private.pem"   # signs official releases
OWN_KEY = KEYS / "own_private.pem"       # signs builds for your own boards
BOARDS = ("esp32", "esp32s3", "esp32c3", "esp32c5", "esp32c6")
MAX_SIGNATURE = 512                      # the ESP32 core reads a padded signature of this size


def die(message):
    sys.exit(f"release: {message}")


def sign(key, data):
    """ECDSA P-256 / SHA-256, DER."""
    if not key.exists():
        die(f"no key at {key}: run tools/release.py keygen")
    return subprocess.run(["openssl", "dgst", "-sha256", "-sign", str(key)], input=data, check=True,
                          capture_output=True).stdout


def signed_image(key, image):
    signature = sign(key, image)
    return image + signature + b"\0" * (MAX_SIGNATURE - len(signature))


def manifest(key, board, build, signed, name):
    body = f"{board}|{build}|{len(signed)}|{hashlib.sha256(signed).hexdigest()}|{name}"
    return f"{body}|{sign(key, body.encode()).hex()}"


def public_der(key):
    return subprocess.run(["openssl", "ec", "-in", str(key), "-pubout", "-outform", "DER"], check=True,
                          capture_output=True).stdout


def keygen(args):
    key = OWN_KEY if args.own else RELEASE_KEY
    if not key.exists():
        KEYS.mkdir(mode=0o700, exist_ok=True)
        old = os.umask(0o077)
        subprocess.run(["openssl", "ecparam", "-name", "prime256v1", "-genkey", "-noout", "-out", str(key)], check=True)
        os.umask(old)
        print(f"New private key: {key}  (back it up; never commit it)")
    elif not args.own:
        die(f"{key} already exists; boards trust it, so it is never replaced")
    if args.own:
        print(f"Set on your board:\nwesense set update_key={public_der(key).hex()}")
    else:
        values = ",".join(str(b) for b in public_der(key))
        (REPO / "src" / "update_key.h").write_text(
            "// The public half of the key that signs official releases.\n#pragma once\n#include <stdint.h>\n"
            f"const uint8_t OFFICIAL_UPDATE_KEY[] = {{{values}}};\n")
        print("Wrote src/update_key.h")


def sign_folder(key, folder, build):
    """For each wesense-<board>-app.bin write the signed update image and its list."""
    made = []
    for board in BOARDS:
        app = folder / f"wesense-{board}-app.bin"
        if not app.exists():
            die(f"{app.name} is missing from the release")
        name = f"wesense-{board}-update.bin"
        signed = signed_image(key, app.read_bytes())
        (folder / name).write_bytes(signed)
        (folder / f"manifest-{board}.txt").write_text(manifest(key, board, build, signed, name) + "\n")
        made += [folder / name, folder / f"manifest-{board}.txt"]
    return made


def sign_hashes(key, folder):
    """SHA256SUMS of everything the web flasher serves, and its signature (package.py checks both)."""
    files = [folder / "flash.json", folder / "version.txt", folder / "build.txt", *sorted(folder.glob("wesense-*.bin"))]
    sums = "".join(f"{hashlib.sha256(f.read_bytes()).hexdigest()}  {f.name}\n" for f in files).encode()
    (folder / "SHA256SUMS").write_bytes(sums)
    (folder / "SHA256SUMS.sig").write_bytes(sign(key, sums))
    return [folder / "SHA256SUMS", folder / "SHA256SUMS.sig"]


def publish(args):
    with tempfile.TemporaryDirectory() as tmp:
        folder = Path(tmp)
        subprocess.run(["gh", "release", "download", args.tag, "-D", tmp], cwd=REPO, check=True)
        build = (folder / "build.txt").read_text().strip()
        commit = subprocess.run(["git", "log", "-1", "--format=%ct", f"{args.tag}^{{commit}}"], cwd=REPO,
                                check=True, capture_output=True, text=True).stdout.strip()
        if build != commit:
            die(f"the draft was built from another commit than your local tag {args.tag}")
        made = sign_folder(args.key, folder, build)
        made += sign_hashes(args.key, folder)
        subprocess.run(["gh", "release", "upload", args.tag, "--clobber", *map(str, made)], cwd=REPO, check=True)
        subprocess.run(["gh", "release", "edit", args.tag, "--draft=false", "--latest"], cwd=REPO, check=True)
    # wesense.earth/flasher is built from the latest release
    subprocess.run(["gh", "workflow", "run", "deploy-hostinger.yml", "-R", "wesense-earth/wesense-website"], check=True)
    print(f"Published {args.tag}")


def push(args):
    image = REPO / ".pio" / "build" / args.board / "firmware.bin"
    if not image.exists():
        die(f"build first: pio run -e {args.board}")
    espota = Path.home() / ".platformio/packages/framework-arduinoespressif32/tools/espota.py"
    password = os.environ.get("WESENSE_PUSH_PASSWORD")
    if not password:
        die("set WESENSE_PUSH_PASSWORD to the board's push_password")
    with tempfile.NamedTemporaryFile(suffix=".bin") as out:
        out.write(signed_image(OWN_KEY, image.read_bytes()))
        out.flush()
        subprocess.run([sys.executable, str(espota), "-r", "-i", args.host, f"--auth={password}", "-f", out.name],
                       check=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(required=True)
    p = sub.add_parser("keygen")
    p.add_argument("--own", action="store_true", help="a key for your own boards, not for releases")
    p.set_defaults(run=keygen)
    p = sub.add_parser("publish", help="sign a draft release and publish it")
    p.add_argument("tag")
    p.add_argument("--key", type=Path, default=RELEASE_KEY)
    p.set_defaults(run=publish)
    p = sub.add_parser("sign", help="sign a folder of builds, for your own server")
    p.add_argument("folder", type=Path)
    p.add_argument("build", help="the number in build.txt")
    p.set_defaults(run=lambda a: sign_folder(OWN_KEY, a.folder, a.build))
    p = sub.add_parser("push", help="send your build to a board on the local network")
    p.add_argument("board", choices=BOARDS)
    p.add_argument("--host", required=True)
    p.set_defaults(run=push)
    args = parser.parse_args()
    args.run(args)


if __name__ == "__main__":
    main()
