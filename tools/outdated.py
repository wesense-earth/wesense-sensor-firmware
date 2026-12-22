#!/usr/bin/env python3
"""Move every exact library version in platformio.ini to the newest one; print what changed."""
import json, re, urllib.parse, urllib.request
from pathlib import Path

INI = Path(__file__).resolve().parent.parent / "platformio.ini"


def newest(owner, name):
    url = f"https://api.registry.platformio.org/v3/packages/{owner}/library/{urllib.parse.quote(name)}"
    with urllib.request.urlopen(url, timeout=30) as reply:
        return json.load(reply)["version"]["name"]


def move(match):
    indent, owner, name, have = match.groups()
    latest = newest(owner, name)
    if latest != have:
        print(f"- {owner}/{name}: {have} -> {latest}")
    return f"{indent}{owner}/{name}@{latest}"


INI.write_text(re.sub(r"^(\s+)([\w.-]+)/([^@\n]+)@([\w.+-]+)$", move, INI.read_text(), flags=re.M))
