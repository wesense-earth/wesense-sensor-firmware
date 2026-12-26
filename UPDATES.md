# Releases and signed updates

How boards accept updates is described in [Firmware Updates](https://docs.wesense.earth/getting-started/firmware-update) and [Firmware Update Design](https://docs.wesense.earth/architecture/firmware-updates). This page covers the tools.

The tools need `python3`, `openssl` and, for releases, the [GitHub CLI](https://cli.github.com/).

## Make a release

```bash
git tag v1.2.0 && git push origin v1.2.0
# wait for the "Release build" workflow to finish
tools/release.py publish v1.2.0
```

The workflow builds every board into a draft release. `publish` downloads the builds, signs them with the release key in `~/.wesense/ota_private.pem`, adds the signed files and publishes. It also signs `SHA256SUMS`; the web flasher is only built from files that match it. Publishing also updates the web flasher.

Boards trust the public half of that key (`src/update_key.h`). The private key is kept off GitHub: back it up, because boards cannot be moved to a new key over the air without it.

## Run your own update server

For boards that should take updates from you rather than from WeSense:

```bash
tools/release.py keygen --own                     # prints the update_key setting
pio run
python3 tools/package.py release dist
tools/release.py sign dist "$(cat dist/build.txt)"
```

Copy `dist/` to a folder served over HTTPS with a publicly trusted certificate, then set on each board `update_own=1`, `update_url=https://your.host/folder/`, `update_key=…` and `update_mode`. A board installs a build only if it was committed later than the one it runs.

## Push a build over your network

Set `update_key` (from `keygen --own`) and `push_password` on the board, then:

```bash
pio run -e esp32c6
WESENSE_PUSH_PASSWORD='…' tools/release.py push esp32c6 --host 192.168.1.50
```

The board connects back to your computer, so allow incoming connections if your firewall asks.

A push installs whatever you signed, including a build older than the one the board runs. Updates a board fetches itself only ever move forward.

## Library versions

A weekly workflow opens an issue when a newer library version exists and says whether the firmware still builds with it. Versions change only when `platformio.ini` is edited.
