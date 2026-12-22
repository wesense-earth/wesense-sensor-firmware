# Over-the-air updates

Two ways to update a sensor without plugging it in. Both accept only firmware signed with your key.

| | Push | Pull |
|---|---|---|
| Where the sensor is | Same network as you (or over a VPN) | Anywhere with internet |
| You need | Its IP address or `name.local` | A password-protected HTTPS folder |

Needs WiFi and MQTT, without deep sleep. LoRaWAN-only nodes cannot be updated this way.
The tool runs on macOS with the Arduino IDE installed, plus `openssl`, `scp` and Python with
`cryptography` and `paho-mqtt`. Set `ARDUINO_CLI` if arduino-cli is elsewhere.

## Set up once

1. `tools/ota.py keygen` makes your signing key in `~/.wesense/ota_private.pem`. **Back it up.**
   Without it, sensors can only be updated by USB.
2. For each sensor, copy `credentials.h` to `devices/<name>.h` and fill in the OTA settings shown in
   `credentials.h.example`:
   - `OTA_ENABLED 1` and your own `OTA_PASSWORD`, `OTA_HTTP_USER`, `OTA_HTTP_PASSWORD`
   - `// OTA_FQBN:` the board and options, with a two-slot partition scheme such as `min_spiffs`
     (`huge_app` will not do)
   - `// OTA_TOPIC:` the sensor's MQTT topic prefix, `wesense/v2/wifi/{country}/{subdivision}/{device}`, shown in the serial output
     on each "Published v2 protobuf to" line
3. Flash each sensor **by USB one last time** with that file as `credentials.h`.

## Push

    tools/ota.py push devices/office.h --host 192.168.1.50

The sensor connects back to your computer, so allow incoming connections if your firewall asks.

## Pull

    tools/ota.py pull devices/office.h --upload user@host:/srv/wesense-fw --url https://host/wesense-fw

**The firmware file contains your WiFi and MQTT passwords**, so the folder must require the
`OTA_HTTP_USER` login and must not list its contents. The tool refuses to send the command unless
the server answers 401 without the password.
The file is uploaded readable by its owner and group only, so give the folder the web server's group
once: `sudo chgrp caddy /srv/wesense-fw && sudo chmod 2750 /srv/wesense-fw` (your upload user must
own it). The certificate must chain to ISRG Root X1
(Let's Encrypt). With Caddy (`caddy hash-password` makes the hash):

    handle_path /wesense-fw/* {
        basic_auth {
            wesense-ota <hash>
        }
        root * /srv/wesense-fw
        file_server
    }

The command is retained on the broker, so a sensor that is offline gets it when it reconnects.
Delete the file from the server once the sensor reports success.

## What protects the sensor

- **Signed firmware.** Anything not signed with your key is refused, push or pull.
- **Signed command (pull).** It names one sensor, one exact file and a build time. Another sensor's
  update, an old one replayed, or a downgrade is refused.
- **Trial run and rollback.** New firmware must hold MQTT for 1 minute, and find every sensor the old
  firmware found, within 10 minutes of starting. A crash, hang, power cut or restart before then
  brings the old firmware back.
- **Battery.** No update below 3.7 V on nodes with `BATTERY_MONITORING 1`.
- **Interrupted transfer.** The running firmware is never written to; a partial image is not booted.
- **Three tries** per pull update, then it is ignored until you send a new one.

Results appear on `<topic>/status/command`.

## Limits

- If your WiFi or broker is down during the trial, good firmware is rolled back too. Send it again.
- Rollback does not undo changes the new firmware made to saved settings or calibration.
- The bootloader and partition table are only changed by USB.
- Anyone with a sensor in their hands can read its passwords from flash. Signing does not prevent that.
- `espota.py` takes the push password on its command line, visible to other users of your computer.
