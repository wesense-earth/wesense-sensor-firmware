# SHT4x serial numbers

Sensirion does not document any variant code in the SHT4x serial number. The firmware's auto-detect (`wesense-sensor-firmware.ino`, "Initializing SHT4x") compares the upper 16 bits of the serial against ranges taken from the owner's own sensors. This file collects serials from parts of **known** model, so we can see whether a real pattern exists.

The model actually used is `SHT4X_VARIANT` in the config block at the top of the sketch. Auto-detect only prints a note or a warning; it never changes the value. Set `SHT4X_VARIANT` by hand whenever the serial is not recognised.

## Ranges currently in the firmware

| Upper word | Model | Basis |
|---|---|---|
| `0x151D` | SHT41 | the owner's own SHT41 parts |
| `0x0D00` to `0x0FFF` | SHT40 | the owner's own SHT40 parts |
| `0x1800` to `0x1FFF` | SHT45 | no data. The code comment says "Speculative - no test data yet", and the SHT45 recorded below (`0x14C6`) is outside it. |

The SHT45 range is the only entry without data behind it. `0x14C6` sits just below the SHT41's `0x151D`, so the upper word may follow manufacturing batch rather than model. More samples will show that.

## Recorded serials

Read from the serial log at 115200 baud. The firmware prints it as `Serial: <decimal> (0x<hex>), upper=0x<upper word>` when `ENABLE_DEBUG_OUTPUT` is on. Model is as stated by the owner for the part fitted at the time.

| Date | Model | Serial (decimal) | Serial (hex) | Upper word | Where fitted | Notes |
|---|---|---|---|---|---|---|
| 2026-12-21 | SHT45 (AD1F) | 348522201 | `0x14C606D9` | `0x14C6` | Node `Getalife-Office2`, ESP32-C6, on the sensor board via the Qwiic cable, I2C 0x44 | Only the SHT45 and the on-board MS5611 (0x77) were connected, so this serial is the SHT45's. The MS5611 has no serial number. Firmware was still the old default (`SHT4X_VARIANT = "SHT41"`) when read. |

## How to add one

1. Connect only the SHT4x you are identifying (plus the on-board MS5611), so the serial can't be attributed to the wrong part.
2. Turn on `ENABLE_DEBUG_OUTPUT`, reset the board, and copy the `Serial:` line from the start-up log.
3. Add a row above, with the model written on the part or its packaging.

Once there are several parts per model, check whether the upper words separate into ranges. If they overlap, auto-detect can't be made reliable, and `SHT4X_VARIANT` stays the source of truth.
