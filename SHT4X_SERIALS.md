# SHT4x serial numbers

Sensirion does not document any variant code in the SHT4x serial number. The firmware's auto-detect (`src/main.cpp`, "Initializing SHT4x") compares the upper 16 bits of the serial against ranges taken from the owner's own sensors. This file collects serials from parts of **known** model, so we can see whether a real pattern exists.

The firmware reports the model it detects from the serial (`sht4x_variant.h`). A serial it does not know is reported as plain `SHT4x`, and the boot log says so. To force a model, set `sht4x_model=SHT45` on the board; it applies only when set. From My sensors, **Which SHT4x** (`sensor/sht4x/status`) replies with the model and serial number, and **Set the SHT4x model** (`sensor/sht4x/set_model`) sets or clears the override without USB.

## Ranges currently in the firmware

| Upper word | Model | Basis |
|---|---|---|
| `0x151D` | SHT41 | the owner's own SHT41 parts |
| `0x14C6` | SHT45 | one part, recorded below (2026-12-21) |
| `0x0D00` to `0x0FFF` | SHT40 | the owner's own SHT40 parts |

`0x14C6` sits just below the SHT41's `0x151D`, so the upper word may follow manufacturing batch rather than model. More samples will show that. There is no range for an unseen SHT45 serial: the firmware reports it as `SHT4x`.

## Recorded serials

Read from the serial log at 115200 baud. The firmware prints it as `Serial: <decimal> (0x<hex>), upper=0x<upper word>` when `ENABLE_DEBUG_OUTPUT` is on. Model is as stated by the owner for the part fitted at the time.

| Date | Model | Serial (decimal) | Serial (hex) | Upper word | Where fitted | Notes |
|---|---|---|---|---|---|---|
| 2026-12-21 | SHT45 (AD1F) | 348522201 | `0x14C606D9` | `0x14C6` | Node `Getalife-Office2`, ESP32-C6, on the sensor board via the Qwiic cable, I2C 0x44 | Only the SHT45 and the on-board MS5611 (0x77) were connected, so this serial is the SHT45's. The MS5611 has no serial number. |
| 2026-12-22 | SHT41 | 354235142 | `0x151D3306` | `0x151D` | Node `Getalife-Office`, LilyGo T3 S3, I2C 0x44 on the second bus (GPIO 45/46) | Model as stated by the owner. Matches the existing `0x151D` SHT41 range. |

## How to add one

Over the network: send **Which SHT4x** from My sensors and add the serial from the reply, with the model written on the part. Over USB:

1. Connect only the SHT4x you are identifying (plus the on-board MS5611), so the serial can't be attributed to the wrong part.
2. Turn on `ENABLE_DEBUG_OUTPUT`, reset the board, and copy the `Serial:` line from the start-up log.
3. Add a row above, with the model written on the part or its packaging.

Once there are several parts per model, check whether the upper words separate into ranges. If they overlap, auto-detect can't be made reliable, and `SHT4X_VARIANT_OVERRIDE` stays the way to set the model.
