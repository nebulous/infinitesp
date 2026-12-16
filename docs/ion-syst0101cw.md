# Heil Ion SYST0101CW on stock 4.79 and 4.74

**This Heil Ion wall control accepted a stock 4.79 → 4.74 downgrade.** During the restart, the thermostat detected the InfinitESP System Access Module (SAM) and began returning live zone data. Home Assistant could then select Heat and change the heating setpoint over the local bus. A separate InfinitESP change made OFF work during an active heating call.

We tested one system on 15 December 2026. The wall control stayed in place. Home Assistant sent commands directly through ESPHome and the ABCD bus without using Carrier’s cloud. We did not disconnect the internet.

## What we used

| Component | Tested configuration |
|---|---|
| Wall control | Heil Ion `SYST0101CW`, `131626-04.79` → `131626-04.74` |
| Indoor and outdoor units | `FCMB4B36L0CA01E` and `HVH837GKA201`, one zone |
| Adapter | Waveshare ESP32-S3-RS485-CAN, ESPHome 2026.9.1, local build based on InfinitESP 2026.10.7 |
| Bus | 38,400 baud, 8N1. GPIO17 TX, GPIO18 RX, GPIO21 transmit enable. One SAM at `0x92`, zone controller emulation disabled |

**Discovery detail.** On both versions the adapter advertised `SYSTXCCSAM01`, software `CESR131379-03`, and matching synthetic reference and serial fields in `0104`. That identity alone did not solve discovery on 4.79. Fresh discovery on 4.74 with the default InfinitESP identity remains untested.

## Stock ICP Ion firmware

Both downloads come from the [manufacturer’s public directory](https://cacbdpapps.net/marketing/eula/). Each ZIP matched our local copy byte for byte.

| Release | Download | Wall control file |
|---|---|---|
| 4.74 | [Version_0474_ICP.zip](https://cacbdpapps.net/marketing/eula/Version_0474_ICP.zip) | `TSTAT/BINF0474.hex` |
| 4.79 | [Version_0479_ICP.zip](https://cacbdpapps.net/marketing/eula/Version_0479_ICP.zip) | `TSTAT/BINF0479.hex` |

## How we got SAM working

1. **Establish a baseline.** Keep [one SAM at `0x92`](../README.md#bus-architecture). On 4.79 the adapter saw equipment traffic, but neither power cycling nor Full Installation produced live SAM data.
2. **Verify the model and release.** The [manufacturer’s release notes](https://legacy.ioncomfort.com/Content/docs/v0479-20251112.pdf#page=2) describe both releases. The [card instructions](https://legacy.ioncomfort.com/Content/docs/v0479-20251112.pdf#page=19) cover updates. A successful field downgrade does not guarantee recovery. Confirm compatibility and a recovery plan with the installer, record settings and keep power stable.
3. **Prepare the card.** We used a 32 GB FAT32 microSD card with a single file from the 4.74 package at `/TSTAT/BINF0474.hex`.
4. **Update the wall control.** We chose **Menu → Service → Software Update → microSD → System Control Software Update**. We checked that the screen showed `131626-04.79` as current and `131626-04.74` as new. After success, we selected **Done** and left InfinitESP online through restart and airflow verification. No separate reinstall was needed.
5. **Verify registration before writing.** Wait for repeated polls and populated replies matching the display. The OFF command change has no effect on SAM registration.

## Evidence from the same bus

| Thermostat replies to the SAM | 4.79 before restart | 4.74 after restart |
|---|---:|---:|
| `3B02` system state, 29 bytes | 62 of 62 all zero | 32 of 32 populated |
| `3B03` zone settings, 150 bytes | 68 of 68 all zero | 33 of 33 populated |

Both versions issued three early identity probes. On 4.74 we saw a fourth `0104` request, sustained `030D` status polling and live settings matching the wall.

In [issue #61](https://github.com/nebulous/infinitesp/issues/61) the same wall model on 4.79 returned blank SAM tables. Our successful 4.74 startup included 21 status requests to the adapter. Across the update, heat and shutdown logs, we saw no exchanges involving `0x92` for `040E`, `3F02` or `031C`. The most useful checks here were repeated status polls, populated settings and changes confirmed on the display.

**Heat and setpoint.** From OFF, Home Assistant selected Heat, then changed 65°F to 67°F. The display confirmed both commands. The outdoor unit reported 2,700 RPM, indoor airflow reached 926 CFM, and the room rose from 64°F to 65°F.

**OFF during heating.** Two Home Assistant requests produced four logged `0x05` mode writes including retries. All 57 thermostat state replies captured after the first attempt and before the adapter update still showed Heat. After we updated only the ESP32, a single `0x04` mode write worked. The wall displayed OFF and all ten subsequent state replies reported `0x05`.

| Time after the corrected write | First observation |
|---:|---|
| 0.6 s | Thermostat requested outdoor stage zero |
| 4.9 s | Thermostat reported OFF, stage zero |
| 28.2 s | Outdoor unit reported 0 actual compressor RPM |
| 41.4 s | Indoor unit reported 0 CFM |

Times are [sampled observations](ion-syst0101cw-shutdown.csv) from the active adapter’s log. The independent probe was unavailable. We also verified the wall display and Home Assistant. The 67°F heat target, 72°F cool target, fan setting and hold stayed intact.

## Testing OFF

The field adapter sent `0x04` directly. The proposed [firmware mapping](entity-reference.md#off-by-wall-firmware) selects the command from the thermostat’s `0104` software field. The Carrier, Bryant and ICP packages contain identical thermostat images within each of 4.74 and 4.79. An installer can choose a different logo or no logo, so the displayed brand cannot identify the protocol.

After commissioning, confirm that the log shows the wall revision. For `CESR131626-04.74`, a normal OFF request should log `OFF command 0x04, expected status 0x05`. Verify the wall display and equipment response. An acknowledgment alone does not establish that the system stopped.

Automatic selection has only been tested offline. We did not test cooling, a later wall restart, another full installation or a return to 4.79.

## Reading the shutdown trace

In the [shutdown trace](ion-syst0101cw-shutdown.csv), time zero is the adapter’s corrected `3B02` write. Negative values show the preceding baseline. Address, function and register columns use hex. Values are decimal. The six fields below were sampled at their own poll intervals.

| Field | Decoding within register data, starting at byte 0 |
|---|---|
| `mode_write` | `3B02[22]` in the transmitted mode command |
| `mode_status` | Low four bits of `3B02[22]` in a thermostat reply |
| `requested_stage` | `0605[0..3]` as a big-endian float |
| `outdoor_stage` | `060E[0]` |
| `actual_rpm` | `0604[2..3]` as a big-endian unsigned integer |
| `airflow_cfm` | `0316[4..5]` as a big-endian unsigned integer |
