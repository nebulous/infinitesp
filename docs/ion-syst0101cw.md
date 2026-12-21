# Heil Ion SYST0101CW on stock 4.79 and 4.74

Two Heil Ion `SYST0101CW` wall controls accepted a stock downgrade from `131626-04.79` to `131626-04.74`. Both began returning live System Access Module (SAM) data after the update restart. **The second system registered the default InfinitESP identity and accepted local setpoint changes.** Neither needed a separate power cycle or Full Installation after the update.

Discovery and OFF are separate issues. Once registered, the first system kept heating after four OFF writes of `0x05`. One write of `0x04` ended the call. The thermostat reported OFF as `0x05`.

## What we used

Both single-zone systems used an `FCMB4B36L0CA01E` indoor unit and a Waveshare ESP32-S3-RS485-CAN running ESPHome 2026.9.1. Each had [one SAM at `0x92`](../README.md#bus-architecture) and no zone controller emulation. The bus ran at 38,400 baud, 8N1 with GPIO17 TX, GPIO18 RX and GPIO21 transmit enable.

| System | Outdoor unit | InfinitESP build | SAM model advertised on both releases |
|---|---|---|---|
| A | `HVH837GKA201` | Local build based on 2026.10.7 | `SYSTXCCSAM01` with software `CESR131379-03` |
| B | `HVH837GKA101` | Firmware-aware change based on 2026.12.0 | `InfinitESP--SAM` (default) |

The wall controls stayed connected. Commands went over the LAN to ESPHome and then over ABCD. Internet access remained available during testing.

## Stock ICP Ion firmware

Both downloads come from the [manufacturer’s public directory](https://cacbdpapps.net/marketing/eula/). Each ZIP matched our local copy byte for byte.

| Release | Download | Wall control file |
|---|---|---|
| 4.74 | [Version_0474_ICP.zip](https://cacbdpapps.net/marketing/eula/Version_0474_ICP.zip) | `TSTAT/BINF0474.hex` |
| 4.79 | [Version_0479_ICP.zip](https://cacbdpapps.net/marketing/eula/Version_0479_ICP.zip) | `TSTAT/BINF0479.hex` |

## How we got SAM working

1. **Establish a baseline.** Keep [one SAM at `0x92`](../README.md#bus-architecture). On 4.79 both adapters saw equipment traffic and blank SAM replies. On system A we also tried a power cycle and Full Installation. The replies stayed blank.
2. **Verify the model and release.** The [manufacturer’s release notes](https://legacy.ioncomfort.com/Content/docs/v0479-20251112.pdf#page=2) describe both releases. The [card instructions](https://legacy.ioncomfort.com/Content/docs/v0479-20251112.pdf#page=19) cover updates. A successful field downgrade does not guarantee recovery. Confirm compatibility and a recovery plan with the installer, record settings and keep power stable.
3. **Prepare the card.** We used a 32 GB FAT32 microSD card with a single file from the 4.74 package at `/TSTAT/BINF0474.hex`.
4. **Update the wall control.** We chose **Menu → Service → Software Update → microSD → System Control Software Update**. We checked that the screen showed `131626-04.79` as current and `131626-04.74` as new. After success, we selected **Done** and left InfinitESP online through restart and airflow verification. No separate reinstall was needed.
5. **Verify registration before writing.** Wait for repeated polls and populated replies matching the display. The OFF command change has no effect on SAM registration.

## How to recognize registration

An early `0104` identity request alone did not establish registration. On 4.74 the wall repeatedly polled the SAM for `030D` and returned populated `3B02` and `3B03` replies matching the display. The table counts thermostat replies to `0x92` in each update capture. Every reply before the restart was all zero. Every reply after it contained data.

| System | Register | 4.79 blank | 4.74 populated |
|---|---|---:|---:|
| A | `3B02` system state (29 bytes) | 62 | 32 |
| A | `3B03` zone settings (150 bytes) | 68 | 33 |
| B | `3B02` system state | 97 | 333 |
| B | `3B03` zone settings | 99 | 334 |

System B saw three early identity probes on 4.79 and no `030D` polls. On 4.74 we recorded 204 such polls. The adapter advertised the same default identity in all 466 identity replies across the update. See also [issue #61](https://github.com/nebulous/infinitesp/issues/61) for blank tables on this wall model.

## Local control on 4.74

**System B, default SAM.** Through the encrypted ESPHome API we changed the heating target from 62°F to 60°F and restored 62°F. Each new value appeared in the next thermostat `3B03` reply about six seconds after the write. The cooling target stayed at 72°F. Fan and hold settings were unchanged. This test exercised discovery and setpoint writes only.

**System A, Home Assistant.** From OFF, Home Assistant selected Heat, then changed 65°F to 67°F. The display confirmed both commands. The outdoor unit reported 2,700 RPM, indoor airflow reached 926 CFM, and the room rose from 64°F to 65°F.

## Testing OFF

On system A, two Home Assistant requests produced four logged `0x05` mode writes including retries. All 57 thermostat state replies captured after the first attempt and before the adapter update still showed Heat. After we updated only the ESP32 to send a fixed `0x04`, one write worked. The wall displayed OFF and all ten subsequent state replies reported `0x05`.

| Time after the corrected write | First observation |
|---:|---|
| 0.6 s | Thermostat requested outdoor stage zero |
| 4.9 s | Thermostat reported OFF, stage zero |
| 28.2 s | Outdoor unit reported 0 actual compressor RPM |
| 41.4 s | Indoor unit reported 0 CFM |

Times are [sampled observations](ion-syst0101cw-shutdown.csv) from the active adapter’s log. The independent probe was unavailable. We also verified the wall display and Home Assistant. The 67°F heat target, 72°F cool target, fan setting and hold stayed intact.

### Automatic selection

The [firmware mapping](entity-reference.md#off-by-wall-firmware) uses the thermostat’s `0104` software field. Within each release we checked (4.74 and 4.79), the Carrier, Bryant and ICP packages contained byte-identical thermostat images. The installer can change the logo independently.

For `CESR131626-04.74`, a normal OFF request should log `OFF command 0x04, expected status 0x05`. Verify the wall display and equipment response. An acknowledgment alone does not establish that the system stopped.

Host tests verified automatic OFF selection. A live OFF command using that selector remains untested. We also have no field result for cooling, other firmware families or retaining registration after upgrading back to 4.79.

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
