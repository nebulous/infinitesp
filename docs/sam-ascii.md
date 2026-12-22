# SAM ASCII Interface

InfinitESP implements the Carrier SAM ASCII serial protocol, the same text command/response interface a real SYSTXCCSAM01 exposes on its DB-9 RS-232 port (9600 8N1, CRLF). The `sam_ascii` component is a plain ESPHome `UARTDevice`: it speaks the protocol over whatever `uart_id` you bind it to and has no transport of its own. The command set works the same way regardless of transport.

**Over the network (the default in the example config).** The bundled config binds `sam_ascii` to a `uart_tcp_server` on port 23, so you can drive it with any telnet client:

```bash
nc infinitesp.local 23
```

**Over a real RS-232 port (a true SAM replacement).** Point `sam_ascii` at a second hardware UART wired to an RS-232 transceiver and it behaves like the physical SAM's serial port, useful for replacing a faulty module or feeding a legacy automation controller that expects a SAM:

```yaml
uart:
  - id: bus_uart       # ABCD RS485 bus (38400)
    # ... RS485 pins ...
    baud_rate: 38400
  - id: ascii_uart     # SAM RS-232 port (9600 8N1)
    tx_pin: GPIO4
    rx_pin: GPIO5
    baud_rate: 9600
    data_bits: 8
    parity: NONE
    stop_bits: 1

sam_ascii:
  infinitesp_id: infinitesp_hub
  uart_id: ascii_uart
```

The commands below work identically over either transport.

## Read Commands

| Command | Description |
|---------|-------------|
| `MODE?` | System mode (HEAT/COOL/AUTO/OFF/EMERGENCY HEAT) |
| `OAT?` | Outdoor air temperature (°F) |
| `TIME?` | Current time from bus clock |
| `DAY?` | Current day of week |
| `ZONE?` | Displayed zone number (1-8) |
| `BLIGHT?` | Backlight (ON/OFF) |
| `CFGEM?` | Display units (F/C) |
| `CFGDEAD?` | Heat/cool deadband (0-6) |
| `CFGCPH?` | Cycles per hour (2-6) |
| `CFGPER?` | Schedule periods per day (2 or 4) |
| `CFGPGM?` | Programming enabled (ON/OFF) |
| `DEALER?` | Dealer name |
| `DEALERPH?` | Dealer phone |
| `FILTRLVL?` / `UVLVL?` / `HUMLVL?` / `VENTLVL?` | Accessory life used % |
| `FILTRRMD?` / `UVRMD?` / `HUMRMD?` / `VENTRMD?` | Accessory reminder (ON/OFF) |
| `VACAT?` | Vacation state (ON/OFF) |
| `VACDAYS?` | Vacation duration, whole days (rounded up) |
| `VACHOURS?` | Vacation duration, hours (thermostat-served via 3B04 readback, synced each slow-poll rotation) |
| `VACMINT?` / `VACMAXT?` | Vacation min/max temperature |
| `VACMINH?` / `VACMAXH?` | Vacation min/max humidity |
| `VACFAN?` | Vacation fan mode |
| `Z1RT?` | Zone 1 room temperature (°F) |
| `Z1RH?` | Zone 1 humidity (%) |
| `Z1RHTG?` | Zone 1 humidification target (%) |
| `Z1HTSP?` | Zone 1 heat setpoint (°F) |
| `Z1CLSP?` | Zone 1 cool setpoint (°F) |
| `Z1FAN?` | Zone 1 fan mode (AUTO/LOW/MED/HIGH) |
| `Z1HOLD?` | Hold state (OFF / ON until HH:MM PM / PERMANENT) |
| `Z1OVR?` | Timed override active (ON/OFF) |
| `Z1OTMR?` | Override timer (HH:MM) |
| `Z1UNOCC?` | Zone unoccupied (ON/OFF) |
| `Z1NAME?` | Zone 1 name |
| `HELP` | List all commands |

Prefix with `Z#` for other zones (e.g., `Z2HTSP?`). The same prefix applies to the zone verbs below (`Z2HTSP!`, `Z2FAN!`, ...).

## Write Commands

Append `!` and a value to set parameters. Write commands need SAM emulation
(`sam_address` nonzero); on a passive install they ACK but send nothing and
change no state.

```
MODE!COOL           # HEAT/COOL/AUTO/OFF. EHEAT/HEATPUMP require experimental_heat_source_modes
MODE!OFF            # Wire value depends on the wall firmware. HEATPUMP also requires known OFF=0x05
ZONE!2               # Set displayed zone (1-8; ACKed on every tstat tested, adopted by older UI-family controls)
TIME!08:10A         # Set the wall control's clock (12-hour, leading zeros)
TIME!2026-10-02T20:15  # ...or a full local date/time (InfinitESP extension; sets the day too)
TIME!NOW            # ...or take the time from the ESPHome time: source
DAY!5                # Set the day of week (0=Sunday)
VACDAYS!7            # Arm vacation for 7 whole days (0-365; 0 clears)
VACHOURS!48         # Arm vacation for 48 hours at native resolution (0-8760; 0 clears)
Z1HTSP!72            # Set zone 1 heat setpoint
Z1CLSP!68            # Set zone 1 cool setpoint
Z1FAN!AUTO           # Set zone 1 fan mode
Z1HOLD!120           # Hold zone 1 for 120 minutes
Z1HOLD!on            # Permanent hold
Z1HOLD!off           # Cancel hold, resume schedule
Z2UNOCC!on           # Put zone 2 in Away (the wall control shows Away)
Z2UNOCC!off          # Release zone 2 from Away
```

Every hold write (any surface: this port, the hold-minutes/hold-until
entities, or the climate preset) is caller-tagged in the logs, and cancels
additionally log at WARN. The last 16 hold commands are kept in the
`hold_events` array of `REPORT?` (millis, zone, minutes, source tag), so a
hold that vanished can be traced to its commanding surface after the fact.

### Clock verbs

`TIME!` mimics the physical SAM's verb: 12-hour `HH:MM` plus `A`/`P`, leading
zeros required (`08:10A` ACKs, `8:10A` NAKs; a space before the meridiem is
accepted). Two InfinitESP extensions take a full datetime or the ESPHome time
source:

- `TIME!YYYY-MM-DDTHH:MM` sets both the clock and the day in one write. Naive
  local time only: a `Z` or `+HH:MM` offset NAKs rather than convert, because
  the bus carries local wall time.
- `TIME!NOW` reads the ESPHome `time:` source (the hub's `time_id:` if set,
  else the first declared `time:` block) and sends one write with weekday and
  minutes together. It NAKs when no source is configured or the ESP clock is
  not valid yet, and when the SAM mirror has not filled. The same core backs
  the Sync Thermostat Clock button and the `infinitesp.sync_clock` action
  ([entity reference](entity-reference.md#thermostat-clock)).

`DAY!` takes a bare digit 0-6 (0=Sunday). Invalid values NAK `VAL`.

Every clock write resets the wall control's internal seconds counter, so the
clock ends a fraction of a minute behind the value written. One write per
command by design. ACK reflects transport, not adoption: Touch-family
controls queue time writes while the wall UI sleeps and apply them at wake.

## Bus Workbench (SCAN? / REG? / REG!)

Three commands talk to bus devices directly. They send their frames from bus
address 0x93, a second bus identity separate from the emulated SAM, so they
work in every mode, passive included, and their traffic is easy to tell
apart from SAM traffic in a capture. Nothing at 0x93 answers, so no control
will mistake it for a SAM. In fake-SAM test mode (`sam_address: 0x93`) the
commands share that address.

Diagnostic traffic does not enter
the register store or the poll-health counters: `STATS` `poll_drop` is
unchanged by a full scan.

```
SCAN?               # sweep every observed device's full table space
SCAN? ALL           # same thing, explicit
SCAN? 20            # sweep one device (any bus address)
REG? 400A           # read thermostat register 400A
REG? 40 0A          # same register, table/row form
REG? 52 0302        # read the ODU's 0302
REG! 400A <hexrow>  # write a full register row (needs raw_writes)
```

`SCAN?` probes the self-describing row `0xNN01` of every table (0x00-0xFF)
per device. A device that times out 8 tables in a row is marked `absent` and
is skipped. Any input line aborts a running scan. `SCAN? ALL` covers every
device the bus has shown (minus InfinitESP's own emulated devices; NIM-class
devices are never probed, matching the passive-monitoring zero-TX rule).

All three commands emit their data as JSONL: one JSON object per event line,
with the same conventions as the port-2373 capture stream (hex-string
addresses and registers, numbers as numbers, `ts` epoch-milliseconds when
the ESPHome clock is synced, boot-relative `ms` otherwise). The output
doubles as an install inventory: attach it to an issue instead of
hand-collecting REPORT? excerpts. NAKs stay vendor-grammar text.

```
{"ev":"scan_begin","ts":1761834000123,"addr":"20"}
{"ev":"table","ts":1761834000251,"addr":"20","table":"40","status":"hit","name":"SCHEDULE","alloc":1017,"rows":23,"data":"002053..."}
{"ev":"table","ts":1761834004717,"addr":"20","table":"05","status":"refused","code":4}
{"ev":"device_done","ts":1761834062000,"addr":"20","hits":20,"refused":230,"timeouts":5,"absent":false,"refused_tables":["05","08"],"timeout_tables":["07"]}
{"ev":"scan_done","ts":1761834062001,"devices":3,"aborted":false}
{"ev":"sent","cmd":"REG?","dst":"20","reg":"400A","from":"93"}
{"ev":"reply","ts":1761834070000,"reg":"400A","status":"ok","data":"414B00..."}
{"ev":"queued","cmd":"REG!","dst":"20","reg":"400A","bytes":35,"rowsize_known":true}
{"ev":"write","ts":1761834080000,"reg":"400A","status":"ack","attempts":1}
{"ev":"readback","ts":1761834081000,"reg":"400A","data":"414B00..."}
```

`REG?` issues one read; the `sent` event names the bus address the read was
sent from (`"from":"93"`).
Registers in the credential/dealer privacy class (0x4608-0x460C) answer
`REDACTED`; serial-bearing registers print with serial suffixes masked.

`REG!` writes one full register row. It is disabled unless the config opts
in:

```yaml
sam_ascii:
  infinitesp_id: infinitesp_hub
  uart_id: ascii_uart
  raw_writes: true
```

Rules: the hex length must match the served row size when a copy exists
(`ROWSIZE UNKNOWN` flags the case where none does); register 0104 and all of
tables 04 and 3F are refused (`NAK PROT`); redacted registers are refused.
After the ACK the command re-reads the register and prints
`READBACK <hex>`, because some controls ACK writes they then ignore: the
readback, not the ACK, is the result. Every accepted `REG!` lands in the
`diag_writes` array of `REPORT?` with register, destination, source address,
and ACK
state.

## REPORT?

`REPORT?` provides a quick bus snapshot and often eliminates the need for full logs. It produces a JSON dump of all observed bus traffic, device info, cached registers, and diagnostic counters: a self-contained snapshot of the bus state.

To save a clean snapshot to `report.json`, run this one-liner from any machine that can reach the device (Python ships with the ESPHome toolchain. On Windows use `python` instead of `python3`):

```bash
python3 -c "import socket;s=socket.create_connection(('infinitesp.local',23),5);s.sendall(b'REPORT?\r\n');open('report.json','wb').write(next(l for l in s.makefile('rb') if l.startswith(b'{')))"
```

To explore interactively instead (querying live values like `MODE?`, `Z1RT?`), connect with netcat and type commands:

```bash
nc infinitesp.local 23
```

> **Privacy note:** serials and dealer information are redacted in the REPORT output as of v2026.9.4. Device serials keep their first four characters (the week and year of manufacture); the rest of each serial field is masked. WiFi, cloud-account, and dealer registers are omitted entirely. No manual scrubbing is needed before posting. On older versions, open the file and remove the `serial` fields and any register data from `0104`, `060A`, `4608`, `4609`, and `460A` before posting publicly.

For timing-sensitive problems (mode changes that don't stick, flapping entities, suspected collisions), the JSONL stream capture is better than REPORT?: it carries per-frame timing. See [bus capture](bus-capture.md).
