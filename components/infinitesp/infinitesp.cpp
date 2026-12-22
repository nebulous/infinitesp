#include "infinitesp.h"
#include "version.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/time/real_time_clock.h"
#include "esphome/components/binary_sensor/binary_sensor.h"

#include <algorithm>
#include <cinttypes>

namespace esphome {
namespace infinitesp {

// Thermostat registers to poll (table, row)
// Thermostat registers the SAM polls to keep its cache current
static const uint8_t POLL_REGS[][2] = {
    {0x3B, 0x02},  // system state: temps, mode, humidity
    {0x3B, 0x03},  // zone settings: setpoints, fan, hold
};
static const uint8_t POLL_REG_COUNT = sizeof(POLL_REGS) / sizeof(POLL_REGS[0]);

// Slow-poll thermostat registers, polled less frequently than the 3B02/3B03
// fast poll. Mix of the device info block (0x0104) and thermostat-internal
// config tables (0x4xxx).
static const uint8_t SLOW_POLL_REGS[][2] = {
    {0x01, 0x04},  // device info: model, serial (manufacture date source)
    // Comfort rows 400A+zone-1 are polled per active zone (see slow-poll block)
    {0x3B, 0x04},  // vacation readback (#33, live 2026-10-09): the tstat serves
                    // 3B04 read-format (Active at [3], hours BE16 at [4..5]);
                    // replaces the setpoint-match heuristic + member readback
                    // once the entities are wired to it
    {0x40, 0x12},  // vacation settings (min/max temp, fan)
    {0x42, 0x02},  // fault history (10 entries × 7 bytes)
    {0x3B, 0x05},  // accessories: filter/UV/humidifier/ventilator life % +
                    // reminders. The tstat owns this table and serves it to a
                    // SAM read (real SAMs poll it ~6 s; life-% needs far less),
                    // so all SAM modes acquire it via the rotation. Fixes
                    // FILTRLVL?=0 in 0x93/emulated configs (#54). Passive
                    // installs keep the metric-units poll / snooped traffic.
    {0x3B, 0x06},  // dealer config row: fallback source for the dealer text
                    // sensors when 460A is not served (UIZ line has no 46xx
                    // table at all; Touch serves 3B06 as a truncating mirror
                    // of its own 460A). Served to 0x93 and 0x92 (2026-10-27,
                    // issue #59). Read reply lands under 0x20; the SAM-side
                    // seeded/written copy under 0x92 never enters the chain.
    {0x3D, 0x02},  // zone temps at 1/16 °F (issue #53; UIZ-line serves, ITC
                    // line refuses by silence -> backoff drops it; consumers
                    // keep the 3B02 fallback either way)
    {0x46, 0x08},  // WiFi: SSID, password, hostname
    {0x46, 0x09},  // Cloud: host, device IP
    {0x46, 0x0A},  // dealer info: name, brand, URL
};
static const uint8_t SLOW_POLL_REG_COUNT =
    sizeof(SLOW_POLL_REGS) / sizeof(SLOW_POLL_REGS[0]);  // derived: a row can't orphan the tail (issue #58 — 460A sat unpollled for 8 days)
static const uint32_t SLOW_POLL_INTERVAL_MS = 31000;  // poll every 31s (prime, avoids beating with other timers)

// ODU slow-poll union set: registers consumed by curated odu_* sensors that at
// least one equipment family never receives passively. 0304 (line voltage) is
// polled by some thermostats only while their status screen is open (issue #21);
// 3E01/3E02 (2-stage/two-capacity temps + stage) and 3E08 (identity) are not
// polled at all by some thermostats. One register per 31s cycle per observed
// class-5 device. Variable-speed units refuse the 3E entries with FUNC 0x15
// (probed live on a 24VNA9); refusals are blacklisted for the session.
static const uint16_t ODU_SLOW_POLL_REGS[] = {0x0304, 0x3E01, 0x3E02, 0x3E08};
static const uint8_t ODU_SLOW_POLL_REG_COUNT = sizeof(ODU_SLOW_POLL_REGS) / sizeof(ODU_SLOW_POLL_REGS[0]);
static const uint32_t ODU_SLOW_POLL_INTERVAL_MS = 31000;
// Table-name discovery: probe one observed (device, table) 0xNN01 per cycle.
// Conservative cadence to stay off the thermostat's bus schedule.
static const uint32_t DISCOVERY_POLL_INTERVAL_MS = 3500;
static const uint8_t TABLEDEF_ROW = 0x01;  // every table's self-describing register is at row 01

// How long we wait for a poll reply. The purge in loop() drops pending reads
// at this age; a discovery probe this old with no reply counts as a miss.
// Bus replies arrive in under 200 ms.
static const uint32_t POLL_REPLY_TIMEOUT_MS = 5000;
// No-reply backoff (issue #41): this many consecutive unanswered reads drops
// a slow-poll target from its rotation for the session. A pre-cloud UIZ
// ignores 4xxx reads instead of refusing them (~140 dead polls per capture),
// so silence needs a budget; a FUNC 0x15 refusal is authoritative and drops
// at once. Discovery gets fewer misses: it is diagnostics-only.
static const uint8_t SLOW_POLL_MISS_LIMIT = 5;
static const uint8_t DISCOVERY_MISS_LIMIT = 3;
// Thermostat comfort rows, zones 1-8 (slow_poll_owns_).
static const uint16_t COMFORT_ROW_FIRST = 0x400A;
static const uint16_t COMFORT_ROW_LAST = 0x4011;

// Install-discovery holdoff. The thermostat transmits as ADDR_DISCOVERY
// (0x1F) only while running system discovery/commissioning. In steady state
// that address never appears: across init captures it shows as a single ~10s
// burst and nothing else. The discovery sequence that follows the burst
// (thermostat-driven 3405 presence probing and 041e smart-sensor scans) is
// timing-sensitive. Unsolicited bus traffic from this component (polls,
// retransmits, discovery and metric probes) can corrupt it and make device
// detection fail (issue #8), so all five initiated-TX paths pause for this
// window after the last 0x1F frame. Reactive handling (READ/WRITE addressed to
// the emulated SAM/ZC) and passive snooping keep running, so the emulated
// devices stay discoverable.
//
// Discovery outlasts the 0x1F burst. Two init captures show the full discovery
// tail ending about 41s and 105s after the last 0x1F frame, so the holdoff
// must cover that tail. 180s covers both with margin. The spread between the
// two is the argument for a future refinement that re-arms the holdoff on
// observed 3405 presence frames instead of a fixed window. The constant lives
// in the header (DISCOVERY_HOLDOFF_MS) so the inline
// commissioning_holdoff_active_() helper can see it.

// Write retransmit delay. Each WRITE is re-sent once after this interval to
// ride through sporadic drops. Must stay <= PENDING_SETPOINT_WINDOW_MS/2
// (climate entity overlay) so a retransmit lands inside the newest change's
// overlay window — keeps the last-sent value winning on the bus and the UI
// free of snapback under rapid changes.
static const uint32_t RETRANSMIT_DELAY_MS = 4000;
// Total sends per queued WRITE frame (primary + retries), bus-idle gated.
static const uint8_t WRITE_ATTEMPTS = 3;
// Grace after the final mode-write attempt before checking the served
// stagmode nibble: the 3B0E ACK is receipt, not adoption. Two fast-poll
// cycles cover the observed 2-5 s ACK-to-adoption lag with margin.
static const uint32_t MODE_ADOPT_VERIFY_MS = 10000;

void InfinitESPComponent::setup() {
  ESP_LOGI("InfinitESP", "InfinitESP v%s build %s %s", INFINITESP_VERSION, __DATE__, __TIME__);
  ESP_LOGI("InfinitESP", "SAM Address=0x%02X", sam_address_);
  if (zc_enabled())
    ESP_LOGI("InfinitESP", "Zone Controller emulation at 0x%02X", zc_address_);
  if (idu_address_ != 0)
    ESP_LOGI("InfinitESP", "IDU pinned at 0x%02X (exact match, class matching off)", idu_address_);
  if (odu_address_ != 0)
    ESP_LOGI("InfinitESP", "ODU pinned at 0x%02X (exact match, class matching off)", odu_address_);
  if (experimental_heat_source_modes_)
    ESP_LOGW("InfinitESP",
             "EXPERIMENTAL heat-source modes enabled: emergency_heat/heat_pump writes do not "
             "select the heat source and can stop conditioning on some thermostats");

  // Hub-pinned unit addresses: push the exact node into every IDU/ODU-scoped
  // entity (bus_class 4/5 — the role marker the curated entity types spawn
  // with), unless the entity pins its own node via per-entity config. The pin
  // then takes precedence over the class gate in notify_entities_(), so
  // entities follow their node even off the assumed class (e.g. 0x3E). All
  // entities register at codegen before any setup() runs, so the list is
  // complete here.
  if (idu_address_ != 0 || odu_address_ != 0) {
    for (auto *entity : entities_) {
      if (entity->get_device_address() != 0)
        continue;  // explicit per-entity pin wins
      uint8_t cls = entity->get_bus_class();
      if (cls == CLASS_INDOOR_UNIT && idu_address_ != 0)
        entity->set_device_address(idu_address_);
      else if (cls == CLASS_OUTDOOR_UNIT && odu_address_ != 0)
        entity->set_device_address(odu_address_);
    }
  }

  // Initialize NVS-backed preference for cached WiFi credentials
  wifi_pref_ = global_preferences->make_preference<CachedWifi>(
    fnv1a_hash("InfinitESP::wifi_cache"), true);

  CachedWifi cached{};
  if (wifi_pref_.load(&cached) && cached.ssid[0] != '\0') {
    cached_wifi_ssid_ = cached.ssid;
    cached_wifi_password_ = cached.password;
    ESP_LOGI("InfinitESP", "Cached WiFi: SSID=%s", cached.ssid);
  }

  initialize_defaults_();
  rx_buffer_.reserve(FRAME_MAX_SIZE);

  // Push initialized register defaults to all sub-platforms
  // so they don't sit in "unknown" until the first bus reply
  if (sam_enabled()) {
    for (auto &kv : device_registers_[sam_address_]) {
      notify_entities_(sam_address_, kv.first);
    }
  }

  // Initialize status LED (if configured via YAML)
#ifdef USE_INFINITESP_FLOW_CONTROL_PIN
  if (flow_control_pin_ != nullptr) {
    flow_control_pin_->setup();
    flow_control_pin_->digital_write(false);
    ESP_LOGI("InfinitESP", "TX enable pin: configured");
  }
#endif

#ifdef USE_INFINITESP_STATUS_LED_PIN
  if (status_led_gpio_ != nullptr) {
    status_led_gpio_->setup();
    status_led_gpio_->digital_write(false);
    ESP_LOGI("InfinitESP", "Status LED: pin configured");
  }
#endif
#ifdef USE_INFINITESP_STATUS_LIGHT
  if (status_light_ != nullptr) {
    auto traits = status_light_->get_traits();
    status_light_has_rgb_ = traits.supports_color_capability(light::ColorCapability::RGB);
    ESP_LOGI("InfinitESP", "Status LED: light \"%s\" (RGB=%s)",
             status_light_->get_name().c_str(), status_light_has_rgb_ ? "yes" : "no");
  }
#endif
}

void InfinitESPComponent::loop() {
  // Publish the firmware version to the (optional) version text sensor once.
  if (version_text_sensor_ != nullptr && !version_published_) {
    version_text_sensor_->publish_state(INFINITESP_VERSION);
    version_published_ = true;
  }

  // Fire debounced timed-hold sets from the setter entities (see
  // queue_hold_set): one write per zone after the target settles.
  for (uint8_t z = 0; z < 8; z++) {
    if (pending_hold_sets_[z].active && millis() >= pending_hold_sets_[z].until_ms) {
      pending_hold_sets_[z].active = false;
      ESP_LOGI("InfinitESP", "Zone %u hold set -> %u min", z + 1, pending_hold_sets_[z].minutes);
      set_zone_hold(z + 1, pending_hold_sets_[z].minutes, pending_hold_sets_[z].source);
    }
  }

  uint32_t loop_start = millis();

  // NOTE: no echo suppression needed. RS485 auto-direction transceivers disable
  // RX during TX, so the UART RX buffer is empty after transmission — there is no
  // echo to drain. A previous 60ms drain window was removed because it was
  // discarding legitimate bus traffic (replies from other devices that arrived
  // within 60ms of our TX), causing ~50% poll timeouts and cascading CRC failures
  // from partial frames that straddled the drain boundary.

  // Check UART buffer fill level before draining
  int uart_available = available();
  if ((uint32_t) uart_available > diag_uart_hwm_) {
    diag_uart_hwm_ = uart_available;
  }
  // Flag if UART buffer is >75% full (approaching overflow)
  if (uart_available > 768) {  // 75% of 1024
    diag_uart_overflow_events_++;
    ESP_LOGW("InfinitESP", "UART BUFFER HIGH: %d bytes available (HWM=%" PRIu32 ") overflow_events=%" PRIu32,
             uart_available, diag_uart_hwm_, diag_uart_overflow_events_);
  }

  // Read all available bytes from primary UART (ABCD bus)
  while (available()) {
    uint8_t byte;
    read_byte(&byte);
    diag_total_rx_bytes_++;
    if (rx_hex_log_.size() < 512)
      rx_hex_log_.push_back(byte);
    parse_byte_(byte);
  }
  uint32_t now = millis();

  // Periodic diagnostics every 5 seconds
  if (now - diag_last_stats_time_ > 5000) {
    // Purge timed-out polls (anything older than 5s)
    uint32_t purged = 0;
    for (auto it = pending_polls_.begin(); it != pending_polls_.end();) {
      if (now - it->sent_ms > POLL_REPLY_TIMEOUT_MS) {
        ESP_LOGW("InfinitESP", "POLL TIMEOUT: tx_seq=%" PRIu32 " dest=%02X reg=%04X sent=%" PRIu32 "ms ago",
                 it->tx_seq, it->dest, it->reg_key, now - it->sent_ms);
        diag_reply_timeout_++;
        // Counts a no-reply miss (slow-poll pairs only; see the
        // POLL_REPLY_TIMEOUT_MS block). No misses from dead air: this path
        // sees only polls actually sent, and slow polls are gated off while
        // the bus is offline or in commissioning holdoff.
        uint8_t pdest = it->dest;
        uint16_t preg = it->reg_key;
        it = pending_polls_.erase(it);
        purged++;
        record_poll_miss_(pdest, preg);
      } else {
        ++it;
      }
    }
    diag_poll_purged_ += purged;

    // CRC pass rate over all complete frames (parsed / (parsed + failed)).
    // Inverts crc_fail into a quality metric where higher is better, and gives
    // the raw counter a denominator (issue #17: crc_fail=4118 looked alarming
    // on its own). 100% until the first frame arrives.
    uint32_t total_frames = diag_frames_parsed_ + diag_crc_fail_;
    float crc_ok = total_frames ? (100.0f * diag_frames_parsed_ / total_frames) : 100.0f;

    ESP_LOGI("InfinitESP", "STATS rx_bytes=%" PRIu32 " tx_bytes=%" PRIu32 " rx_frames=%" PRIu32 " tx_frames=%" PRIu32 " "
             "crc_fail=%" PRIu32 " crc_ok=%.2f%% stale=%" PRIu32 " ingress_drop=%" PRIu32 " resync=%" PRIu32 " "
             "uart_hwm=%" PRIu32 " overflow_evts=%" PRIu32 " "
             "reply_exp=%" PRIu32 " reply_got=%" PRIu32 " reply_timeout=%" PRIu32 " poll_pending=%zu poll_drop=%" PRIu32 " "
             "tx_flush_max=%" PRIu32 "ms loop_max=%" PRIu32 "ms inter_frame=%" PRIu32 "..%" PRIu32 "ms",
             diag_total_rx_bytes_, diag_total_tx_bytes_, diag_frames_parsed_, diag_tx_seq_,
             diag_crc_fail_, crc_ok, diag_stale_discard_, diag_ingress_drop_, diag_resync_,
             diag_uart_hwm_, diag_uart_overflow_events_,
             diag_reply_expected_, diag_reply_received_, diag_reply_timeout_,
             pending_polls_.size(), diag_poll_dropped_,
             diag_tx_flush_max_ms_, diag_loop_max_ms_,
             diag_inter_frame_min_ms_ == UINT32_MAX ? 0 : diag_inter_frame_min_ms_,
             diag_inter_frame_max_ms_);
    diag_last_stats_time_ = now;
    // Reset peak trackers each stats interval
    diag_uart_hwm_ = 0;
    diag_tx_flush_max_ms_ = 0;
    diag_loop_max_ms_ = 0;
    diag_inter_frame_min_ms_ = UINT32_MAX;
    diag_inter_frame_max_ms_ = 0;
  }

  // Flush raw hex log every 200ms of inactivity (DEBUG level to reduce overhead)
  // Use heap-allocated string to avoid stack overflow with large bursts
  if (!rx_hex_log_.empty() && (now - last_rx_time_ > 200)) {
    std::string hex;
    hex.reserve(rx_hex_log_.size() * 3);
    for (size_t i = 0; i < rx_hex_log_.size(); i++) {
      char tmp[4];
      snprintf(tmp, sizeof(tmp), "%02X ", rx_hex_log_[i]);
      hex.append(tmp);
    }
    ESP_LOGV("InfinitESP", "RAW RX (%d bytes): %s", rx_hex_log_.size(), hex.c_str());
    rx_hex_log_.clear();
  }

  // Check bus online status (timeout 30s)
  if (bus_online_ && (now - last_reply_time_ > 30000)) {
    bus_online_ = false;
    ESP_LOGW("InfinitESP", "Bus offline - no replies for 30s");
    notify_entities_(0, 0);
  }

  // One-shot: inject cached WiFi credentials ~15s after boot if WiFi isn't connected yet.
  // This gives the primary (secrets.yaml) credentials time to connect first.
  if (!wifi_injected_ && now > 15000) {
    wifi_injected_ = true;
    inject_cached_wifi_();
  }

  // Update status LED (blink patterns / color changes)
  update_status_led_();

  const uint32_t since_own_tx_ms = last_own_tx_ms_ ? (now - last_own_tx_ms_) : 1000;

  // Poll thermostat every 3 seconds.
  // Gap: 50ms of silence since the last byte RECEIVED (byte-boundary). The
  // thermostat's own inter-frame gap is 10-30ms, so 50ms of byte silence
  // means the bus is genuinely idle between transactions. Byte-boundary is
  // load-bearing (issue #56): a frame-boundary measure (time since the last
  // COMPLETE frame) is blind to a frame still in progress. A 252-byte 0x57
  // status reply (8 header + 0xF2 payload + 2 CRC) is 66ms on the wire at
  // 38400 baud; through those 66ms the frame-boundary gate keeps reporting
  // the stale inter-frame gap, passes the >50ms test, and transmits
  // mid-frame - captured as repeated 252-byte CRC failures on a 290VAN/0x57
  // rig, dropping to zero once idle was measured from the last byte. Any
  // received byte refreshes last_rx_time_, including boundary junk dropped
  // at ingress (a driver-enable edge glitch is still bus activity).
  // (The 200ms below is a different thing: a post-transmit busy window, not
  // an idle threshold.) Our own transmit never comes back through the
  // receiver (half-duplex, RX muted during TX), so idle measured from the
  // last byte HEARD keeps growing after we send. A second read could then go
  // out one loop iteration (~10 ms) after the first, exactly when the
  // thermostat's reply (~11 ms typical, ~110 ms when it defers past its own
  // poll) is on the wire; both are lost and a CRC-failed fragment is left
  // behind. Count the 200 ms after our own transmit as busy. On a two-zone
  // bus (~21 frames/s) this took unanswered SAM reads from 10% to 5% and
  // made zone 2's comfort row (400B) readable at all; on a quieter
  // single-zone bus it shows as the ~0.75% CRC-fail rate in SAM mode vs
  // ~0.01% listen-only.
  const uint32_t bus_idle_ms =
      (since_own_tx_ms < 200) ? 0 : (last_rx_time_ ? (now - last_rx_time_) : 1000);

  // Install-discovery holdoff (issue #8). Pause all five initiated-TX paths
  // while the thermostat runs discovery/commissioning (ADDR_DISCOVERY 0x1F
  // seen recently), to avoid corrupting its timing-sensitive zone and
  // smart-sensor presence probing. Reactive READ/WRITE handling and snooping
  // are not gated: the emulated SAM/ZC must stay discoverable. See
  // dispatch_frame_() for the stamp and DISCOVERY_HOLDOFF_MS for the window.
  const bool discovery_holdoff = commissioning_holdoff_active_();
  if (!discovery_holdoff && discovery_holdoff_engaged_) {
    discovery_holdoff_engaged_ = false;
    ESP_LOGI("InfinitESP", "Install discovery holdoff expired - resuming initiated bus TX");
  }

  // Drain a due write frame (first due in queue order, bus-idle gated; scan
  // instead of front-only so a deliberately deferred write — the half-degree
  // row write, which must land after the thermostat regenerates the manual
  // entry — does not head-of-line block younger urgent writes). Suppresses
  // the fast/slow polls this iteration to avoid back-to-back TX to the thermostat.
  bool retransmit_sent = false;
  if (!discovery_holdoff && !pending_retransmits_.empty() && bus_idle_ms > 50) {
    auto due = pending_retransmits_.end();
    for (auto it = pending_retransmits_.begin(); it != pending_retransmits_.end(); ++it) {
      if ((int32_t) (it->fire_ms - now) <= 0) { due = it; break; }
    }
    if (due != pending_retransmits_.end()) {
      PendingRetransmit r = *due;
      pending_retransmits_.erase(due);
      uint16_t rk = r.payload.size() >= 3 ? (uint16_t) ((r.payload[1] << 8) | r.payload[2]) : 0;
      ESP_LOGI("InfinitESP", "TX WRITE %04X (retries left %" PRIu8 ", %zu queued)",
               rk, r.attempts_left, pending_retransmits_.size());
      // Each retry expects the original logical mode, even if the firmware
      // identity changes while queued. An ACK alone does not confirm adoption.
      if (r.requested_mode != 0xFF) {
        mode_verify_nibble_ = r.requested_mode;
        mode_verify_deadline_ms_ = now + MODE_ADOPT_VERIFY_MS;
      }
      send_frame_(r.dst, r.dst_bus, r.func, r.payload);
      r.sent = true;
      if (r.attempts_left > 0) {
        r.attempts_left--;
        r.fire_ms = now + RETRANSMIT_DELAY_MS;
        pending_retransmits_.push_back(r);
      }
      retransmit_sent = true;
    }
  }

  // Deferred mode-write adoption check: compare the thermostat's served
  // stagmode nibble MODE_ADOPT_VERIFY_MS after the last mode-write attempt.
  // Without this a refused or normalized write is silent (the select just
  // reverts on the next poll); the WARN names both nibbles so remote logs
  // distinguish refusal (serving off) from normalization (serving heat).
  // Judged only while the served stage nibble is 0: above stage 0 the mode
  // nibble holds the active direction (see ARCHITECTURE, system-mode ADR),
  // so a mode write landing mid-cycle cannot be assessed; disarm instead
  // of risking a false WARN (the select revert stays visible either way).
  if (mode_verify_deadline_ms_ != 0 && (int32_t) (now - mode_verify_deadline_ms_) >= 0) {
    mode_verify_deadline_ms_ = 0;
    auto *served_data = get_register(ADDR_THERMOSTAT, REG_SAM_STATE);
    if (served_data == nullptr)
      served_data = get_register(sam_address_, REG_SAM_STATE);
    if (served_data && served_data->size() > REG3B02_STAGMODE) {
      uint8_t served = served_data->at(REG3B02_STAGMODE);
      if ((served & 0x0F) != mode_verify_nibble_ && (served >> 4) == 0) {
        // Unknown nibbles (6-15) must not index-wrap onto a wrong name.
        auto nibble_name = [](uint8_t n) -> const char * {
          return n < 6 ? SYSMODE_NAMES[n] : "unknown";
        };
        ESP_LOGW("InfinitESP",
                 "System mode write not adopted: requested %s (nibble %u), thermostat serving %s (nibble %u)",
                 nibble_name(mode_verify_nibble_), mode_verify_nibble_, nibble_name(served), served);
      }
    }
  }

  bool fast_poll_sent = false;
  if (!discovery_holdoff && sam_enabled() && !retransmit_sent && (now - last_poll_time_ > 3000) && bus_idle_ms > 50) {
    poll_thermostat_();
    last_poll_time_ = now;
    fast_poll_sent = true;
  }

  // Slow-poll 0x4xxx thermostat config registers on their own schedule.
  // MUST NOT fire in the same loop iteration as the fast poll — sending
  // two READ frames to the same thermostat back-to-back causes the echo
  // drain to eat one of the replies (observed 44% poll timeout rate).
  bool tstat_slow_sent = false;
  if (!discovery_holdoff && sam_enabled() && !fast_poll_sent && !retransmit_sent && bus_online_ &&
      (now - last_slow_poll_time_ >= SLOW_POLL_INTERVAL_MS) && bus_idle_ms > 50) {
    // Rotation: one comfort row per set bit in the 3B02 active-zones mask
    // (400A for zone 1, 400B for zone 2, ...) first, then the fixed registers.
    // Comfort-first keeps zone 1's 400A in the first slot after boot (the
    // preset matcher needs it) and picks up extra zones one slot later each.
    // The mask is re-read each rotation, so a re-commissioned zone count takes
    // effect without a reboot. Mask unreadable (early boot) degrades to zone
    // 1's row only, which is what a single-zone system needs anyway.
    // Dropped targets are filtered out before slotting, so survivors are
    // polled more often (a control serving only 0104 settles to 0104 every
    // 31 s) and comfort-first ordering survives.
    uint8_t active = get_zone_active_mask();
    uint8_t n_active = 0;
    for (uint8_t b = 0; b < 8; b++)
      n_active += (active >> b) & 1;
    if (n_active == 0) {
      active = 0x01;
      n_active = 1;
    }
    uint16_t cand[SLOW_POLL_REG_COUNT + 8];  // max: 8 comfort rows + fixed set
    uint8_t n_cand = 0;
    for (uint8_t zone = 1; zone <= 8; zone++) {
      if (active & (1 << (zone - 1))) {
        uint16_t key = comfort_reg_for_zone(zone);
        if (!poll_target_dropped_(ADDR_THERMOSTAT, key))
          cand[n_cand++] = key;
      }
    }
    for (uint8_t i = 0; i < SLOW_POLL_REG_COUNT; i++) {
      uint16_t key = (SLOW_POLL_REGS[i][0] << 8) | SLOW_POLL_REGS[i][1];
      if (!poll_target_dropped_(ADDR_THERMOSTAT, key))
        cand[n_cand++] = key;
    }
    if (n_cand > 0) {
      uint16_t sreg_key = cand[slow_poll_index_++ % n_cand];
      ESP_LOGI("InfinitESP", "SLOW POLL thermostat for %04X", sreg_key);

      PendingPoll spp;
      spp.sent_ms = millis();
      spp.dest = ADDR_THERMOSTAT;
      spp.reg_key = sreg_key;
      pending_polls_.push_back(spp);
      diag_reply_expected_++;

      std::vector<uint8_t> spayload = {0x00, (uint8_t) (sreg_key >> 8), (uint8_t) (sreg_key & 0xFF)};
      send_frame_(ADDR_THERMOSTAT, 0x01, FUNC_READ, spayload);
      pending_polls_.back().tx_seq = diag_tx_seq_;
    }
    last_slow_poll_time_ = now;
    tstat_slow_sent = true;
  }

  // ODU slow poll: acquisition backstop for registers the local thermostat
  // never polls (or polls only while its status screen is open). Same one-TX-
  // per-iteration rule; phase-shifted half a cycle from the thermostat slow
  // poll (see last_odu_slow_poll_time_) so they never share an iteration.
  if (!discovery_holdoff && sam_enabled() && !fast_poll_sent && !retransmit_sent && !tstat_slow_sent &&
      bus_online_ && (now - last_odu_slow_poll_time_ >= ODU_SLOW_POLL_INTERVAL_MS) && bus_idle_ms > 50) {
    poll_odu_slow_();
    last_odu_slow_poll_time_ = now;
  }

  // Table-name discovery: probe one observed device's 0xNN01 register from
  // ADDR_FAKESAM (0x93) when 0x93 is free (not our SAM address). One query
  // per cycle, never in the same iteration as a thermostat poll. Paused
  // while a diagnostic scan runs (the scan owns 0x93-seat probing).
  if (!discovery_holdoff && sam_address_ != ADDR_FAKESAM && bus_online_ &&
      !diag_scan_active() &&
      !fast_poll_sent && !retransmit_sent &&
      (now - last_discovery_poll_ms_ >= DISCOVERY_POLL_INTERVAL_MS) && bus_idle_ms > 50) {
    poll_discovery_();
    last_discovery_poll_ms_ = now;
  }

  // Metric-units poll (AUTO mode, NOT emulating the SAM): the thermostat
  // doesn't push 3B06 without a SAM, so poll its 3B05 as FakeSAM. Once on
  // first RX activity, then every 5 min in case the user changes the unit.
  // When emulating the SAM, the tstat's 3B06 push is the source (no poll).
  // NOTE: gated on last_rx_time_ (frames being seen), NOT bus_online_ — that
  // flag only flips for replies addressed to us, which never happens in a
  // pure-passive (no-emulation) config.
  bool bus_active = (now - last_rx_time_) < 5000;
  if (!discovery_holdoff && temperature_unit_ == TemperatureUnit::AUTO && !sam_enabled() &&
      sam_address_ != ADDR_FAKESAM && bus_active && !diag_scan_active() &&
      !fast_poll_sent && !retransmit_sent && bus_idle_ms > 50 &&
      (!metric_units_known_ || (now - last_unit_poll_ms_) > 300000) &&
      (now - last_unit_poll_ms_) > 5000) {
    poll_metric_units_();
    last_unit_poll_ms_ = now;
  }

  // Diagnostic workbench service pass (SCAN? engine, REG? mailbox TX,
  // REG! write drain). Same gates as the pollers; discovery and the metric
  // poll pause while a scan runs so 0x93-seat frames are unambiguous.
  if (!discovery_holdoff && bus_idle_ms > 50)
    diag_service_(now, bus_idle_ms, discovery_holdoff);

  // ZC sensor staleness fallback: check every 10s
  if (zc_enabled() && (now - last_zc_sensor_check_ > 10000)) {
    last_zc_sensor_check_ = now;
    check_zc_sensor_fallback_();
  }

  // Track loop duration
  uint32_t loop_ms = millis() - loop_start;
  if (loop_ms > diag_loop_max_ms_) {
    diag_loop_max_ms_ = loop_ms;
    if (loop_ms > 10) {
      ESP_LOGW("InfinitESP", "SLOW LOOP: %" PRIu32 "ms (uart_avail=%d at entry)", loop_ms, uart_available);
    }
  }
}

// --- Frame Parsing ---

void InfinitESPComponent::parse_byte_(uint8_t byte) {
  uint32_t now = millis();

  // Discard buffer if >100ms gap between bytes (stale data)
  if (!rx_buffer_.empty() && (now - last_rx_time_ > 100)) {
    // Log the stale data for analysis (truncate to 64 bytes)
    char hex_buf[64 * 3 + 1] = {};
    for (size_t i = 0; i < rx_buffer_.size() && i < 64; i++) {
      snprintf(hex_buf + i * 3, 4, "%02X ", rx_buffer_[i]);
    }
    ESP_LOGW("InfinitESP", "STALE DISCARD seq=%" PRIu32 " (%zu bytes), gap=%" PRIu32 "ms data=[%s%s]",
             diag_rx_seq_, rx_buffer_.size(), now - last_rx_time_,
             hex_buf, rx_buffer_.size() > 64 ? "..." : "");
    rx_buffer_.clear();
    diag_stale_discard_++;
  }
  last_rx_time_ = now;

  // Inter-frame junk (issue #55): some transmitters (SYSTXCCWIC01 thermostat)
  // glitch the line at their driver-enable edge, which our receiver decodes as
  // a phantom start bit followed by idle marks: 0xFE/0xFF LSB-first. No valid
  // device address is >= 0xFE (broadcast is 0xF1), so at a frame boundary
  // these bytes are line noise, never frame data. Only skipped on an EMPTY
  // buffer; mid-frame 0xFE/0xFF are legal payload bytes.
  if (rx_buffer_.empty() && (byte == 0xFE || byte == 0xFF)) {
    diag_ingress_drop_++;
    ESP_LOGD("InfinitESP", "ingress drop: stray %02X between frames (#%" PRIu32 ")",
             byte, diag_ingress_drop_);
    return;
  }

  rx_buffer_.push_back(byte);
  try_parse_buffer_();
}

// Parse loop over rx_buffer_: dispatch complete valid frames, recover from
// misalignment. Called after each pushed byte; re-entrant by construction
// (every continue path consumes or waits, never spins: each resync iteration
// erases >= 1 byte, each dispatch clears the buffer).
void InfinitESPComponent::try_parse_buffer_() {
  for (;;) {
    // Need at least header to determine frame size
    if (rx_buffer_.size() < FRAME_HEADER_SIZE + FRAME_CRC_SIZE)
      return;

    uint8_t payload_len = rx_buffer_[4];
    uint16_t expected_size = FRAME_HEADER_SIZE + payload_len + FRAME_CRC_SIZE;

    if (rx_buffer_.size() < expected_size) {
      // Incomplete frame. len is u8, so expected <= 265 and the buffer is
      // self-bounded below FRAME_MAX_SIZE; no overflow guard needed.
      return;
    } else {
      // Full frame received - validate
      diag_rx_seq_++;

      // Track inter-frame timing
      uint32_t frame_now = millis();
      if (diag_last_frame_time_ > 0) {
        uint32_t gap = frame_now - diag_last_frame_time_;
        if (gap < diag_inter_frame_min_ms_) diag_inter_frame_min_ms_ = gap;
        if (gap > diag_inter_frame_max_ms_) diag_inter_frame_max_ms_ = gap;
      }
      diag_last_frame_time_ = frame_now;

      if (validate_frame_(expected_size)) {
        diag_frames_parsed_++;
        dispatch_frame_(expected_size);
        // Consume only this frame, not the whole buffer: after a resync
        // (or a poisoned-len recovery) the buffer can hold this frame plus
        // the leading bytes of the next one, and a backlog would otherwise
        // be discarded frame-by-frame (issue #56). The loop re-parses
        // whatever remains buffered.
        rx_buffer_.erase(rx_buffer_.begin(), rx_buffer_.begin() + expected_size);
        continue;
      }
    }

    // CRC-fail / misalignment recovery (issue #55)
    diag_crc_fail_++;
    {
      char hex_buf[64 * 3 + 1] = {};
      for (size_t i = 0; i < rx_buffer_.size() && i < 64; i++) {
        snprintf(hex_buf + i * 3, 4, "%02X ", rx_buffer_[i]);
      }
      ESP_LOGW("InfinitESP", "CRC FAIL seq=%" PRIu32 " (%zu bytes): [%s%s]",
               diag_rx_seq_, rx_buffer_.size(), hex_buf, rx_buffer_.size() > 64 ? "..." : "");
    }

    // Resync (issue #55): a single stray byte in front of a frame (or a
    // mid-stream capture start) misreads the len byte and fails CRC; the
    // following frame(s) used to be eaten too. Scan forward for the next
    // plausible header signature and re-parse from there instead of
    // discarding the buffer.
    size_t sync = find_frame_sync_(1);
    if (sync == rx_buffer_.size()) {
      rx_buffer_.clear();
      return;
    }
    diag_resync_++;
    ESP_LOGD("InfinitESP", "resync: dropping %zu leading byte(s) (#%" PRIu32 ")",
             sync, diag_resync_);
    rx_buffer_.erase(rx_buffer_.begin(), rx_buffer_.begin() + sync);
    // Loop: the shifted remainder is a partial or complete frame.
  }
}

// Find the next offset >= from where a plausible ABCD header starts:
// dst_bus 0x01 (or 0xF1 broadcast), src_bus 0x01, len 1..255. Returns
// rx_buffer_.size() when none. Deliberately loose (no pid/ext/func checks:
// not vendor-guaranteed) - a false sync self-heals by failing CRC here and
// advancing the scan again.
size_t InfinitESPComponent::find_frame_sync_(size_t from) {
  for (size_t i = from; i + 5 <= rx_buffer_.size(); i++) {
    uint8_t dst_bus = rx_buffer_[i + 1];
    if (dst_bus != 0x01 && dst_bus != 0xF1)
      continue;
    if (rx_buffer_[i + 3] != 0x01)
      continue;
    if (rx_buffer_[i + 4] == 0)
      continue;
    return i;
  }
  return rx_buffer_.size();
}

bool InfinitESPComponent::validate_frame_(uint16_t frame_len) {
  // frame_len is derived from the frame's own len byte (rx_buffer_[4]) by
  // the caller, NOT from the buffer size: with a backlog (this frame plus
  // the start of the next) the buffer tail sits inside the NEXT frame, and
  // a size-derived CRC read fails every valid frame in the backlog
  // (issue #56).
  if (frame_len < FRAME_MIN_SIZE || rx_buffer_.size() < frame_len)
    return false;

  uint16_t computed = compute_crc_(rx_buffer_.data(), frame_len - 2);
  uint16_t received = rx_buffer_[frame_len - 2] | (rx_buffer_[frame_len - 1] << 8);
  return computed == received;
}

void InfinitESPComponent::dispatch_frame_(uint16_t frame_len) {
  // Parse frame fields
  current_frame_.dst = rx_buffer_[0];
  current_frame_.dst_bus = rx_buffer_[1];
  current_frame_.src = rx_buffer_[2];
  current_frame_.src_bus = rx_buffer_[3];
  current_frame_.length = rx_buffer_[4];
  current_frame_.pid = rx_buffer_[5];
  current_frame_.ext = rx_buffer_[6];
  current_frame_.func = rx_buffer_[7];
  // Bounded by frame_len (from the len byte), never rx_buffer_.end(): with
  // a backlog, end() lands inside the NEXT frame and splices its leading
  // bytes into this frame's payload - a CRC-passing frame with a corrupt
  // payload (issue #56).
  current_frame_.payload.assign(rx_buffer_.begin() + FRAME_HEADER_SIZE,
                                rx_buffer_.begin() + frame_len - FRAME_CRC_SIZE);

  // Log all RX frames to traffic capture. Before the handlers: a handler may
  // synchronously transmit a reply (transmit_frame_ blocks in flush() for its
  // wire time), and that reply's TX line is stamped pre-transmission - logging
  // the RX frame after the handlers inverted request/reply order in the JSONL
  // stream by the reply's wire time (found cross-checking the issue #55
  // capture, where it read as a ~5 s SAM reply latency).
  if (current_frame_.payload.size() >= 3) {
    log_traffic_(current_frame_.src, current_frame_.dst, current_frame_.func,
                (current_frame_.payload[1] << 8) | current_frame_.payload[2],
                current_frame_.payload);
  }

  // Log parsed frame at INFO level with sequence number
  const char *func_name = "???";
  switch (current_frame_.func) {
    case FUNC_READ:      func_name = "READ"; break;
    case FUNC_REPLY:     func_name = "REPLY"; break;
    case FUNC_WRITE:     func_name = "WRITE"; break;
    case FUNC_EXCEPTION: func_name = "EXCEPTION"; break;
  }
  // Compact payload hex (limit to 32 bytes for log readability)
  size_t hex_len = current_frame_.payload.size() < 32 ? current_frame_.payload.size() : 32;
  char payload_hex[32 * 3 + 1] = {};
  for (size_t i = 0; i < hex_len; i++) {
    snprintf(payload_hex + i * 3, 4, "%02X ", current_frame_.payload[i]);
  }
  ESP_LOGV("InfinitESP", "RX#%u %02X[%d]->%02X[%d] %s len=%d plen=%d [%s%s],",
           diag_rx_seq_,
           current_frame_.src, current_frame_.src_bus,
           current_frame_.dst, current_frame_.dst_bus,
           func_name, current_frame_.length, current_frame_.payload.size(),
           payload_hex, current_frame_.payload.size() > 32 ? "..." : "");

  // The thermostat transmits as ADDR_DISCOVERY (0x1F) only during system
  // discovery/commissioning. Stamp it so loop() can pause initiated TX for
  // the holdoff window (issue #8). Reactive handling below is unaffected: the
  // emulated SAM/ZC stays discoverable.
  if (current_frame_.src == ADDR_DISCOVERY || current_frame_.dst == ADDR_DISCOVERY) {
    discovery_seen_ = true;
    last_discovery_ms_ = millis();
    if (!discovery_holdoff_engaged_) {
      discovery_holdoff_engaged_ = true;
      ESP_LOGI("InfinitESP", "Install discovery (0x1F) observed - pausing initiated bus TX for %us",
               (unsigned) (DISCOVERY_HOLDOFF_MS / 1000));
    }
  }

  // Check if addressed to us (SAM, optional zone controller, or optional NIM)
  bool to_us = (sam_enabled() && current_frame_.dst == sam_address_);
  bool to_zc = is_emu_zc_addr_(current_frame_.dst);
  bool to_nim = is_emu_nim_addr_(current_frame_.dst);

  // Diagnostic-seat claims (SCAN? / REG? / REG!): REPLY and EXCEPTION frames
  // addressed to the 0x93 seat are offered to the diagnostic engines before
  // the poll-match, write-ACK, and discovery paths. Claiming is by exact
  // (src, reg) match against outstanding diagnostic requests where the
  // payload carries one, so ordinary traffic (including the fake-SAM-mode
  // slow-poll replies that share dst 0x93) is untouched unless a diagnostic
  // request for that same (src, reg) is in flight.
  const bool diag_claimed =
      (current_frame_.dst == ADDR_FAKESAM) &&
      (current_frame_.func == FUNC_REPLY || current_frame_.func == FUNC_EXCEPTION) &&
      diag_claim_frame_();

  // Write-ACK handling: a bare [00] REPLY addressed to one of our
  // emulated addresses indicates acceptance of a WRITE we sent.
  // Remove already-sent queue entries for that destination so successful
  // writes don't retransmit  (previously every write sent WRITE_ATTEMPTS times
  // regardless; 2026-09-30 wire capture, PR #44 thread). Payload size
  // separates ACKs from read replies ([00, table, row, data...]). Only
  // already-sent entries match, so a 3B03 notify's ACK cannot cancel an
  // unsent 3B02 write queued behind it. Unmatched ACKs are ignored (seen
  // once: six ACKs for one command right after OTA).
  if (!diag_claimed && current_frame_.func == FUNC_REPLY && (to_us || to_zc) &&
      current_frame_.payload.size() == 1 && current_frame_.payload[0] == 0x00) {
    for (auto it = pending_retransmits_.begin(); it != pending_retransmits_.end(); ++it) {
      if (it->sent && it->dst == current_frame_.src) {
        uint16_t rk = it->payload.size() >= 3 ? (uint16_t) ((it->payload[1] << 8) | it->payload[2]) : 0;
        pending_retransmits_.erase(it);
        diag_ack_consumed_++;
        ESP_LOGI("InfinitESP", "WRITE ACK from %02X: %04X acknowledged, dropping retransmit (%zu queued)",
                 current_frame_.src, rk, pending_retransmits_.size());
        break;
      }
    }
  }

  // Reply matching: if this is a REPLY addressed to us, check against pending polls
  if (!diag_claimed && current_frame_.func == FUNC_REPLY && to_us) {
    diag_reply_received_++;
    if (current_frame_.payload.size() >= 3) {
      uint16_t reply_reg = (current_frame_.payload[1] << 8) | current_frame_.payload[2];
      // Find matching pending poll (most recent match)
      bool matched = false;
      for (auto it = pending_polls_.rbegin(); it != pending_polls_.rend(); ++it) {
        if (it->dest == current_frame_.src && it->reg_key == reply_reg) {
          uint32_t rtt = millis() - it->sent_ms;
          ESP_LOGD("InfinitESP", "REPLY MATCHED: rx_seq=%" PRIu32 " matched tx_seq=%" PRIu32 " dest=%02X reg=%04X rtt=%" PRIu32 "ms",
                   diag_rx_seq_, it->tx_seq, it->dest, it->reg_key, rtt);
          // Erase by converting reverse iterator to forward iterator
          auto fwd = std::prev(it.base());
          uint8_t mdest = fwd->dest;
          uint16_t mreg = fwd->reg_key;
          pending_polls_.erase(fwd);
          // Any reply resets that pair's no-reply miss count.
          reset_poll_misses_(mdest, mreg);
          matched = true;
          break;
        }
      }
      if (!matched) {
        ESP_LOGW("InfinitESP", "REPLY UNMATCHED: rx_seq=%" PRIu32 " from=%02X reg=%04X (pending=%zu)",
                 diag_rx_seq_, current_frame_.src, reply_reg, pending_polls_.size());
      }
    }
  }

  // Handle replies from thermostat regardless of to_us flag.
  // Our poll responses have dst=our address (to_us=true), but the original
  // snooping path only checked the else branch. Thermostat may also send
  // replies addressed to us or to broadcast. Discovery replies (dst=0x93)
  // are handled separately below, so exclude them here.
  bool reply_handled = false;
  if (current_frame_.src == ADDR_THERMOSTAT && current_frame_.func == FUNC_REPLY &&
      current_frame_.dst != ADDR_FAKESAM) {
    handle_reply_();
    reply_handled = true;
  }

  if (!diag_claimed && current_frame_.func == FUNC_REPLY && current_frame_.dst == ADDR_FAKESAM) {
    handle_discovery_reply_();
  } else if (!diag_claimed && current_frame_.func == FUNC_EXCEPTION && current_frame_.dst == ADDR_FAKESAM) {
    // A FUNC 0x15 refusal of a tabledef probe, addressed to 0x93. It never
    // reaches handle_exception_ (that matches pending_polls_, which discovery
    // probes never enter), so without this branch the pair would retry
    // forever.
    handle_discovery_exception_();
  } else if (!reply_handled && (to_us || to_zc || to_nim)) {
    switch (current_frame_.func) {
      case FUNC_READ:
        handle_read_request_();
        break;
      case FUNC_WRITE:
        handle_write_request_();
        break;
      case FUNC_REPLY:
        // Reply to OUR poll from a non-thermostat device (ODU slow poll). Same
        // path as thermostat replies: store under the reply's source address
        // and notify, so actively-polled ODU registers behave identically to
        // passively-snooped ones.
        handle_reply_();
        break;
      case FUNC_EXCEPTION:
        // 0x15: the device refuses the register (e.g. variable-speed ODU has
        // no table 3E). Match the pending poll and blacklist the pair.
        handle_exception_();
        break;
      default:
        break;
    }
  } else if (!reply_handled) {
    handle_passive_frame_();
  }
}

void InfinitESPComponent::handle_passive_frame_() {
  // Passive snooping: capture REPLY frames from IDU (0x40) and ODU (0x52)
  // that the thermostat polls. We observe but don't initiate these transactions.
  if (current_frame_.func == FUNC_REPLY && current_frame_.payload.size() > 3) {
    if (is_idu_addr_(current_frame_.src) || is_odu_addr_(current_frame_.src)) {
      uint8_t table = current_frame_.payload[1];
      uint8_t row = current_frame_.payload[2];
      uint16_t reg_key = (table << 8) | row;
      std::vector<uint8_t> data(current_frame_.payload.begin() + 3, current_frame_.payload.end());
      store_register_(current_frame_.src, reg_key, data);

      // Log decoded IDU data via accessors (single source of truth for offsets)
      if (is_idu_addr_(current_frame_.src) && reg_key == REG_IDU_STATUS) {
        float blower_rpm = idu_blower_rpm_(data);
        if (!std::isnan(blower_rpm))
          ESP_LOGD("InfinitESP", "IDU 0306: blower_rpm=%u", (unsigned) blower_rpm);
      }
      if (is_idu_addr_(current_frame_.src) && reg_key == REG_IDU_CONFIG) {
        float airflow_cfm = idu_airflow_cfm_(data);
        if (!std::isnan(airflow_cfm))
          ESP_LOGD("InfinitESP", "IDU 0316: airflow_cfm=%u elec_heat=%d",
                   (unsigned) airflow_cfm, (int) idu_electric_heat_(data));
      }

      // Log decoded ODU data
      if (is_odu_addr_(current_frame_.src) && reg_key == REG_ODU_STATUS2 && data.size() >= 1) {
        ESP_LOGD("InfinitESP", "ODU 0303: stage=%u raw=[%02X %02X %02X %02X]",
                 data[0] >> 1, data[0], data.size() > 1 ? data[1] : 0,
                 data.size() > 2 ? data[2] : 0, data.size() > 3 ? data[3] : 0);
      }
      if (is_odu_addr_(current_frame_.src) && reg_key == REG_ODU_COMP_SPEED) {
        float target = odu_compressor_target_rpm_(data);
        float actual = odu_compressor_actual_rpm_(data);
        if (!std::isnan(target) && !std::isnan(actual))
          ESP_LOGD("InfinitESP", "ODU 0604: target_rpm=%u actual_rpm=%u (%u bytes)",
                   (unsigned) target, (unsigned) actual, data.size());
      }
      if (is_odu_addr_(current_frame_.src) && reg_key == REG_ODU_DEMAND && data.size() >= 7) {
        ESP_LOGD("InfinitESP", "ODU 0608: requested_cfm=%u expansion_valve=%.0f%% raw=[%02X %02X %02X %02X %02X %02X %02X]",
                 (unsigned) odu_requested_cfm_(data),
                 odu_expansion_valve_(data),
                 data[0], data[1], data[2], data[3], data[4], data[5], data[6]);
      }
      if (is_odu_addr_(current_frame_.src) && reg_key == REG_ODU_STAGE_INFO && data.size() >= 1) {
        ESP_LOGD("InfinitESP", "ODU 060e: stage=%u raw=[%02X]",
                 (unsigned) odu_stage_(data), data[0]);
      }

      if (is_odu_addr_(current_frame_.src) && reg_key == REG_ODU_FLOATS && data.size() >= 25) {
        ESP_LOGI("InfinitESP", "ODU 061f: sh_tgt=%.1f sh_act=%.1f sc_tgt=%.1f sc_act=%.1f dyn=%.1f unk=%.3f",
                 odu_float_(data, 1), odu_float_(data, 2),
                 odu_float_(data, 3), odu_float_(data, 4),
                 odu_float_(data, 5), odu_float_(data, 6));
      }

      // ODU register 0302: typed-TLV entries [u16 type, u16 value], raw/16.
      // Log the common types when present (family-dependent; see infinitesp.h).
      if (is_odu_addr_(current_frame_.src) && reg_key == REG_ODU_STATUS1 && data.size() >= 8) {
        ESP_LOGD("InfinitESP", "ODU 0302: oat=%.1f oct=%.1f suct=%.1f ssh=%.1f osp=%.1f dis=%.1f",
                 odu_tlv_value_f_(data, ODU_TLV_OAT), odu_tlv_value_f_(data, ODU_TLV_OCT),
                 odu_tlv_value_f_(data, ODU_TLV_SUCT), odu_tlv_value_f_(data, ODU_TLV_SSH),
                 odu_tlv_value_f_(data, ODU_TLV_OSP), odu_tlv_value_f_(data, ODU_TLV_DIS2));
      }

      notify_entities_(current_frame_.src, reg_key);
    }

    // Zone Controller (class 6, 0x60/0x61) replies — e.g. zone status (0302).
    // Passive monitoring only: when we emulate the ZC, dispatch routes its
    // traffic to handle_read/write_request_ and our own TX never echoes back
    // (auto-direction RS485 disables RX during TX), so this branch only fires
    // for real physical ZCs. Multi-ZC: capture each controller under its real
    // source address (0x60 serves zones 1-4, 0x61 serves zones 5-8) so the
    // per-zone cover/climate/sensor entities read the correct register.
    if (!zc_enabled() && (current_frame_.src >> 4) == CLASS_ZONE_CTRL) {
      uint8_t table = current_frame_.payload[1];
      uint8_t row = current_frame_.payload[2];
      uint16_t zc_key = (table << 8) | row;
      std::vector<uint8_t> zc_data(current_frame_.payload.begin() + 3,
                                    current_frame_.payload.end());
      uint8_t zc_src = current_frame_.src;  // 0x60 or 0x61
      store_register_(zc_src, zc_key, zc_data);
      ESP_LOGD("InfinitESP", "ZC %02X %04X reply captured (%u bytes)", zc_src, zc_key, zc_data.size());
      notify_entities_(zc_src, zc_key);
    }

    // Passive NIM monitoring (ZC-style class watch, zero transmission).
    // Only when NOT emulating: emulation routes tstat->NIM traffic to the
    // write handler and our own TX never echoes back, so this branch fires
    // only for a PHYSICAL NIM's replies (0104 identity, 0316 status incl.
    // defrost [14], 030D/030E diag), stored under the real class-8 address.
    if (!nim_enabled() && (current_frame_.src >> 4) == CLASS_NIM) {
      uint8_t table = current_frame_.payload[1];
      uint8_t row = current_frame_.payload[2];
      uint16_t nim_key = (table << 8) | row;
      std::vector<uint8_t> nim_data(current_frame_.payload.begin() + 3,
                                     current_frame_.payload.end());
      observe_nim_frame_(current_frame_.src, nim_key, nim_data);
    }
  }

  // Handle broadcast WRITE frames from thermostat (3B0E activity, 3B02 state/time, etc.)
  if (current_frame_.func == FUNC_WRITE && current_frame_.payload.size() >= 3) {
    uint8_t table = current_frame_.payload[1];
    uint8_t row = current_frame_.payload[2];
    uint16_t reg_key = (table << 8) | row;
    if (reg_key == REG_SAM_ACTIVITY) {
      ESP_LOGD("InfinitESP", "Activity notification from %02X", current_frame_.src);
      if (current_frame_.payload.size() > 3) {
        std::vector<uint8_t> data(current_frame_.payload.begin() + 3, current_frame_.payload.end());
        store_register_(current_frame_.src, reg_key, data);
        notify_entities_(current_frame_.src, reg_key);
      }
    }

    // Thermostat->IDU blower CFM command (0305, ~10 s cadence, write-only).
    // Distinguishes fan-only (nonzero) from off (0) while both share mode
    // nibble 5. 0305 and 0307 store differently BY DESIGN: 0305 is write-only
    // on every family observed so it takes the store; 0307's write goes to
    // dedicated hub members (idu_humid_call_) because on families whose IDU
    // serves 0307 replies the reply capture owns the store key and the two
    // capture paths would fight. Other tstat->IDU write rows (031D/0403/0409)
    // remain uncaptured — same reply-key conflict class, no consumer yet.
    if (is_idu_addr_(current_frame_.dst) && current_frame_.src == ADDR_THERMOSTAT &&
        reg_key == REG_IDU_AIRFLOW_CMD && current_frame_.payload.size() > 3 + 6) {
      std::vector<uint8_t> idu_data(current_frame_.payload.begin() + 3,
                                    current_frame_.payload.end());
      store_register_(current_frame_.dst, reg_key, idu_data);
      notify_entities_(current_frame_.dst, reg_key);
    }

    // Thermostat->IDU humidifier call (0307 byte 0, ~10 s standing cadence,
    // live-verified 2026-11-09..12 in both call states; issue #63). Dedicated
    // members, never the store (see the 0305 comment above). byte 0 = 01
    // calling, 00 idle; the call is gated by a 2-4 pt RH deadband on the
    // thermostat side. Works in passive mode: the branch is passive-side.
    if (is_idu_addr_(current_frame_.dst) && current_frame_.src == ADDR_THERMOSTAT &&
        reg_key == REG_IDU_HUMID && current_frame_.payload.size() > 3) {
      idu_humid_call_ = current_frame_.payload[3] != 0;
      idu_humid_call_ms_ = millis();
      notify_entities_(current_frame_.dst, reg_key);
    }

    // 0308 damper command from the thermostat to a physical ZC (0x60/0x61).
    // Emulated-ZC frames go to handle_write_request_ instead, so this only
    // fires for real hardware. 0308 is an 8-byte system-wide payload (see
    // zc_system_byte_for_zone_); store the full payload under the destination
    // controller's address.
    if (!zc_enabled() && (current_frame_.dst >> 4) == CLASS_ZONE_CTRL &&
        reg_key == REG_ZC_DAMPER_CMD) {
      if (current_frame_.payload.size() > 3) {
        std::vector<uint8_t> damper(current_frame_.payload.begin() + 3,
                                     current_frame_.payload.end());
        uint8_t zc_dst = current_frame_.dst;  // 0x60 or 0x61
        store_register_(zc_dst, REG_ZC_DAMPER_CMD, damper);
        ESP_LOGD("InfinitESP", "ZC %02X damper cmd (0308) captured (%u bytes)",
                 zc_dst, damper.size());
        notify_entities_(zc_dst, REG_ZC_DAMPER_CMD);
        notify_entities_(zc_dst, REG_ZC_ZONE_CONFIG);
      }
    }

    // Passive NIM monitoring, tstat->NIM WRITE side (0305 demand standing
    // ~10 s, 3404 heartbeat, 031C config): same class watch as the reply
    // branch, gated on NOT emulating. The physical NIM never ACKs writes,
    // so this snooping is pure observation — no reply handling exists.
    if (!nim_enabled() && (current_frame_.dst >> 4) == CLASS_NIM &&
        current_frame_.src == ADDR_THERMOSTAT && current_frame_.payload.size() > 3) {
      uint8_t nim_table = current_frame_.payload[1];
      uint8_t nim_row = current_frame_.payload[2];
      uint16_t nim_key = (nim_table << 8) | nim_row;
      std::vector<uint8_t> nim_data(current_frame_.payload.begin() + 3,
                                     current_frame_.payload.end());
      observe_nim_frame_(current_frame_.dst, nim_key, nim_data);
    }

    // Broadcast 3B02 state writes from thermostat (contains time, weekday, etc.)
    // Thermostat periodically broadcasts updated 3B02 data to all devices on the bus.
    // Since dst != our address, these land in handle_passive_frame_ instead of handle_reply_.
    // Mirror the data to SAM address so climate/sensor entities get current values.
    if (sam_enabled() && reg_key == REG_SAM_STATE && current_frame_.src == ADDR_THERMOSTAT) {
      if (current_frame_.payload.size() > 3) {
        std::vector<uint8_t> data(current_frame_.payload.begin() + 3, current_frame_.payload.end());
        ESP_LOGD("InfinitESP", "Broadcast 3B02 state update (%u bytes)", data.size());
        mirror_to_sam_(reg_key, data);
        notify_entities_(sam_address_, reg_key);
      }
    }

    // Capture thermostat→ODU writes. The ODU never replies to these (write-only
    // registers like 060b setpoint and 0605 commanded stage), so passive write
    // capture is the only source. Stored under dst (ODU address) so ODU sensors
    // match. Write rows (0x0605/060b/0610/0612/061a/061d/061e)
    // do not collide with reply rows (0x0602/0604/0608/060a/060e/061f/0625).
    // 3E02 is the exception: read/write (the tstat writes the commanded stage
    // AND polls the actual stage), so the reply is the authoritative source and
    // the write is NOT stored — on a single-stage 24ANB6 the write (02 = on) and
    // reply (04 = the one capacity) decode to different stages, and storing both
    // under the ODU key made odu_stage flap 1/2 every poll cycle (issue #47). On
    // agreeing-encoding units (24ANA1, #21) the skip changes nothing.
    // is_odu_addr_: exact node when odu_address pins one, else the class nibble
    // (a pinned ODU keeps second class-5 nodes like disc #232's 0x5F refrig
    // board out of the register store's ODU namespace).
    if (is_odu_addr_(current_frame_.dst) && current_frame_.src == ADDR_THERMOSTAT &&
        current_frame_.payload.size() > 3) {
      std::vector<uint8_t> odu_data(current_frame_.payload.begin() + 3, current_frame_.payload.end());
      if (reg_key == REG_ODU_3E_STAGE) {
        ESP_LOGD("InfinitESP", "ODU 3E02 write seen (stage cmd, not stored): %02X",
                 odu_data.empty() ? 0 : odu_data[0]);
      } else {
        store_register_(current_frame_.dst, reg_key, odu_data);
        if (reg_key == REG_ODU_CMD_STAGE && odu_data.size() >= 4)
          ESP_LOGD("InfinitESP", "ODU 0605 write: commanded_stage=%.1f", (double) odu_commanded_stage_(odu_data));
        notify_entities_(current_frame_.dst, reg_key);
      }
    }
  }
}

// --- Frame Transmission ---

uint16_t InfinitESPComponent::compute_crc_(const uint8_t *data, uint16_t len) const {
  return crc16(data, len, 0x0000, 0xA001);
}

// --- Shared frame transmission ---

void InfinitESPComponent::transmit_frame_(uint8_t dst, uint8_t dst_bus, uint8_t src, uint8_t src_bus, uint8_t func,
                                          const std::vector<uint8_t> &payload) {
  std::vector<uint8_t> frame;
  frame.reserve(FRAME_HEADER_SIZE + payload.size() + FRAME_CRC_SIZE);

  frame.push_back(dst);
  frame.push_back(dst_bus);
  frame.push_back(src);
  frame.push_back(src_bus);
  frame.push_back(payload.size());
  frame.push_back(0x00);  // pid
  frame.push_back(0x00);  // ext
  frame.push_back(func);
  frame.insert(frame.end(), payload.begin(), payload.end());

  uint16_t crc = compute_crc_(frame.data(), frame.size());
  frame.push_back(crc & 0xFF);
  frame.push_back((crc >> 8) & 0xFF);

  diag_tx_seq_++;
  diag_total_tx_bytes_ += frame.size();

  // Log TX frames to traffic capture
  if (payload.size() >= 3) {
    log_traffic_(src, dst, func, (payload[1] << 8) | payload[2], payload);
  }

  uint32_t flush_start = millis();
  diag_in_tx_ = true;
#ifdef USE_INFINITESP_FLOW_CONTROL_PIN
  if (flow_control_pin_ != nullptr)
    flow_control_pin_->digital_write(true);
#endif
  write_array(frame);
  flush();
#ifdef USE_INFINITESP_FLOW_CONTROL_PIN
  if (flow_control_pin_ != nullptr)
    flow_control_pin_->digital_write(false);
#endif
  diag_in_tx_ = false;
  // Wire-complete time, not call time: loop()'s 200ms own-TX busy window
  // should start when the frame hit the bus, not when transmit_frame_()
  // was entered (frame build + flush add a few ms; SLOW FLUSH warns when more).
  last_own_tx_ms_ = millis();
  uint32_t flush_ms = millis() - flush_start;
  if (flush_ms > diag_tx_flush_max_ms_)
    diag_tx_flush_max_ms_ = flush_ms;
  if (flush_ms > 5)
    ESP_LOGW("InfinitESP", "SLOW FLUSH: %" PRIu32 "ms for %zu bytes func=%02X to %02X",
             flush_ms, frame.size(), func, dst);
}

void InfinitESPComponent::send_frame_(uint8_t dst, uint8_t dst_bus, uint8_t func,
                                      const std::vector<uint8_t> &payload) {
  ESP_LOGV("InfinitESP", "TX#%u %02X->%02X func=%02X len=%d uart_avail=%d",
           diag_tx_seq_ + 1, sam_address_, dst, func, payload.size(), available());
  transmit_frame_(dst, dst_bus, sam_address_, 0x01, func, payload);
}

// A 3B03 write echoes the cached hold countdowns. The Touch appears to apply the
// named zone's echo floored to 15 minutes (a running 644 came back 630); zeros
// leave the countdown alone. Hold writes carry their own durations and go out unchanged.
static void zero_echoed_hold_durations_(std::vector<uint8_t> &payload) {
  static const size_t REG_AT = 3;  // register byte i is payload byte i + 3
  const size_t at = REG_AT + REG3B03_HOLD_DURATIONS;
  if (payload.size() < at + 16 || payload[1] != 0x3B || payload[2] != 0x03 ||
      (payload[REG_AT + REG3B03_CHANGE_FLAGS] & CHANGE_HOLD))
    return;
  std::fill_n(payload.begin() + at, 16, 0);  // 8 zones x uint16 BE
}

void InfinitESPComponent::send_write_frame_(uint8_t dst, uint8_t dst_bus,
                                             const std::vector<uint8_t> &payload, uint8_t requested_mode) {
  // Backstop (issue #38): a queued write transmits with sam_address_ as the
  // frame source and the loop() drain is not sam_enabled()-gated, so a
  // passive install (sam_address: 0) must refuse to queue one at all.
  // Domain setters guard themselves first; this catches any future setter
  // that forgets.
  if (!sam_enabled()) {
    ESP_LOGW("InfinitESP", "Dropping WRITE to %02X: SAM emulation disabled", dst);
    return;
  }
  // Queue-only: loop() transmits behind the bus-idle gate (see header). An
  // immediate send here collides with the thermostat's post-reply window
  // after a preceding frame; the 2026-09-10 capture shows a 3B02 mode write
  // lost exactly that way, twice (primary + its one retry).
  pending_retransmits_.push_back({dst, dst_bus, FUNC_WRITE, payload, millis(),
                                   (uint8_t) (WRITE_ATTEMPTS - 1), false, requested_mode});
  zero_echoed_hold_durations_(pending_retransmits_.back().payload);
}

void InfinitESPComponent::send_reply_(uint8_t dst, uint8_t dst_bus, uint8_t src, uint8_t src_bus,
                                      const std::vector<uint8_t> &payload) {
  ESP_LOGV("InfinitESP", "TX#%u REPLY %02X->%02X uart_avail=%d",
           diag_tx_seq_ + 1, src, dst, available());
  transmit_frame_(dst, dst_bus, src, src_bus, FUNC_REPLY, payload);
}

void InfinitESPComponent::send_exception_(uint8_t dst, uint8_t dst_bus, uint8_t src, uint8_t src_bus,
                                           uint8_t table, uint8_t row, uint8_t code) {
  std::vector<uint8_t> payload = {0x00, table, row, code};
  transmit_frame_(dst, dst_bus, src, src_bus, FUNC_EXCEPTION, payload);
}

// --- Frame Handlers ---

void InfinitESPComponent::handle_read_request_() {
  if (current_frame_.payload.size() < 3)
    return;

  uint8_t table = current_frame_.payload[1];
  uint8_t row = current_frame_.payload[2];
  uint16_t reg_key = (table << 8) | row;
  uint8_t dest = current_frame_.dst;  // who they're talking to (SAM, ZC, or NIM)
  bool is_zc = is_emu_zc_addr_(dest);
  bool is_nim = is_emu_nim_addr_(dest);

  // NIM 031C: the real NIM never answers reads of its config register — the
  // tstat's own read-back after writing 031C got silence in the 16 h #41
  // capture (0 replies), and it tolerates it. Stay silent too: no reply, no
  // exception (an exception is a different, stronger signal — the #41 SAM
  // story shows exceptions can make a tstat disown a device).
  if (is_nim && reg_key == REG_NIM_CONFIG) {
    ESP_LOGD("InfinitESP", "NIM READ %04X — staying silent (real-NIM behavior)", reg_key);
    return;
  }

  ESP_LOGD("InfinitESP", "%s READ %04X from %02X",
           is_nim ? "NIM" : (is_zc ? "ZC" : "SAM"), reg_key, current_frame_.src);

  const std::vector<uint8_t> *reg_data = get_register(dest, reg_key);
  if (reg_data != nullptr) {
    // Build reply payload: [0x00, table, row] + register data
    std::vector<uint8_t> reply_payload = {0x00, table, row};
    reply_payload.insert(reply_payload.end(), reg_data->begin(), reg_data->end());

    // Debug: log model/serial fields from 0104 to verify register data before TX
    if (reg_key == REG_DEVICE_INFO && reg_data->size() >= 96) {
      ESP_LOGI("InfinitESP", "%s 0104 model: %.*s", is_nim ? "NIM" : (is_zc ? "ZC" : "SAM"), 20, (const char *) &(*reg_data)[64]);
      ESP_LOGI("InfinitESP", "%s 0104 serial: %.*s", is_nim ? "NIM" : (is_zc ? "ZC" : "SAM"), 24, (const char *) &(*reg_data)[96]);
    }

    send_reply_(current_frame_.src, current_frame_.src_bus, dest, current_frame_.dst_bus, reply_payload);
  } else {
    ESP_LOGI("InfinitESP", "%s READ unknown register %04X — returning EXCEPTION",
             is_nim ? "NIM" : (is_zc ? "ZC" : "SAM"), reg_key);
    send_exception_(current_frame_.src, current_frame_.src_bus, dest, current_frame_.dst_bus, table, row, 0x04);
  }
}


void InfinitESPComponent::handle_write_request_() {
  if (current_frame_.payload.size() < 3)
    return;

  uint8_t table = current_frame_.payload[1];
  uint8_t row = current_frame_.payload[2];
  uint16_t reg_key = (table << 8) | row;
  uint8_t dest = current_frame_.dst;  // who they're writing to (SAM, ZC, or NIM)
  bool is_zc = is_emu_zc_addr_(dest);
  bool is_nim = is_emu_nim_addr_(dest);

  // NIM write handling. The real NIM never ACKs ANY write (0 register-matched
  // replies to 11,207 writes in the 16 h #41 capture — 0305, 3404, 031C, 030B
  // all silent; the tstat re-sends as standing commands). So unlike the ZC
  // branch below, every NIM write path ends in silence, never an ACK.
  if (is_nim) {
    ESP_LOGI("InfinitESP", "NIM WRITE %04X from %02X (%d bytes)",
             reg_key, current_frame_.src, (int) current_frame_.payload.size() - 3);

    if (current_frame_.payload.size() > 3 && reg_key != REG_DEVICE_INFO) {
      std::vector<uint8_t> data(current_frame_.payload.begin() + 3,
                                 current_frame_.payload.end());
      store_register_(dest, reg_key, data);

      if (reg_key == REG_NIM_DEMAND) {
        // 12 B standing command: [0] heat stage, [2] cool stage. Mirror into
        // 0316 and fire the on_heat_stage / on_cool_stage triggers.
        handle_nim_demand_write_(data);
      } else {
        notify_entities_(dest, reg_key);
      }
    }
    return;  // silence — real-NIM write behavior
  }

  // ZC-specific write handling
  if (is_zc) {
    ESP_LOGI("InfinitESP", "ZC WRITE %04X from %02X (%d bytes)",
             reg_key, current_frame_.src, current_frame_.payload.size() - 3);

    // 0308 damper command (8-byte system-wide; see zc_system_byte_for_zone_).
    // Store the full payload and mirror to 0319 for the thermostat's duct-eval.
    if (reg_key == REG_ZC_DAMPER_CMD) {
      if (current_frame_.payload.size() > 3) {
        std::vector<uint8_t> damper(current_frame_.payload.begin() + 3,
                                     current_frame_.payload.end());
        store_register_(dest, REG_ZC_DAMPER_CMD, damper);

        // Mirror damper positions to 0319 (no delay)
        mirror_damper_to_0319_(dest, damper);

        ESP_LOGD("InfinitESP", "ZC %02X damper cmd (0308) [%u bytes] -> 0319 mirrored",
                 dest, damper.size());

        notify_entities_(dest, REG_ZC_DAMPER_CMD);
        notify_entities_(dest, REG_ZC_ZONE_CONFIG);
      }
      // 1-byte ACK (matches real ZC behavior)
      send_reply_(current_frame_.src, current_frame_.src_bus, dest, current_frame_.dst_bus, {0x00});
      return;
    }

    // 3404: heartbeat — 1-byte ACK
    if (reg_key == REG_ZC_HEARTBEAT) {
      if (current_frame_.payload.size() > 3) {
        std::vector<uint8_t> data(current_frame_.payload.begin() + 3, current_frame_.payload.end());
        store_register_(dest, reg_key, data);
      }
      send_reply_(current_frame_.src, current_frame_.src_bus, dest, current_frame_.dst_bus, {0x00});
      notify_entities_(dest, reg_key);
      return;
    }

    // Other ZC writes: fall through to generic handling below
  } else {
    ESP_LOGD("InfinitESP", "WRITE to register %04X from %02X (%d bytes)", reg_key, current_frame_.src,
             current_frame_.payload.size() - 3);
  }

  // Generic write handling (SAM writes and unhandled ZC writes)
  if (current_frame_.payload.size() > 3) {
    std::vector<uint8_t> data(current_frame_.payload.begin() + 3, current_frame_.payload.end());
    // Protect device identity from being overwritten
    if (reg_key != REG_DEVICE_INFO) {
      store_register_(dest, reg_key, data);
    }
  }

  // Send ACK reply (echo the original payload back)
  send_reply_(current_frame_.src, current_frame_.src_bus, dest, current_frame_.dst_bus, current_frame_.payload);

  // Notify sub-platforms
  notify_entities_(dest, reg_key);
}

void InfinitESPComponent::handle_reply_() {
  if (current_frame_.payload.size() < 3)
    return;

  uint8_t table = current_frame_.payload[1];
  uint8_t row = current_frame_.payload[2];
  uint16_t reg_key = (table << 8) | row;

  ESP_LOGD("InfinitESP", "REPLY register %04X from %02X (%d bytes)", reg_key,
           current_frame_.src, current_frame_.payload.size() - 3);

  // Mark bus online before notifying so binary sensors read correct state
  bool was_offline = !bus_online_;
  bus_online_ = true;
  last_reply_time_ = millis();

  // Store under the source device's address and notify
  if (current_frame_.payload.size() > 3) {
    std::vector<uint8_t> data(current_frame_.payload.begin() + 3, current_frame_.payload.end());
    store_register_(current_frame_.src, reg_key, data);

    // Served vacation state (issue #33): the tstat answers READ 3B04 with
    // Active at [3] and the ADOPTED hours at [4..5]. This is the authority for
    // the vacation-hours number and the Vacation preset — external clears
    // (wall UI, other bus nodes) and the SYSTXCCITC01 day-floor (36 h cmd -> 24)
    // reconcile here on the next rotation. Layout/provenance: PROTOCOL
    // "3B04 vacation change-frames and readback" (live 2026-10-09).
    if (reg_key == REG_TSTAT_VACATION_STATE && current_frame_.src == ADDR_THERMOSTAT &&
        data.size() >= 6) {
      bool active = data[3] == 0x01;
      uint16_t hours = ((uint16_t) data[4] << 8) | (uint16_t) data[5];
      if (hours != vacation_hours_ || active != vacation_active_) {
        ESP_LOGI("InfinitESP", "Vacation served state: active=%u hours=%u (was %u/%u)",
                 active, hours, vacation_active_, vacation_hours_);
        vacation_hours_ = hours;
        vacation_active_ = active;
      }
      vacation_served_ms_ = millis();
      notify_entities_(current_frame_.src, REG_TSTAT_VACATION_STATE);
    }

    // First served 3D02 (issue #53): one-shot diagnostic logging the per-zone
    // flags bytes. 0x0101 vs 0x0104 (bit 2) is suspected to be the temp
    // source (panel vs remote sensor) — every serving rig grows the corpus
    // (PROTOCOL 3D02, issue #53 discussion).
    if (reg_key == REG_TSTAT_ZONETEMPS && !tstat_3d02_served_logged_ && data.size() >= 41) {
      tstat_3d02_served_logged_ = true;
      char flags_buf[8 * 5 + 1] = {};
      for (uint8_t z = 0; z < 8; z++) {
        size_t off = 1 + (size_t) z * 5;
        uint16_t fl = ((uint16_t) data[off] << 8) | data[off + 1];
        snprintf(flags_buf + z * 5, 6, "%04" PRIX16 " ", fl);
      }
      ESP_LOGI("InfinitESP", "3D02 zone temps served (1/16 F); zone flags: %s", flags_buf);
    }

    // Mirror state/zones/accessories registers to SAM's own address so READ
    // requests to the SAM serve current values instead of stale defaults.
    // 3B05 (#54): the tstat owns the accessory table; mirroring lets FILTRLVL?
    // and a tstat READ of our emulated SAM serve the fresh image.
    if (reg_key == REG_SAM_STATE || reg_key == REG_SAM_ZONES || reg_key == REG_SAM_ACCESSORIES) {
      mirror_to_sam_(reg_key, data);
      // Log time fields from 3B02 for debugging
      if (reg_key == REG_SAM_STATE && data.size() >= REG3B02_MINUTES + 2) {
        uint16_t minutes = ((uint16_t) data[REG3B02_MINUTES] << 8) | (uint16_t) data[REG3B02_MINUTES + 1];
        ESP_LOGD("InfinitESP", "3B02 reply: weekday=%u minutes=%u (%02u:%02u)",
                 data[REG3B02_WEEKDAY], minutes, minutes / 60, minutes % 60);
      }

      // Heuristic bus unit detection (AUTO mode only)
      // On every 3B02 update, check active zone temps.
      // If any active zone temp byte <= 50, bus is in °C.
      // No plausible HVAC zone is >50°C (122°F), so this is reliable.
      if (reg_key == REG_SAM_STATE && temperature_unit_ == TemperatureUnit::AUTO &&
          data.size() >= REG3B02_TEMPS + 8) {
        uint8_t active = data[REG3B02_ACTIVE_ZONES];
        bool prev = bus_celsius_detected_;
        for (uint8_t i = 0; i < 8; i++) {
          if (active & (1 << i)) {
            uint8_t temp = data[REG3B02_TEMPS + i];
            // 0xFF = no sensor / offline; 0x00 = unpopulated (common during
            // thermostat reboot before the tstat has filled active-zone slots).
            // Skip both — neither is a real reading. Treating 0 as real would
            // trip the <=50 -> °C branch and corrupt stale-sensor fallbacks
            // (which convert zone-1 ambient via bus_uses_celsius()).
            if (temp != 0xFF && temp != 0x00) {
              bus_celsius_detected_ = (temp <= 50);
              bus_unit_detected_ = true;
              break;
            }
          }
        }
        if (bus_unit_detected_ && bus_celsius_detected_ != prev) {
          ESP_LOGI("InfinitESP", "Bus unit detected: %s (heuristic)",
                   bus_celsius_detected_ ? "°C" : "°F");
        }
      }

      // Authoritative metric-units flag from the thermostat's 3B06 push.
      // The tstat pushes 3B06 to our emulated SAM (dst=0x92); reply stores it
      // under src (0x20). data[1]: 0=English/°F, 1=Metric/°C (verified 2026-06-26).
      // SAM-emulated path only — when not emulating we poll 3B05 instead.
      if (sam_enabled() && reg_key == REG_SAM_DEALER &&
          current_frame_.src == ADDR_THERMOSTAT &&
          temperature_unit_ == TemperatureUnit::AUTO) {
        handle_metric_units_reply_(current_frame_.src, reg_key, data);
      }
    }

    // Log parsed 0x4xxx register contents
    if (reg_key >= REG_TSTAT_COMFORT && reg_key <= REG_TSTAT_COMFORT + 7 && data.size() >= 35) {
      // Comfort profile: 5 activities x 7 bytes each (heat, cool, fan, 4x unknown).
      // One row per zone (400A = zone 1).
      uint8_t zone = reg_key - REG_TSTAT_COMFORT + 1;
      const char *names[] = {"home", "away", "sleep", "wake", "manual"};
      for (int i = 0; i < 5; i++) {
        uint8_t base = i * 7;
        uint8_t htsp = data[base + 0];
        uint8_t clsp = data[base + 1];
        uint8_t fan = data[base + 2];
        uint8_t rhtg = data[base + 3] >> 4;
        uint8_t rclg = data[base + 3] & 0x0F;
        // comfort_byte_to_celsius() returns Celsius regardless of the bus unit,
        // so the label is always °C (the value, not the bus setting, picks it).
        float ht_disp = comfort_byte_to_celsius(htsp);
        float cl_disp = comfort_byte_to_celsius(clsp);
        ESP_LOGI("InfinitESP", "COMFORT zone=%d %s: heat=%.1f\xc2\xb0" "C cool=%.1f\xc2\xb0" "C fan=%d rclg=%d rhtg=%d hum_vent=0x%02X unk=[%02X %02X]",
                 zone, names[i], ht_disp, cl_disp, fan, rclg, rhtg, data[base + 4], data[base + 5], data[base + 6]);
      }
    }

    if (reg_key == REG_TSTAT_VACATION && data.size() >= 7) {
      ESP_LOGI("InfinitESP", "VACATION: min_temp=%d max_temp=%d fan=%d (%s)", data[0], data[1], data[2],
               bus_uses_celsius() ? "°C" : "°F");
    }

    if (reg_key == REG_TSTAT_WIFI && data.size() >= 71) {
      std::string mac = extract_cstr(data, 4);
      std::string ssid = extract_cstr(data, 24);
      std::string password = extract_cstr(data, 70);
      std::string hostname = extract_cstr(data, 139);
      ESP_LOGI("InfinitESP", "WIFI: mac=%s ssid=%s hostname=%s", mac.c_str(), ssid.c_str(), hostname.c_str());
      cache_wifi_credentials_(ssid, password);
    }

    if (reg_key == REG_TSTAT_DEALER && data.size() >= 70) {
      std::string name = extract_cstr(data, 0);
      std::string brand = extract_cstr(data, 50);
      std::string url = extract_cstr(data, 70);
      ESP_LOGI("InfinitESP", "DEALER: name=%s brand=%s url=%s", name.c_str(), brand.c_str(), url.c_str());
    }

    notify_entities_(current_frame_.src, reg_key);
  }

  // If bus just came online, explicitly notify bus status sensors
  if (was_offline) {
    notify_entities_(0, 0);
  }
}

// --- Polling ---

void InfinitESPComponent::poll_thermostat_() {
  // Learn the OFF encoding before the first state poll. Use one normal
  // bus-idle slot, then leave refreshes and any retry to the slow rotation.
  uint16_t reg_key = REG_DEVICE_INFO;
  if (!initial_identity_poll_ || get_register(ADDR_THERMOSTAT, REG_DEVICE_INFO) ||
      poll_target_dropped_(ADDR_THERMOSTAT, REG_DEVICE_INFO)) {
    const auto &reg = POLL_REGS[poll_index_++ % POLL_REG_COUNT];
    reg_key = (reg[0] << 8) | reg[1];
  }
  initial_identity_poll_ = false;
  std::vector<uint8_t> payload = {0x00, (uint8_t) (reg_key >> 8), (uint8_t) reg_key};
  ESP_LOGI("InfinitESP", "POLL thermostat for %04X (pending=%zu)", reg_key, pending_polls_.size());

  // Register the pending poll before sending (so reply matching works)
  PendingPoll pp;
  pp.tx_seq = diag_tx_seq_ + 1;  // will be assigned in send_frame_
  pp.sent_ms = millis();
  pp.dest = ADDR_THERMOSTAT;
  pp.reg_key = reg_key;
  pending_polls_.push_back(pp);
  diag_reply_expected_++;

  send_frame_(ADDR_THERMOSTAT, 0x01, FUNC_READ, payload);

  // Update the tx_seq since send_frame_ just incremented it
  pending_polls_.back().tx_seq = diag_tx_seq_;
}

void InfinitESPComponent::poll_odu_slow_() {
  // Rotate over (ODU target, union register) pairs, skipping entries
  // blacklisted by a FUNC 0x15 refusal this session. Target list: exactly the
  // hub-pinned odu_address when configured, else every "observed" class-5
  // device. "Observed" = any stored register from that address; passive
  // snooping populates this within seconds of boot. The flat index is taken
  // modulo the recomputed pair count, so devices appearing mid-session are
  // picked up and vanished ones drop out. If every non-blacklisted slot is
  // skipped, the loop just advances the index with no TX (on a variable-speed
  // unit this settles to 0304-only, i.e. one frame per 31s).
  std::vector<uint8_t> odus;
  if (odu_address_ != 0) {
    // Hub-pinned ODU: poll exactly the configured node. A user assertion —
    // polled even before the node is observed, unlike the discovered path.
    odus.push_back(odu_address_);
  } else {
    for (const auto &akv : device_registers_) {
      if ((akv.first >> 4) == CLASS_OUTDOOR_UNIT && akv.first != sam_address_)
        odus.push_back(akv.first);
    }
  }
  if (odus.empty())
    return;  // no ODU observed yet; retry next cycle
  std::sort(odus.begin(), odus.end());
  size_t total = odus.size() * ODU_SLOW_POLL_REG_COUNT;
  for (size_t attempt = 0; attempt < total; attempt++) {
    size_t slot = odu_slow_poll_index_++ % total;
    uint8_t addr = odus[slot / ODU_SLOW_POLL_REG_COUNT];
    uint16_t reg = ODU_SLOW_POLL_REGS[slot % ODU_SLOW_POLL_REG_COUNT];
    if (poll_target_dropped_(addr, reg))
      continue;  // refused (FUNC 0x15) or unanswered (misses) earlier this session
    ESP_LOGI("InfinitESP", "SLOW POLL ODU %02X for %04X", addr, reg);
    PendingPoll pp;
    pp.sent_ms = millis();
    pp.dest = addr;
    pp.reg_key = reg;
    pending_polls_.push_back(pp);
    diag_reply_expected_++;
    std::vector<uint8_t> payload = {0x00, (uint8_t) (reg >> 8), (uint8_t) (reg & 0xFF)};
    send_frame_(addr, 0x01, FUNC_READ, payload);
    pending_polls_.back().tx_seq = diag_tx_seq_;
    return;
  }
}

void InfinitESPComponent::handle_exception_() {
  // FUNC 0x15 addressed to us: the device refuses the register. Match the
  // pending poll by dest + recency — the exception payload is a bare code
  // (observed 0x04 on a 24VNA9 across 3E01/3E02/3E08/0502) with no register
  // echo, so register-level matching is impossible. Unambiguous in practice:
  // only one poll per destination is outstanding (fast poll -> thermostat,
  // slow polls -> one target per cycle).
  // Refusal codes (PROTOCOL.md): 0x04 absent and 0x10 write-only are
  // permanent, so drop the pair. 0x0a = row exists but empty: the device is
  // alive, so reset misses and keep polling (the row can gain data).
  // Counted as an answered poll (diag_reply_received_) so STATS keeps the
  // invariant expected = received + timeout; no POLL TIMEOUT warn fires and
  // reply_timeout stays clean, because the pending is erased here.
  diag_reply_received_++;
  uint8_t code = current_frame_.payload.size() >= 4 ? current_frame_.payload[3] : 0x04;
  for (auto it = pending_polls_.rbegin(); it != pending_polls_.rend(); ++it) {
    if (it->dest == current_frame_.src) {
      auto fwd = std::prev(it.base());
      uint16_t rk = fwd->reg_key;
      pending_polls_.erase(fwd);
      if (slow_poll_owns_(current_frame_.src, rk)) {
        if (code == 0x0A) {
          reset_poll_misses_(current_frame_.src, rk);
        } else {
          char why[48];
          snprintf(why, sizeof(why), "FUNC 0x15 code %02X", code);
          drop_poll_target_(current_frame_.src, rk, why);
        }
      }
      return;
    }
  }
  ESP_LOGD("InfinitESP", "Unmatched FUNC 0x15 from %02X (pending=%zu)",
           current_frame_.src, pending_polls_.size());
}

void InfinitESPComponent::handle_discovery_exception_() {
  // The payload's table/row is not a reliable echo (PROTOCOL.md) and probes
  // carry no pending_polls_ entry, so match by recency: at most one probe per
  // cycle makes the most recent outstanding probe from this source the
  // refused one.
  std::pair<uint8_t, uint8_t> best{0, 0};
  uint32_t best_ts = 0;
  bool found = false;
  for (const auto &kv : discovery_query_ms_) {
    if (kv.first.first != current_frame_.src)
      continue;
    if (table_names_.count(kv.first) || no_tabledef_.count(kv.first))
      continue;
    if (kv.second > best_ts) {
      best_ts = kv.second;
      best = kv.first;
      found = true;
    }
  }
  if (found && no_tabledef_.insert(best).second) {
    ESP_LOGI("InfinitESP", "DISCOVERY %02X table %02X refused (FUNC 0x15) - skipping name",
             best.first, best.second);
  }
}

void InfinitESPComponent::poll_discovery_() {
  // Probe one observed (device, table) for its 0xNN01 table definition, sent
  // from ADDR_FAKESAM (0x93). Picks the queryable pair missing a cached name
  // with the oldest last-query time (so a dropped reply is retried on the next
  // full sweep rather than never). Skips our own emulated addresses.
  //
  // No-reply backoff: re-selecting a pair whose last probe aged out past
  // POLL_REPLY_TIMEOUT_MS counts one miss; at DISCOVERY_MISS_LIMIT the pair
  // is retired for the session. Without it a phantom address is probed
  // forever (slot 0x50, seen in one captured write, drew 11,821 probes in
  // 11.5 h).
  uint32_t now_ms = millis();
  std::pair<uint8_t, uint8_t> best{0, 0};
  bool found = false;
  uint32_t best_ts = UINT32_MAX;
  for (const auto &akv : device_registers_) {
    uint8_t addr = akv.first;
    if (addr == sam_address_ || is_emu_zc_addr_(addr) || is_emu_nim_addr_(addr) || addr == ADDR_FAKESAM)
      continue;  // our own emulated roles, or the phantom itself
    if ((addr >> 4) == CLASS_NIM)
      continue;  // NEVER probe class-8: passive NIM monitoring must not
                 // transmit (a phantom 0x93 READ at the NIM would both break
                 // the zero-TX monitor guarantee and could confuse a tstat
                 // mid-conversation). Registers still land via snooping.
    for (const auto &rkv : akv.second) {
      uint8_t table = rkv.first >> 8;
      if (table == 0)
        continue;  // reg keys are (table<<8|row); table 0 is invalid
      auto key = std::make_pair(addr, table);
      if (table_names_.count(key))
        continue;  // already learned
      if (no_tabledef_.count(key))
        continue;  // probed once; row 01 is not a tabledef (or refused, 0x15)
      if (discovery_backoff_.count(key))
        continue;  // unanswered DISCOVERY_MISS_LIMIT times this session
      auto it = discovery_query_ms_.find(key);
      uint32_t ts = (it == discovery_query_ms_.end()) ? 0 : it->second;
      if (it != discovery_query_ms_.end() && now_ms - it->second < POLL_REPLY_TIMEOUT_MS)
        continue;  // probe still in flight; reply may yet arrive
      if (ts < best_ts) {
        best_ts = ts;
        best = key;
        found = true;
      }
    }
  }
  if (!found)
    return;
  if (discovery_query_ms_.count(best)) {
    uint8_t misses = ++discovery_misses_[best];
    if (misses >= DISCOVERY_MISS_LIMIT) {
      discovery_backoff_.insert(best);
      diag_poll_dropped_++;
      ESP_LOGI("InfinitESP", "DISCOVERY %02X table %02X: no reply x%u - backed off for this session",
               best.first, best.second, misses);
      return;
    }
  }
  std::vector<uint8_t> payload = {0x00, best.second, TABLEDEF_ROW};
  transmit_frame_(best.first, 0x01, ADDR_FAKESAM, 0x01, FUNC_READ, payload);
  discovery_query_ms_[best] = millis();
  ESP_LOGD("InfinitESP", "DISCOVERY probe %02X for table %02X%02X (as %02X)",
           best.first, best.second, TABLEDEF_ROW, ADDR_FAKESAM);
}

void InfinitESPComponent::handle_discovery_reply_() {
  // Reply to a FakeSAM (0x93) probe. Two probe types are routed here:
  //  (1) 0xNN01 tabledef probes (poll_discovery_) — parse + cache the table name.
  //  (2) 3B05 metric-units poll (poll_metric_units_, sam-not-emulated only) —
  //      read data[1] (0=English/°F, 1=Metric/°C) as the authoritative unit flag.
  if (current_frame_.payload.size() < 3)
    return;
  uint8_t table = current_frame_.payload[1];
  uint8_t row = current_frame_.payload[2];
  uint16_t reg_key = (table << 8) | row;
  if (current_frame_.payload.size() <= 3)
    return;
  std::vector<uint8_t> data(current_frame_.payload.begin() + 3, current_frame_.payload.end());
  store_register_(current_frame_.src, reg_key, data);

  // Any reply is proof of life: clear the pair's misses, even if it yields
  // no name below.
  discovery_misses_.erase({current_frame_.src, table});

  // 3B05 (accessories, #54): the tstat owns this table. In a 0x93
  // (fake-SAM) config the slow-poll reply arrives HERE (dst == our own
  // address == ADDR_FAKESAM), so mirror it for FILTRLVL?/serving just like
  // handle_reply_ does; the pure-passive metric poll (sam_address_ 0) skips
  // the mirror. Notify in both cases so the accessory-level sensors publish
  // from the 0x20-keyed store in every mode. Not a tabledef — stop here.
  if (reg_key == REG_SAM_ACCESSORIES) {
    if (sam_enabled() && current_frame_.dst == sam_address_)
      mirror_to_sam_(reg_key, data);
    if (temperature_unit_ == TemperatureUnit::AUTO)
      handle_metric_units_reply_(current_frame_.src, reg_key, data);
    notify_entities_(current_frame_.src, reg_key);
    return;
  }

  // Name lives at [2..9] of the tabledef register (row 0x01), NUL/space padded. Trim
  // trailing padding; a NUL inside the field ends the name at emit time (c_str()).
  // Printable check: a table whose 0xNN01 probe returns non-printable bytes has
  // no self-describing row (table 3E serves live register data there on the
  // 2-stage/two-capacity family — probes returned temperature bytes that decoded
  // to garbage names in two user REPORTs). Store no name and remember the pair
  // so the discovery poller stops retrying it.
  if (row == TABLEDEF_ROW && data.size() >= 10) {
    std::string name(data.begin() + 2, data.begin() + 10);
    while (!name.empty() && (name.back() == '\0' || name.back() == ' '))
      name.pop_back();
    bool printable = !name.empty();
    for (char c : name) {
      if ((uint8_t) c < 0x20 || (uint8_t) c > 0x7E) {
        printable = false;
        break;
      }
    }
    if (!printable) {
      no_tabledef_.insert({current_frame_.src, table});
      ESP_LOGI("InfinitESP", "DISCOVERY: %02X table %02X row 01 is not a tabledef - skipping name",
               current_frame_.src, table);
      return;
    }
    table_names_[{current_frame_.src, table}] = name;
    ESP_LOGI("InfinitESP", "DISCOVERY: %02X table %02X = '%s' (alloc=%u, rows=%u)",
             current_frame_.src, table, name.c_str(),
             data.size() >= 12 ? (unsigned) ((data[10] << 8) | data[11]) : 0,
             data.size() >= 13 ? (unsigned) data[12] : 0);
  }
}

void InfinitESPComponent::handle_metric_units_reply_(uint8_t device_addr, uint16_t reg_key,
                                                       const std::vector<uint8_t> &data) {
  // Authoritative F/C flag from 3B05 (sam not emulated, polled) or 3B06
  // (sam emulated, thermostat push). data[1]: 0=English/°F, 1=Metric/°C.
  // Verified live 2026-06-26 across 3 unit transitions on an Infinity Touch.
  if (data.size() < 2)
    return;
  bool metric = (data[1] != 0x00);
  bool first_read = !metric_units_known_;
  if (first_read || metric != metric_units_) {
    metric_units_ = metric;
    metric_units_known_ = true;
    ESP_LOGI("InfinitESP", "Metric units %s: %s (from %04X data[1]=0x%02X)",
             first_read ? "detected" : "updated",
             metric ? "°C" : "°F", reg_key, data[1]);
  }
}

void InfinitESPComponent::poll_metric_units_() {
  // When NOT emulating the SAM, the thermostat doesn't push 3B06 to us, so poll
  // its 3B05 (accessories — intrinsic config, independent of SAM presence) as
  // FakeSAM (0x93). Reply routes to handle_discovery_reply_ → handle_metric_units_reply_.
  // Polled on startup and when the cached value is stale (>5 min).
  std::vector<uint8_t> payload = {0x00, 0x3B, 0x05};
  transmit_frame_(ADDR_THERMOSTAT, 0x01, ADDR_FAKESAM, 0x01, FUNC_READ, payload);
  ESP_LOGD("InfinitESP", "Polling thermostat 3B05 for metric-units (as %02X)", ADDR_FAKESAM);
}

// --- Register Management ---

void InfinitESPComponent::store_register_(uint8_t addr, uint16_t key, const std::vector<uint8_t> &data) {
  device_registers_[addr][key] = data;
  register_last_ms_[addr][key] = millis();
}

void InfinitESPComponent::notify_entities_(uint8_t device_addr, uint16_t register_key) {
  uint8_t src_class = device_addr >> 4;
  for (auto *entity : entities_) {
    // An exact pin (per-entity device_address or the hub idu_address/
    // odu_address override) takes precedence over the class gate: pinned
    // entities follow their node even off the assumed class (0x3E furnace).
    uint8_t pin = entity->get_device_address();
    if (pin != 0) {
      if (device_addr != pin)
        continue;
    } else {
      uint8_t dc = entity->get_bus_class();
      if (dc != 0 && src_class != 0 && dc != src_class)
        continue;
    }
    entity->on_register_update(device_addr, register_key);
  }
}

void InfinitESPComponent::notify_entities_dropped_(uint8_t device_addr, uint16_t register_key) {
  uint8_t src_class = device_addr >> 4;
  for (auto *entity : entities_) {
    uint8_t pin = entity->get_device_address();
    if (pin != 0) {
      if (device_addr != pin)
        continue;
    } else {
      uint8_t dc = entity->get_bus_class();
      if (dc != 0 && src_class != 0 && dc != src_class)
        continue;
    }
    entity->on_register_dropped(device_addr, register_key);
  }
}

bool InfinitESPComponent::slow_poll_owns_(uint8_t dest, uint16_t reg) const {
  if (dest == ADDR_THERMOSTAT) {
    if (reg >= COMFORT_ROW_FIRST && reg <= COMFORT_ROW_LAST)
      return true;
    for (uint8_t i = 0; i < SLOW_POLL_REG_COUNT; i++)
      if (((uint16_t) (SLOW_POLL_REGS[i][0] << 8) | SLOW_POLL_REGS[i][1]) == reg)
        return true;
    return false;
  }
  if ((dest >> 4) == CLASS_OUTDOOR_UNIT) {
    for (uint8_t i = 0; i < ODU_SLOW_POLL_REG_COUNT; i++)
      if (ODU_SLOW_POLL_REGS[i] == reg)
        return true;
  }
  return false;
}

bool InfinitESPComponent::poll_target_dropped_(uint8_t dest, uint16_t reg) const {
  auto it = poll_backoff_.find({dest, reg});
  return it != poll_backoff_.end() && it->second.dropped;
}

void InfinitESPComponent::record_poll_miss_(uint8_t dest, uint16_t reg) {
  if (!slow_poll_owns_(dest, reg))
    return;
  auto &bo = poll_backoff_[{dest, reg}];
  if (bo.dropped)
    return;
  if (++bo.misses < SLOW_POLL_MISS_LIMIT)
    return;
  char why[32];
  snprintf(why, sizeof(why), "no reply x%u", (unsigned) bo.misses);
  drop_poll_target_(dest, reg, why);
}

void InfinitESPComponent::reset_poll_misses_(uint8_t dest, uint16_t reg) {
  auto it = poll_backoff_.find({dest, reg});
  if (it != poll_backoff_.end())
    it->second.misses = 0;
}

void InfinitESPComponent::drop_poll_target_(uint8_t dest, uint16_t reg, const char *why) {
  auto &bo = poll_backoff_[{dest, reg}];
  if (bo.dropped)
    return;
  bo.dropped = true;
  bo.misses = 0;
  diag_poll_dropped_++;
  ESP_LOGI("InfinitESP", "SLOW POLL %02X register %04X dropped for this session (%s)",
           dest, reg, why);
  notify_entities_dropped_(dest, reg);
}

const std::vector<uint8_t> *InfinitESPComponent::get_register(uint8_t addr, uint16_t key) const {
  auto dev_it = device_registers_.find(addr);
  if (dev_it == device_registers_.end())
    return nullptr;
  auto reg_it = dev_it->second.find(key);
  if (reg_it != dev_it->second.end())
    return &reg_it->second;
  return nullptr;
}

bool InfinitESPComponent::register_fresh_(uint8_t addr, uint16_t key, uint32_t max_age_ms) const {
  auto dev_it = register_last_ms_.find(addr);
  if (dev_it == register_last_ms_.end())
    return false;
  auto reg_it = dev_it->second.find(key);
  if (reg_it == dev_it->second.end())
    return false;
  return (uint32_t) (millis() - reg_it->second) <= max_age_ms;
}

const std::vector<uint8_t> *InfinitESPComponent::freshest_register_(
    std::initializer_list<RegisterSource> sources) const {
  for (const auto &s : sources) {
    auto *data = get_register(s.addr, s.key);
    if (data && !data->empty() && register_fresh_(s.addr, s.key, s.max_age_ms))
      return data;
  }
  return nullptr;
}

float InfinitESPComponent::odu_outdoor_temp_c_() const {
  // Candidate ODU nodes: the exact pin when set, else every class-5 address
  // observed on the bus (single-ODU assumption shared with the rest of the
  // codebase). Non-ODU class-5 neighbors are skipped naturally: they never
  // store the temp registers this helper probes for.
  for (const auto &dev : device_registers_) {
    uint8_t addr = dev.first;
    if (odu_address_ != 0 ? addr != odu_address_ : !is_odu_addr_(addr))
      continue;
    // Two-capacity family: 3E01 slot 0 (/16 °F; 0x03FF no-sensor sentinel
    // rejected inside odu_3e_meas_f_).
    auto *temps_3e = get_register(addr, REG_ODU_3E_TEMPS);
    if (temps_3e && register_fresh_(addr, REG_ODU_3E_TEMPS, ODU_FINE_FRESHNESS_MS)) {
      float f = odu_3e_meas_f_(*temps_3e, 0);
      if (!std::isnan(f))
        return (f - 32.0f) * (5.0f / 9.0f);
    }
    // Variable-speed family: 0302 typed TLV, scan by type ODU_TLV_OAT
    // (/16 °F). odu_tlv_populated_ guards the all-zero unpopulated register.
    auto *temps_03 = get_register(addr, REG_ODU_STATUS1);
    if (temps_03 && odu_tlv_populated_(*temps_03) &&
        register_fresh_(addr, REG_ODU_STATUS1, ODU_FINE_FRESHNESS_MS)) {
      float f = odu_tlv_value_f_(*temps_03, ODU_TLV_OAT);
      if (!std::isnan(f))
        return (f - 32.0f) * (5.0f / 9.0f);
    }
  }
  return NAN;
}

float InfinitESPComponent::tstat_zone_temp_c_(uint8_t zone) const {
  if (zone < 1 || zone > 8)
    return NAN;
  auto *data = get_register(ADDR_THERMOSTAT, REG_TSTAT_ZONETEMPS);
  if (!data || data->size() < 41)
    return NAN;
  if (!register_fresh_(ADDR_THERMOSTAT, REG_TSTAT_ZONETEMPS, TSTAT_3D02_FRESHNESS_MS))
    return NAN;
  size_t off = 1 + (size_t) (zone - 1) * 5;  // [0]=0xA5 flag byte, then 8 x 5 B entries
  uint16_t flags = ((uint16_t) (*data)[off] << 8) | (*data)[off + 1];
  uint16_t raw_u = ((uint16_t) (*data)[off + 2] << 8) | (*data)[off + 3];
  if (flags == 0x0000 || raw_u == 0x0000)
    return NAN;  // zone not installed / unpopulated entry
  // Signed /16 F word: the plausibility band below now admits legitimate
  // sub-0 F readings instead of failing them as unsigned garbage (which the
  // band turned into NAN by accident; issue #62 audit).
  float f = (float) (int16_t) raw_u / 16.0f;
  if (f < ZC_THERMISTOR_MIN_F || f > ZC_THERMISTOR_MAX_F)
    return NAN;  // outside the -40..250 °F plausibility band
  return (f - 32.0f) * (5.0f / 9.0f);
}

bool InfinitESPComponent::idu_blower_commanded_() const {
  // The 0305 capture stores under the real IDU address (0x40 here, 0x3E on
  // some installs); scan the store for the class-scoped device that has it.
  for (const auto &dev : device_registers_) {
    if (!is_idu_addr_(dev.first))
      continue;
    auto it = dev.second.find(REG_IDU_AIRFLOW_CMD);
    if (it == dev.second.end() || it->second.size() < 6)
      continue;
    return (((uint16_t) it->second[4] << 8) | it->second[5]) != 0;
  }
  return false;
}

const std::vector<uint8_t> *InfinitESPComponent::get_idu_register(uint16_t key) const {
  for (const auto &dev : device_registers_) {
    if (!is_idu_addr_(dev.first))
      continue;
    auto it = dev.second.find(key);
    if (it != dev.second.end())
      return &it->second;
  }
  return nullptr;
}

int8_t InfinitESPComponent::equipment_direction_since_(uint32_t not_before_ms, uint32_t max_age_ms) const {
  for (const auto &dev : device_registers_) {
    if (!is_idu_addr_(dev.first))
      continue;
    auto it = dev.second.find(REG_IDU_CONFIG);
    if (it == dev.second.end() || it->second.empty())
      continue;
    auto last_it = register_last_ms_.find(dev.first);
    if (last_it == register_last_ms_.end())
      continue;
    auto ts_it = last_it->second.find(REG_IDU_CONFIG);
    if (ts_it == last_it->second.end())
      continue;
    const uint32_t sample_ms = ts_it->second;
    // Elapsed-time subtraction: rollover-safe.
    if ((uint32_t) (millis() - sample_ms) > max_age_ms)
      continue;
    if (not_before_ms != 0 && (int32_t) (sample_ms - not_before_ms) < 0)
      continue;
    if (idu_electric_heat_(it->second))
      return 1;
    if (idu_cooling_(it->second))
      return 2;
    return -1;
  }
  return -1;
}

bool InfinitESPComponent::idu_humidifier_call(bool &fresh) const {
  // Freshest of two sources. The captured write (dedicated members) exists on
  // every family — the tstat writes 0307 at a ~10 s standing cadence in all
  // observed states. The stored reply exists only on families whose IDU
  // serves 0307 (the Heil/ICP class); the passive reply capture owns the
  // store key there, so the write members and the reply never collide.
  bool write_ok = idu_humid_write_fresh_();
  // Reply candidate: the IDU register under the pin or any observed IDU.
  uint32_t reply_age = UINT32_MAX;
  bool reply_call = false;
  for (const auto &dev : device_registers_) {
    if (!is_idu_addr_(dev.first))
      continue;
    auto it = dev.second.find(REG_IDU_HUMID);
    if (it != dev.second.end() && !it->second.empty() &&
        register_fresh_(dev.first, REG_IDU_HUMID, IDU_HUMID_STALE_MS)) {
      reply_call = it->second[0] != 0;
      auto last_it = register_last_ms_.find(dev.first);
      if (last_it != register_last_ms_.end()) {
        auto ts_it = last_it->second.find(REG_IDU_HUMID);
        if (ts_it != last_it->second.end())
          reply_age = millis() - ts_it->second;
      }
      break;
    }
  }
  bool write_ok_now = write_ok;
  uint32_t write_age = idu_humid_call_ms_ != 0 ? millis() - idu_humid_call_ms_ : UINT32_MAX;
  fresh = write_ok_now || reply_age != UINT32_MAX;
  if (!fresh)
    return idu_humid_call_;  // stale: caller keeps the last published state
  // Freshest source wins; write beats reply on a tie (the write is the
  // command, the reply is its echo — on disagreement the command is newer
  // bus intent).
  if (!write_ok_now)
    return reply_call;
  if (reply_age == UINT32_MAX || write_age <= reply_age)
    return idu_humid_call_;
  return reply_call;
}

const std::vector<uint8_t> *InfinitESPComponent::get_odu_register(uint16_t key) const {
  for (const auto &dev : device_registers_) {
    if (!is_odu_addr_(dev.first))
      continue;
    auto it = dev.second.find(key);
    if (it != dev.second.end())
      return &it->second;
  }
  return nullptr;
}

uint8_t InfinitESPComponent::get_zone_active_mask() const {
  auto *state = get_register(sam_address_, REG_SAM_STATE);
  if (state && state->size() > REG3B02_ACTIVE_ZONES)
    return state->at(REG3B02_ACTIVE_ZONES);
  return 0;
}

void InfinitESPComponent::queue_hold_set(uint8_t zone, uint16_t minutes, uint32_t debounce_ms, const char *source) {
  if (zone < 1 || zone > 8)
    return;
  pending_hold_sets_[zone - 1].minutes = minutes;
  pending_hold_sets_[zone - 1].until_ms = millis() + debounce_ms;
  pending_hold_sets_[zone - 1].active = true;
  strncpy(pending_hold_sets_[zone - 1].source, source ? source : "?",
          sizeof(pending_hold_sets_[zone - 1].source) - 1);
  pending_hold_sets_[zone - 1].source[sizeof(pending_hold_sets_[zone - 1].source) - 1] = '\0';
}

uint16_t InfinitESPComponent::get_zone_hold_duration(uint8_t zone) const {
  auto *data = get_register(sam_address_, REG_SAM_ZONES);
  uint8_t idx = zone - 1;
  if (!data || data->size() < REG3B03_HOLD_DURATIONS + idx * 2 + 2)
    return 0;
  bool is_holding = (data->at(REG3B03_ZONES_HOLDING) & (1 << idx)) != 0;
  bool timed = data->size() > REG3B03_TIMED_HOLDS &&
               (data->at(REG3B03_TIMED_HOLDS) & (1 << idx)) != 0;
  uint16_t dur = ((uint16_t) data->at(REG3B03_HOLD_DURATIONS + idx * 2) << 8) |
                 data->at(REG3B03_HOLD_DURATIONS + idx * 2 + 1);
  // Hold vocabulary on the wire (verified 2026-08-27, issue #25 capture):
  // zones_holding (byte 11) is the PERMANENT-hold bitmask only; a wall-set
  // timed hold never sets its bit. A timed hold is zones_holding bit clear +
  // hold_duration > 0, with REG3B03_TIMED_HOLDS (byte 37) carrying the
  // corroborating per-zone timer bitmask. Timer-bit set with a zeroed
  // duration covers the torn final poll before expiry lands.
  if (is_holding && dur <= 1)
    return HOLD_PERMANENT;
  if (timed && dur == 0)
    return 1;
  return dur;
}

std::string InfinitESPComponent::format_hold_end(uint16_t hold_minutes) const {
  auto *state = get_register(sam_address_, REG_SAM_STATE);
  if (!state || state->size() < REG3B02_MINUTES + 2)
    return "";  // bus clock not available yet
  uint16_t now_min = ((uint16_t) state->at(REG3B02_MINUTES) << 8) |
                     state->at(REG3B02_MINUTES + 1);
  uint16_t end_min = now_min + hold_minutes;
  // The bus carries the hold as minutes-remaining (SAM 3B03) and the clock
  // separately (SAM 3B02). They are sampled at different instants. Right after
  // a minute rollover the remaining timer has decremented but the clock has
  // not, so the sum reads one minute low for a few seconds and the "Hold
  // until" time flaps once a minute.
  //
  // The thermostat pins timed-hold end times to quarter-hour boundaries, so
  // snapping the sum to the nearest 15 min recovers the true value. The skew
  // is ±1 min; the snap tolerates ±7. 1440 is a multiple of 15, so the
  // same-day wrap is preserved.
  end_min = ((end_min + 7) / 15) * 15;
  end_min %= 1440;
  uint8_t hr24 = end_min / 60;
  uint8_t mn = end_min % 60;
  uint8_t hr12 = hr24 % 12;
  if (hr12 == 0) hr12 = 12;
  char buf[16];
  snprintf(buf, sizeof(buf), "%02d:%02d %s", hr12, mn, hr24 < 12 ? "AM" : "PM");
  return std::string(buf);
}

void InfinitESPComponent::mirror_to_sam_(uint16_t reg_key, const std::vector<uint8_t> &data) {
  store_register_(sam_address_, reg_key, data);
  if (reg_key == REG_SAM_STATE || reg_key == REG_SAM_ZONES)
    sam_state_received_ = true;
}

void InfinitESPComponent::mirror_damper_to_0319_(uint8_t addr, const std::vector<uint8_t> &damper) {
  // 0308 carries the 8-byte system-wide damper payload; 0319 is per-controller
  // state feedback. Used only by the emulated-ZC write path (the physical-ZC
  // capture stores real 0319 replies directly). The PRIMARY mirrors its four
  // zones into 0319 bytes 0-3 (bytes 4-7 unused = 0xFF). The SECONDARY returns
  // all-FF on 0319 (proven from a two-controller wire capture, issue #9: 0x61
  // returns FF FF FF FF on every 0319 poll — its 0319 is unpopulated), so emulate
  // that exactly rather than inventing a per-controller model.
  if (zc_enabled() && addr == (uint8_t)(zc_address_ + 1) && zc_secondary_enabled_()) {
    std::vector<uint8_t> state_0319(8, 0xFF);
    store_register_(addr, REG_ZC_ZONE_CONFIG, state_0319);
    return;
  }
  std::vector<uint8_t> state_0319(8);
  for (uint8_t i = 0; i < 4 && i < damper.size(); i++)
    state_0319[i] = damper[i];
  for (uint8_t i = 4; i < 8; i++)
    state_0319[i] = 0xFF;
  store_register_(addr, REG_ZC_ZONE_CONFIG, state_0319);
}

void InfinitESPComponent::poll_register(uint8_t table, uint8_t row) {
  uint16_t reg_key = (table << 8) | row;
  ESP_LOGI("InfinitESP", "Manual poll: register %02X%02X", table, row);

  PendingPoll pp;
  pp.sent_ms = millis();
  pp.dest = ADDR_THERMOSTAT;
  pp.reg_key = reg_key;
  pending_polls_.push_back(pp);
  diag_reply_expected_++;

  std::vector<uint8_t> payload = {0x00, table, row};
  send_frame_(ADDR_THERMOSTAT, 0x01, FUNC_READ, payload);
  pending_polls_.back().tx_seq = diag_tx_seq_;
}

// --- Diagnostic workbench (sam_ascii SCAN? / REG? / REG!) ---

// Defined below (privacy redaction helpers); forward-declared for the
// diagnostic engine, which sits early in the file.
static bool register_is_dropped_(uint16_t reg);
static void redact_serial_regions_(uint16_t reg, uint8_t *data, size_t len);

bool InfinitESPComponent::diag_scan_addr_allowed_(uint8_t addr) const {
  // Same skip rules as poll_discovery_: never probe our own emulated seats
  // or class-8 (NIM) - passive NIM monitoring is zero-TX and a phantom 0x93
  // READ at the NIM would break that guarantee. The install-discovery
  // address and table 0 never apply either.
  if (addr == sam_address_ || is_emu_zc_addr_(addr) || is_emu_nim_addr_(addr) ||
      addr == ADDR_FAKESAM || addr == ADDR_DISCOVERY || addr == 0x00)
    return false;
  if ((addr >> 4) == CLASS_NIM)
    return false;
  return true;
}

bool InfinitESPComponent::diag_scan_start_all() {
  if (diag_scan_active())
    return false;
  diag_scan_.devices.clear();
  for (const auto &akv : device_registers_) {
    if (diag_scan_addr_allowed_(akv.first))
      diag_scan_.devices.push_back(akv.first);
  }
  if (diag_scan_.devices.empty())
    return false;
  diag_scan_.active = true;
  diag_scan_.dev_idx = 0;
  diag_scan_.next_table = 1;  // table 0 is not a valid table number
  diag_scan_.device_started = false;
  diag_scan_.outstanding = false;
  diag_scan_.events.clear();
  ESP_LOGI("InfinitESP", "DIAG SCAN ALL: %zu devices", diag_scan_.devices.size());
  return true;
}

bool InfinitESPComponent::diag_scan_start(uint8_t addr) {
  if (diag_scan_active() || !diag_scan_addr_allowed_(addr))
    return false;
  diag_scan_.devices.assign(1, addr);
  diag_scan_.active = true;
  diag_scan_.dev_idx = 0;
  diag_scan_.next_table = 1;  // table 0 is not a valid table number
  diag_scan_.device_started = false;
  diag_scan_.outstanding = false;
  diag_scan_.events.clear();
  ESP_LOGI("InfinitESP", "DIAG SCAN %02X", addr);
  return true;
}

void InfinitESPComponent::diag_scan_abort() {
  if (!diag_scan_active())
    return;
  if (diag_scan_.device_started)
    diag_scan_finish_device_(false);
  DiagScanEvent ev{};
  ev.type = DiagScanEvent::SCAN_DONE;
  ev.aborted = true;
  ev.devices = diag_scan_.devices.size();
  diag_scan_.events.push_back(ev);
  while (diag_scan_.events.size() > DIAG_EVENT_MAX)
    diag_scan_.events.pop_front();
  diag_scan_.active = false;
  ESP_LOGI("InfinitESP", "DIAG SCAN aborted");
}

bool InfinitESPComponent::diag_scan_pop(DiagScanEvent &ev) {
  if (diag_scan_.events.empty())
    return false;
  ev = diag_scan_.events.front();
  diag_scan_.events.pop_front();
  return true;
}

void InfinitESPComponent::diag_scan_finish_device_(bool absent) {
  DiagScanEvent ev{};
  ev.type = DiagScanEvent::DEVICE_DONE;
  ev.addr = diag_scan_.cur_addr;
  ev.hits = diag_scan_.hits;
  ev.refused = diag_scan_.refused;
  ev.timeouts = diag_scan_.timeouts;
  ev.absent = absent;
  diag_scan_.events.push_back(ev);
  while (diag_scan_.events.size() > DIAG_EVENT_MAX)
    diag_scan_.events.pop_front();
  diag_scan_.device_started = false;
  diag_scan_.outstanding = false;
  ESP_LOGI("InfinitESP", "DIAG SCAN %02X done: hits=%u refused=%u timeouts=%u%s",
           diag_scan_.cur_addr, diag_scan_.hits, diag_scan_.refused, diag_scan_.timeouts,
           absent ? " (absent)" : "");
}

void InfinitESPComponent::diag_service_(uint32_t now, uint32_t bus_idle_ms, bool holdoff) {
  // REG? mailbox: send the requested read once, then age it out.
  if (diag_read_.phase == DiagReadState::REQUESTED) {
    std::vector<uint8_t> payload = {0x00, (uint8_t) (diag_read_.reg >> 8), (uint8_t) diag_read_.reg};
    transmit_frame_(diag_read_.dest, 0x01, ADDR_FAKESAM, 0x01, FUNC_READ, payload);
    diag_read_.phase = DiagReadState::SENT;
    diag_read_.deadline_ms = now + POLL_REPLY_TIMEOUT_MS;
  } else if (diag_read_.phase == DiagReadState::SENT && !diag_read_.ready) {
    if ((int32_t) (now - diag_read_.deadline_ms) >= 0) {
      diag_read_.reply = DiagReply{};  // ok=false, timeout
      diag_read_.ready = true;
      diag_read_.phase = DiagReadState::IDLE;
    }
  }

  // REG! write state machine: queue-only drain behind the bus-idle gate
  // (ADR: WRITE frames queue behind the bus-idle gate), ACK-wait, bounded
  // retries, then ready with the outcome.
  if (diag_write_.phase == DiagWriteState::QUEUED && (int32_t) (now - diag_write_.fire_ms) >= 0 &&
      bus_idle_ms > 50 && !holdoff) {
    transmit_frame_(diag_write_.dst, 0x01, ADDR_FAKESAM, 0x01, FUNC_WRITE, diag_write_.payload);
    diag_write_.attempts++;
    diag_write_.phase = DiagWriteState::WAIT_ACK;
    diag_write_.deadline_ms = now + POLL_REPLY_TIMEOUT_MS;
  } else if (diag_write_.phase == DiagWriteState::WAIT_ACK && !diag_write_.ready) {
    if ((int32_t) (now - diag_write_.deadline_ms) >= 0) {
      if (diag_write_.attempts_left > 0) {
        diag_write_.attempts_left--;
        diag_write_.phase = DiagWriteState::QUEUED;
        diag_write_.fire_ms = now + RETRANSMIT_DELAY_MS;
        ESP_LOGI("InfinitESP", "DIAG WRITE %04X: no ACK, %u attempts left",
                 diag_write_.reg, diag_write_.attempts_left);
      } else {
        diag_write_.ready = true;  // acked=false
        diag_write_.phase = DiagWriteState::IDLE;
        ESP_LOGW("InfinitESP", "DIAG WRITE %04X to %02X: not acknowledged",
                 diag_write_.reg, diag_write_.dst);
      }
    }
  }

  if (!diag_scan_active())
    return;

  // Outstanding-probe timeout bookkeeping.
  if (diag_scan_.outstanding && (int32_t) (now - diag_scan_.sent_ms) >= (int32_t) POLL_REPLY_TIMEOUT_MS) {
    diag_scan_.outstanding = false;
    diag_scan_.timeouts++;
    diag_scan_.consec_timeouts++;
    DiagScanEvent ev{};
    ev.type = DiagScanEvent::TABLE_RESULT;
    ev.addr = diag_scan_.cur_addr;
    ev.table = diag_scan_.outstanding_table;
    ev.status = DiagScanEvent::TIMEOUT;
    diag_scan_.events.push_back(ev);
    while (diag_scan_.events.size() > DIAG_EVENT_MAX)
      diag_scan_.events.pop_front();
  }

  // Early-abort: a device that times out DIAG_SCAN_ABORT_TIMEOUTS tables in
  // a row is not answering; finish it and move on (the 0x50 phantom
  // precedent: unbounded probing of a dead address is how 11,821 useless
  // frames happened).
  if (diag_scan_.consec_timeouts >= DIAG_SCAN_ABORT_TIMEOUTS && diag_scan_.device_started) {
    diag_scan_finish_device_(true);
    diag_scan_.dev_idx++;
    diag_scan_.next_table = 1;
  }

  // Exhaustion: every table of the current device probed (and nothing
  // outstanding) - finish it and move to the next.
  if (diag_scan_.device_started && !diag_scan_.outstanding && diag_scan_.next_table > 0xFF) {
    diag_scan_finish_device_(false);
    diag_scan_.dev_idx++;
    diag_scan_.next_table = 1;
  }

  // Advance to the next device when the current one is exhausted.
  if (!diag_scan_.device_started) {
    if (diag_scan_.dev_idx >= diag_scan_.devices.size()) {
      DiagScanEvent ev{};
      ev.type = DiagScanEvent::SCAN_DONE;
      ev.devices = diag_scan_.devices.size();
      diag_scan_.events.push_back(ev);
      while (diag_scan_.events.size() > DIAG_EVENT_MAX)
        diag_scan_.events.pop_front();
      diag_scan_.active = false;
      ESP_LOGI("InfinitESP", "DIAG SCAN all devices done");
      return;
    }
    diag_scan_.cur_addr = diag_scan_.devices[diag_scan_.dev_idx];
    diag_scan_.hits = diag_scan_.refused = diag_scan_.timeouts = 0;
    diag_scan_.consec_timeouts = 0;
    diag_scan_.device_started = true;
    DiagScanEvent ev{};
    ev.type = DiagScanEvent::DEVICE_START;
    ev.addr = diag_scan_.cur_addr;
    diag_scan_.events.push_back(ev);
    while (diag_scan_.events.size() > DIAG_EVENT_MAX)
      diag_scan_.events.pop_front();
  }

  // Fire the next tabledef probe, pace-gated and idle-gated.
  if (!diag_scan_.outstanding && diag_scan_.next_table <= 0xFF &&
      (now - diag_scan_.last_probe_ms) >= DIAG_SCAN_PROBE_INTERVAL_MS && bus_idle_ms > 50 && !holdoff) {
    uint8_t table = (uint8_t) diag_scan_.next_table++;
    std::vector<uint8_t> payload = {0x00, table, TABLEDEF_ROW};
    transmit_frame_(diag_scan_.cur_addr, 0x01, ADDR_FAKESAM, 0x01, FUNC_READ, payload);
    diag_scan_.outstanding = true;
    diag_scan_.outstanding_table = table;
    diag_scan_.sent_ms = now;
    diag_scan_.last_probe_ms = now;
  }
}

bool InfinitESPComponent::diag_claim_frame_() {
  const std::vector<uint8_t> &payload = current_frame_.payload;
  const uint8_t src = current_frame_.src;
  const bool exception = (current_frame_.func == FUNC_EXCEPTION);

  // FUNC 0x15 carries no register echo (a bare code), so refusals match by
  // recency against outstanding diagnostic requests to that source.
  if (exception) {
    uint8_t code = payload.empty() ? 0 : payload.back();
    if (diag_write_.phase == DiagWriteState::WAIT_ACK && src == diag_write_.dst) {
      diag_write_.ready = true;  // acked=false
      diag_write_.phase = DiagWriteState::IDLE;
      ESP_LOGW("InfinitESP", "DIAG WRITE %04X to %02X: refused (code %02X)",
               diag_write_.reg, src, code);
      return true;
    }
    if (diag_read_.phase == DiagReadState::SENT && !diag_read_.ready && src == diag_read_.dest) {
      diag_read_.reply = DiagReply{};
      diag_read_.reply.refused = true;
      diag_read_.reply.code = code;
      diag_read_.ready = true;
      diag_read_.phase = DiagReadState::IDLE;
      return true;
    }
    if (diag_scan_active() && diag_scan_.outstanding && src == diag_scan_.cur_addr) {
      diag_scan_.outstanding = false;
      diag_scan_.refused++;
      diag_scan_.consec_timeouts = 0;
      DiagScanEvent ev{};
      ev.type = DiagScanEvent::TABLE_RESULT;
      ev.addr = src;
      ev.table = diag_scan_.outstanding_table;
      ev.status = DiagScanEvent::REFUSED;
      ev.code = code;
      diag_scan_.events.push_back(ev);
      while (diag_scan_.events.size() > DIAG_EVENT_MAX)
        diag_scan_.events.pop_front();
      return true;
    }
    return false;
  }

  // Write ACK: a bare [00] REPLY, no register echo.
  if (diag_write_.phase == DiagWriteState::WAIT_ACK && payload.size() == 1 && payload[0] == 0x00 &&
      src == diag_write_.dst) {
    diag_write_.acked = true;
    diag_write_.ready = true;
    diag_write_.phase = DiagWriteState::IDLE;
    ESP_LOGI("InfinitESP", "DIAG WRITE %04X to %02X: ACK", diag_write_.reg, src);
    // Update the audit ring entry (newest matching reg/dst).
    for (auto it = diag_audit_.rbegin(); it != diag_audit_.rend(); ++it) {
      if (it->reg == diag_write_.reg && it->dst == diag_write_.dst && !it->acked) {
        it->acked = true;
        break;
      }
    }
    return true;
  }

  if (payload.size() < 3)
    return false;  // no register echo to match on
  uint16_t reg = (payload[1] << 8) | payload[2];

  if (diag_read_.phase == DiagReadState::SENT && !diag_read_.ready && src == diag_read_.dest &&
      reg == diag_read_.reg) {
    diag_read_.reply = DiagReply{};
    diag_read_.reply.ok = true;
    diag_read_.reply.data.assign(payload.begin() + 3, payload.end());
    redact_serial_regions_(diag_read_.reg, diag_read_.reply.data.data(), diag_read_.reply.data.size());
    diag_read_.ready = true;
    diag_read_.phase = DiagReadState::IDLE;
    return true;
  }

  if (diag_scan_active() && diag_scan_.outstanding && src == diag_scan_.cur_addr &&
      reg == ((uint16_t) diag_scan_.outstanding_table << 8 | TABLEDEF_ROW)) {
    diag_scan_.outstanding = false;
    diag_scan_.hits++;
    diag_scan_.consec_timeouts = 0;
    DiagScanEvent ev{};
    ev.type = DiagScanEvent::TABLE_RESULT;
    ev.addr = src;
    ev.table = diag_scan_.outstanding_table;
    ev.status = DiagScanEvent::HIT;
    ev.data.assign(payload.begin() + 3, payload.end());
    diag_scan_.events.push_back(ev);
    while (diag_scan_.events.size() > DIAG_EVENT_MAX)
      diag_scan_.events.pop_front();
    return true;
  }
  return false;
}

bool InfinitESPComponent::diag_read_request(uint8_t dest, uint16_t reg) {
  if (diag_read_.phase != DiagReadState::IDLE || diag_read_.ready)
    return false;  // one mailbox read at a time
  if (diag_scan_active())
    return false;  // the scan owns 0x93-seat replies while running
  if (register_is_dropped_(reg))
    return false;  // 46xx credential/dealer class: never served as hex
  diag_read_.dest = dest;
  diag_read_.reg = reg;
  diag_read_.phase = DiagReadState::REQUESTED;
  return true;
}

InfinitESPComponent::DiagReply InfinitESPComponent::diag_read_result() {
  DiagReply out = diag_read_.reply;
  diag_read_.ready = false;
  diag_read_.reply = DiagReply{};
  return out;
}

bool InfinitESPComponent::diag_write_request(uint8_t dest, uint16_t reg,
                                             const std::vector<uint8_t> &row,
                                             bool &unknown_size, const char **refused) {
  unknown_size = false;
  *refused = nullptr;
  if (!diag_writes_allowed_) {
    *refused = "LOCKED";
    return false;
  }
  if (diag_write_.phase != DiagWriteState::IDLE || diag_write_.ready) {
    *refused = "BUSY";
    return false;
  }
  if (diag_scan_active()) {
    *refused = "BUSY";  // the scan owns 0x93-seat traffic while running
    return false;
  }
  if (register_is_dropped_(reg)) {
    *refused = "REDACTED";
    return false;
  }
  // Protected: device identity is store-protected already; commissioning
  // (table 04) and the unknown 3F table stay out of arbitrary writes (the
  // S1CFG policy line: some writes never get a grammar surface).
  if (reg == REG_DEVICE_INFO || (reg >> 8) == 0x04 || (reg >> 8) == 0x3F) {
    *refused = "PROT";
    return false;
  }
  // Full-row rule: when a served copy exists its length IS the wire-proven
  // row size, so enforce an exact match. Without a copy the write proceeds
  // flagged ROWSIZE UNKNOWN (the caller must say so).
  auto *served = get_register(dest, reg);
  if (served != nullptr && served->size() != row.size()) {
    *refused = "VAL";
    return false;
  }
  if (served == nullptr)
    unknown_size = true;

  diag_write_.dst = dest;
  diag_write_.reg = reg;
  diag_write_.payload.assign(1, 0x00);
  diag_write_.payload.push_back(reg >> 8);
  diag_write_.payload.push_back(reg & 0xFF);
  diag_write_.payload.insert(diag_write_.payload.end(), row.begin(), row.end());
  diag_write_.fire_ms = millis();
  diag_write_.attempts_left = DIAG_WRITE_ATTEMPTS - 1;
  diag_write_.ready = false;
  diag_write_.acked = false;
  diag_write_.attempts = 0;
  diag_write_.phase = DiagWriteState::QUEUED;

  DiagAudit a{};
  a.ms = millis();
  a.reg = reg;
  a.dst = dest;
  a.acked = false;
  diag_audit_.push_back(a);
  while (diag_audit_.size() > DIAG_AUDIT_MAX)
    diag_audit_.pop_front();
  ESP_LOGW("InfinitESP", "DIAG WRITE %04X to %02X: %zu bytes queued (seat 93)",
           reg, dest, row.size());
  return true;
}

InfinitESPComponent::DiagWriteResult InfinitESPComponent::diag_write_result() {
  DiagWriteResult out{};
  out.acked = diag_write_.acked;
  out.attempts = diag_write_.attempts;
  diag_write_.ready = false;
  return out;
}

bool InfinitESPComponent::diag_reg_is_redacted(uint16_t reg) const {
  return register_is_dropped_(reg);
}

// --- Domain Methods ---

void InfinitESPComponent::set_zone_setpoint(uint8_t zone, uint8_t heat_sp, uint8_t cool_sp) {
  if (!sam_enabled()) return;
  auto *zones_data = get_register(sam_address_, REG_SAM_ZONES);
  if (!zones_data || zones_data->size() < REG3B03_SIZE)
    return;

  // Copy current zones data
  std::vector<uint8_t> data = *zones_data;
  uint8_t idx = zone - 1;

  uint8_t flags = 0;
  if (heat_sp > 0) {
    data[REG3B03_HEAT_SETPOINTS + idx] = heat_sp;
    flags |= CHANGE_HEAT;
  }
  if (cool_sp > 0) {
    data[REG3B03_COOL_SETPOINTS + idx] = cool_sp;
    flags |= CHANGE_COOL;
  }

  // Write header: [0x00, 0x00, flags]
  // Build payload for 3B03 write to thermostat
  std::vector<uint8_t> write_data = data;
  // For writes, first 3 bytes are [active_zones=0, reserved=0, change_flags]
  // But data already has the read format; we need to set the write header

  // Actually, the write format replaces the first 3 bytes with [0x00, 0x00, flags]
  // We keep the rest of the data as-is (setpoints, fan modes, names, etc.)

  // Update local cache first
  data[1] = 0;  // reserved stays 0
  data[REG3B03_CHANGE_FLAGS] = 0;  // clear change flags in cache
  mirror_to_sam_(REG_SAM_ZONES, data);

  // Build write payload: [0x00, 0x3B, 0x03] + [zone_idx, 0x00, flags] + data[3:]
  std::vector<uint8_t> payload = {0x00, 0x3B, 0x03, idx, 0x00, flags};
  payload.insert(payload.end(), write_data.begin() + 3, write_data.end());

  send_write_frame_(ADDR_THERMOSTAT, 0x01, payload);
  ESP_LOGI("InfinitESP", "Set zone %d: heat=%d cool=%d flags=0x%02X az=0x00", zone, heat_sp, cool_sp, flags);
  // Log first 10 bytes of payload for debugging
  ESP_LOGI("InfinitESP", "  payload: %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X",
           payload.size() > 0 ? payload[0] : 0, payload.size() > 1 ? payload[1] : 0,
           payload.size() > 2 ? payload[2] : 0, payload.size() > 3 ? payload[3] : 0,
           payload.size() > 4 ? payload[4] : 0, payload.size() > 5 ? payload[5] : 0,
           payload.size() > 6 ? payload[6] : 0, payload.size() > 7 ? payload[7] : 0,
           payload.size() > 8 ? payload[8] : 0, payload.size() > 9 ? payload[9] : 0);
}

bool InfinitESPComponent::command_setpoint_half(uint8_t zone, bool is_heat, float target_c) {
  // Half-degree °C write (issue #49). See the header comment for the
  // live-verified recipe and the three experiments behind it (2026-10-13).
  if (!sam_enabled() || !bus_uses_celsius())
    return false;
  if (fabsf(target_c - roundf(target_c)) < 0.01f)
    return false;  // whole-degree target: the proven 3B03 path handles it
  auto *row = get_register(ADDR_THERMOSTAT, comfort_reg_for_zone(zone));
  if (!row || row->size() < COMFORT_ACTIVITY_COUNT * COMFORT_ENTRY_SIZE)
    return false;
  std::vector<uint8_t> new_row = *row;
  uint8_t off = COMFORT_MANUAL * COMFORT_ENTRY_SIZE + (is_heat ? 0 : 1);
  new_row[off] = (uint8_t) roundf(target_c * 2.0f);

  bool holding = get_zone_hold_duration(zone) != 0;  // timed >0, permanent 0xFFFF
  if (holding) {
    std::vector<uint8_t> payload = {0x00, (uint8_t) (comfort_reg_for_zone(zone) >> 8),
                                    (uint8_t) (comfort_reg_for_zone(zone) & 0xFF)};
    payload.insert(payload.end(), new_row.begin(), new_row.end());
    send_write_frame_(ADDR_THERMOSTAT, 0x01, payload);
    store_register_(ADDR_THERMOSTAT, comfort_reg_for_zone(zone), new_row);
    ESP_LOGI("InfinitESP", "Zone %d manual row %s = %.1f °C (raw %u, row-only)",
             zone, is_heat ? "heat" : "cool", target_c, new_row[off]);
    return true;
  }
  // No hold yet: the caller's rounded 3B03 write arms the override; the row
  // write follows once the thermostat has regenerated the manual entry from
  // it (observed regeneration completing well inside one poll cycle; 10 s
  // clears it with margin).
  defer_manual_row_write_(comfort_reg_for_zone(zone), new_row, 10000);
  ESP_LOGI("InfinitESP", "Zone %d manual row %s = %.1f °C deferred 10 s (no hold yet)",
           zone, is_heat ? "heat" : "cool", target_c);
  return false;
}

void InfinitESPComponent::defer_manual_row_write_(uint16_t reg, const std::vector<uint8_t> &row,
                                                  uint32_t delay_ms) {
  std::vector<uint8_t> payload = {0x00, (uint8_t) (reg >> 8), (uint8_t) (reg & 0xFF)};
  payload.insert(payload.end(), row.begin(), row.end());
  PendingRetransmit r{ADDR_THERMOSTAT, 0x01, FUNC_WRITE, payload,
                      millis() + delay_ms, (uint8_t) (WRITE_ATTEMPTS - 1)};
  pending_retransmits_.push_back(r);
}


void InfinitESPComponent::set_zone_fan(uint8_t zone, uint8_t fan_mode) {
  if (!sam_enabled()) return;
  auto *zones_data = get_register(sam_address_, REG_SAM_ZONES);
  if (!zones_data || zones_data->size() < REG3B03_SIZE)
    return;

  std::vector<uint8_t> data = *zones_data;
  uint8_t idx = zone - 1;

  data[REG3B03_FAN_MODES + idx] = fan_mode;

  // Update local cache
  data[REG3B03_CHANGE_FLAGS] = 0;  // clear change flags
  mirror_to_sam_(REG_SAM_ZONES, data);

  // Build write payload — target specific zone
  std::vector<uint8_t> payload = {0x00, 0x3B, 0x03, idx, 0x00, CHANGE_FAN};
  payload.insert(payload.end(), data.begin() + 3, data.end());

  send_write_frame_(ADDR_THERMOSTAT, 0x01, payload);
  ESP_LOGI("InfinitESP", "Set zone %d fan=%d", zone, fan_mode);
}

// --- Vacation (SAM 3B04) domain methods ---
// Each setter updates the vacation_* member (source of truth for reads) and
// pushes a SAM.0x3B04 change-frame to the thermostat so the value propagates to
// the enforced vacation setpoints/fan (deciphered + verified 2026-07-09; see the
// REG3B04_FLAG_* constants in the header). The thermostat never reads 3B04.

void InfinitESPComponent::push_vacation_frame_(uint8_t flag, uint8_t off, uint8_t val) {
  std::vector<uint8_t> data(REG3B04_DATA_BYTES, 0xFF);
  data[0] = 0;
  data[1] = 0;
  data[2] = flag;
  data[off] = val;
  std::vector<uint8_t> payload = {0x00, 0x3B, 0x04};
  payload.insert(payload.end(), data.begin(), data.end());
  send_write_frame_(ADDR_THERMOSTAT, 0x01, payload);
}

void InfinitESPComponent::set_vacation_days(uint16_t days) {
  // Whole-day wrapper (ASCII VACDAYS!): the UI/SAM01 vocabulary. Clamped to
  // the 365-day ceiling both enforce; delegates to the native-hours setter.
  if (days > 365)
    days = 365;
  set_vacation_hours((uint16_t) days * 24);
}

void InfinitESPComponent::set_vacation_hours(uint16_t hours) {
  if (!sam_enabled())
    return;
  // Native 1-h resolution (issue #33). The bus field accepts up to 32767, but
  // the UI and SAM01 cap at 365 days; enforce their 8760-hour ceiling. 0 clears
  // an active vacation.
  if (hours > 8760)
    hours = 8760;
  vacation_hours_ = hours;
  // hours remaining is a 16-bit BE field at data[4..5] (flag 0x02).
  std::vector<uint8_t> data(REG3B04_DATA_BYTES, 0xFF);
  data[0] = 0;
  data[1] = 0;
  data[2] = REG3B04_FLAG_HOURS;
  data[4] = (uint8_t)(hours >> 8);
  data[5] = (uint8_t)(hours & 0xFF);
  std::vector<uint8_t> payload = {0x00, 0x3B, 0x04};
  payload.insert(payload.end(), data.begin(), data.end());
  send_write_frame_(ADDR_THERMOSTAT, 0x01, payload);
  // Refresh vacation-scoped entities (the number) immediately: a clear that
  // arrives via a climate preset command would otherwise leave the entity
  // showing the old duration until the next 4012 slow poll (~2.5 min). The
  // 3B04 slow-poll reply then reconciles the member to the tstat's ADOPTED
  // value (day-floor family: 36 h cmd -> 24 served, sub-day -> not adopted),
  // and the number's 60 s readback holdoff waits out the adoption latency.
  notify_entities_(ADDR_THERMOSTAT, REG_TSTAT_VACATION);
  ESP_LOGI("InfinitESP", "Vacation hours=%u (days view %u)", hours, get_vacation_days());
}

void InfinitESPComponent::set_vacation_temp(bool is_min, uint8_t temp) {
  if (!sam_enabled()) return;
  if (is_min)
    vacation_min_temp_ = temp;
  else
    vacation_max_temp_ = temp;
  push_vacation_frame_(is_min ? REG3B04_FLAG_MIN_TEMP : REG3B04_FLAG_MAX_TEMP, is_min ? 6 : 7, temp);
  ESP_LOGI("InfinitESP", "Vacation %s temp=%u", is_min ? "min" : "max", temp);
}

void InfinitESPComponent::set_vacation_humidity(bool is_min, uint8_t value) {
  if (!sam_enabled()) return;
  if (is_min)
    vacation_min_humidity_ = value;
  else
    vacation_max_humidity_ = value;
  push_vacation_frame_(is_min ? REG3B04_FLAG_MIN_HUM : REG3B04_FLAG_MAX_HUM, is_min ? 8 : 9, value);
  ESP_LOGI("InfinitESP", "Vacation %s humidity=%u", is_min ? "min" : "max", value);
}

void InfinitESPComponent::set_vacation_fan(uint8_t fan_mode) {
  if (!sam_enabled()) return;
  vacation_fan_ = fan_mode;
  push_vacation_frame_(REG3B04_FLAG_FAN, 10, fan_mode);
  ESP_LOGI("InfinitESP", "Vacation fan=%u", fan_mode);
}

uint8_t InfinitESPComponent::encode_hold_(uint16_t duration, uint8_t idx,
                                          std::vector<uint8_t> &data) const {
  // 3B03 hold encoding — three EXCLUSIVE intents (verified 2026-06-30).
  // The thermostat honors flag 0x02 writes to zones_holding: setting the bit
  // registers a permanent hold (it adopts duration 0xFFFF itself); clearing the
  // bit cancels the hold entirely (it zeroes its own countdown timer). Flag 0x80
  // (override_timer) is IGNORED by the thermostat — never use it for hold control.
  // Must stay consistent with the reader get_zone_hold_duration().
  uint8_t hold_offset = REG3B03_HOLD_DURATIONS + (idx * 2);
  uint16_t bus_dur = (duration > 0 && duration < HOLD_PERMANENT) ? duration : 0;
  data[hold_offset] = (bus_dur >> 8) & 0xFF;       // big-endian (UBInt16 in Infinitude)
  data[hold_offset + 1] = bus_dur & 0xFF;
  if (duration >= HOLD_PERMANENT) {
    data[REG3B03_ZONES_HOLDING] |= (1 << idx);     // permanent-hold bit (0x02 makes the
    return CHANGE_HOLD;                            // tstat adopt duration 0xFFFF itself)
  }
  // Timed hold: flags 0x82 (hold | override_timer). VERIFIED LIVE 2026-08-27
  // (issue #25): Z3HOLD!15 armed a real countdown on the Touch (served 3B03
  // showed byte37 bit set + dur 15 counting down, permanent bit clear, HA
  // preset Hold Timer; cancel and natural expiry both verified; 120 min and
  // 1440 min also verified). DURATION FLOOR: 15 min. Writes of 10/12/13/14
  // are processed (3B0E activity flag) but silently not adopted; 15 works
  // (3/3, incl. right after rejections). 0x80-alone is insufficient and
  // 0x02-alone is a cancel (duration ignored; tested live). The pre-2026-08-27
  // "tstat ignores 0x80" conclusion came from muddy-state tests of 0x80-alone;
  // see the 2026-08-27 DEVLOG entries.
  data[REG3B03_ZONES_HOLDING] &= ~(1 << idx);
  return duration > 0 ? (CHANGE_HOLD | CHANGE_OVERRIDE) : CHANGE_HOLD;
}

void InfinitESPComponent::set_zone_hold(uint8_t zone, uint16_t duration_minutes, const char *source) {
  if (!sam_enabled()) return;
  auto *zones_data = get_register(sam_address_, REG_SAM_ZONES);
  if (!zones_data || zones_data->size() < REG3B03_SIZE)
    return;

  // Q13 audit ring: survives without a log listener, surfaces in REPORT?.
  {
    HoldEvent ev{};
    ev.ms = millis();
    ev.zone = zone;
    ev.minutes = duration_minutes;
    strncpy(ev.source, source ? source : "?", sizeof(ev.source) - 1);
    ev.source[sizeof(ev.source) - 1] = '\0';
    hold_events_.push_back(ev);
    while (hold_events_.size() > HOLD_EVENT_MAX)
      hold_events_.pop_front();
  }
  if (duration_minutes == 0)
    ESP_LOGW("InfinitESP", "Hold CANCEL zone %u via %s", zone, source ? source : "?");

  // Normalize finite durations onto the thermostat's timed-hold grid. Without
  // this, sub-floor values are silently not adopted by the thermostat (it
  // processes the write, raises 3B0E activity, then drops it), so the command
  // would ACK and do nothing (issue #25, verified 2026-08-27).
  uint16_t duration = duration_minutes;
  if (duration > 0 && duration < HOLD_PERMANENT) {
    duration = normalize_timed_hold(duration);
    if (duration != duration_minutes)
      ESP_LOGI("InfinitESP", "Zone %d timed hold %d min rounded to %d (15-min grid)",
               zone, duration_minutes, duration);
  }

  std::vector<uint8_t> data = *zones_data;
  uint8_t idx = zone - 1;
  uint8_t flags = encode_hold_(duration, idx, data);

  // Update local cache
  data[REG3B03_CHANGE_FLAGS] = 0;
  mirror_to_sam_(REG_SAM_ZONES, data);

  std::vector<uint8_t> payload = {0x00, 0x3B, 0x03, idx, 0x00, flags};
  payload.insert(payload.end(), data.begin() + 3, data.end());

  send_write_frame_(ADDR_THERMOSTAT, 0x01, payload);
  ESP_LOGI("InfinitESP", "Set zone %d hold=%d min (flags=0x%02X, src=%s)", zone, duration, flags,
           source ? source : "?");
}

void InfinitESPComponent::apply_activity(uint8_t zone, uint8_t activity_index, uint16_t hold_duration) {
  // Look up the zone's comfort profile row (400A+zone-1, stored under the
  // thermostat address). Zone 1's row is NOT substitutable: profiles are per-zone.
  auto *comfort = get_register(ADDR_THERMOSTAT, comfort_reg_for_zone(zone));
  if (!comfort || comfort->size() < (activity_index + 1) * COMFORT_ENTRY_SIZE) {
    ESP_LOGW("InfinitESP", "apply_activity: no comfort data for zone %d activity %d", zone, activity_index);
    return;
  }

  uint8_t base = activity_index * COMFORT_ENTRY_SIZE;
  uint8_t htsp_raw = (*comfort)[base + 0];
  uint8_t clsp_raw = (*comfort)[base + 1];
  uint8_t fan = (*comfort)[base + 2];

  // Convert comfort bytes to the 3B03 setpoint encoding via the shared helpers
  // (comfort_byte_to_celsius → celsius_to_setpoint) — single source of truth for
  // the comfort→setpoint transform. Byte-identical to the previous inline branch.
  // °C-mode note (2026-10-13): 400A in °C mode IS °C×2 (wire-proven, issue #49
  // investigation; the earlier "always °F" claim was wrong — see PROTOCOL units
  // section), so comfort_byte_to_celsius's raw/2 branch is correct and this
  // transform yields the rounded 3B03 projection of the row's exact value.
  uint8_t htsp_bus = celsius_to_setpoint(comfort_byte_to_celsius(htsp_raw));
  uint8_t clsp_bus = celsius_to_setpoint(comfort_byte_to_celsius(clsp_raw));

  const char *names[] = {"home", "away", "sleep", "wake", "manual"};
  ESP_LOGI("InfinitESP", "Apply activity %s to zone %d: heat=%d->%d cool=%d->%d fan=%d hold=%d min (%s)",
           activity_index < 5 ? names[activity_index] : "?", zone,
           htsp_raw, htsp_bus, clsp_raw, clsp_bus, fan, hold_duration,
           bus_uses_celsius() ? "°C" : "°F");

  // Update the 3B03 zones data with the activity's setpoints and fan
  auto *zones_data = get_register(sam_address_, REG_SAM_ZONES);
  if (!zones_data || zones_data->size() < REG3B03_SIZE)
    return;

  std::vector<uint8_t> data = *zones_data;
  uint8_t idx = zone - 1;

  data[REG3B03_FAN_MODES + idx] = fan;
  data[REG3B03_HEAT_SETPOINTS + idx] = htsp_bus;
  data[REG3B03_COOL_SETPOINTS + idx] = clsp_bus;

  uint8_t hold_flag = encode_hold_(hold_duration, idx, data);

  // Update local cache
  data[REG3B03_CHANGE_FLAGS] = 0;
  mirror_to_sam_(REG_SAM_ZONES, data);

  // Fan + heat + cool change flags, plus the (non-contradictory) hold flag.
  uint8_t flags = CHANGE_FAN | CHANGE_HEAT | CHANGE_COOL | hold_flag;
  std::vector<uint8_t> payload = {0x00, 0x3B, 0x03, idx, 0x00, flags};
  payload.insert(payload.end(), data.begin() + 3, data.end());

  send_write_frame_(ADDR_THERMOSTAT, 0x01, payload);
  ESP_LOGI("InfinitESP", "Applied activity %s zone %d flags=0x%02X",
           activity_index < 5 ? names[activity_index] : "?", zone, flags);
}

// The thermostat's 0104 software field is 16 bytes, not NUL-terminated.
// Limit the major-version rule to these Touch families. UID/UIZ version
// numbers are independent, so unrelated and unknown releases retain OFF=5.
enum class OffEncoding { UNKNOWN, OFF_04, OFF_05 };
static OffEncoding off_encoding_(const std::vector<uint8_t> *info) {
  if (!info || info->size() < 64)
    return OffEncoding::UNKNOWN;
  const uint8_t *sw = info->data() + 48;
  if (std::memcmp(sw, "CESR131626-", 11) != 0 && std::memcmp(sw, "CESR131493-", 11) != 0)
    return OffEncoding::UNKNOWN;
  auto digit = [](uint8_t c) { return c >= '0' && c <= '9'; };
  auto pad = [](uint8_t c) { return c == ' ' || c == 0; };
  // e.g. "CESR131626-04.74" or "CESR131493-12   ".
  if (!digit(sw[11]) || !digit(sw[12]))
    return OffEncoding::UNKNOWN;
  if (!(sw[13] == '.' && digit(sw[14]) && digit(sw[15])) &&
      !(pad(sw[13]) && pad(sw[14]) && pad(sw[15])))
    return OffEncoding::UNKNOWN;
  const int major = (sw[11] - '0') * 10 + (sw[12] - '0');
  if (major == 0)
    return OffEncoding::UNKNOWN;
  return major < 13 ? OffEncoding::OFF_04 : OffEncoding::OFF_05;
}

bool InfinitESPComponent::set_system_mode(uint8_t mode) {
  if (!sam_enabled()) return false;
  const auto *info = get_register(ADDR_THERMOSTAT, REG_DEVICE_INFO);
  const auto encoding = off_encoding_(info);
  if (mode == SYSMODE_HEATPUMP && encoding != OffEncoding::OFF_05) {
    ESP_LOGW("InfinitESP", "Refusing experimental heat_pump: 0x04 can turn this thermostat off");
    return false;
  }
  // Heat-source mode writes (nibbles 3/4) are opt-in. They do not select the
  // heat source: no tstat has ever served either value, and the selection
  // appears to live in the thermostat itself (PROTOCOL, Stagmode). On a Next
  // Gen UI tstat the heat_pump write has been observed shutting a running
  // system off entirely (issue #18, 2026-09-19). Gated here so every input
  // surface (select, ASCII MODE!) is covered at one choke point.
  if (mode == SYSMODE_EHEAT || mode == SYSMODE_HEATPUMP) {
    if (!experimental_heat_source_modes_) {
      ESP_LOGW("InfinitESP",
               "Refusing %s mode write: heat-source modes are experimental and disabled "
               "(hub experimental_heat_source_modes)",
               SYSMODE_NAMES[mode]);
      return false;
    }
    ESP_LOGW("InfinitESP",
             "%s mode write is experimental: it does not select the heat source and behaves "
             "inconsistently across thermostat models",
             SYSMODE_NAMES[mode]);
  }
  auto *state_data = get_register(sam_address_, REG_SAM_STATE);
  if (!state_data || state_data->size() < REG3B02_SIZE) {
    ESP_LOGW("InfinitESP", "Set system mode=%d FAILED: no cached 3B02 data", mode);
    return false;
  }

  std::vector<uint8_t> data = *state_data;
  uint8_t old_stagmode = data[22];

  // stagmode at offset 22: high nibble=stage, low nibble=mode. Clear the stage
  // nibble (write 0), matching Infinitude's set_system_mode: a mode-change
  // command with the running stage still asserted (e.g. 0x42) is contradictory
  // and the thermostat rejects it — observed 0x41 bus not flipping to AUTO
  // after a 0x42 write. Stage 0 ("mode change, system idle") is accepted.
  data[22] = mode & 0x0F;

  // Update local 3B02 cache so we can serve it when thermostat READs us
  mirror_to_sam_(REG_SAM_STATE, data);

  ESP_LOGI("InfinitESP", "Set system mode=%d (stagmode 0x%02X->0x%02X)", mode, old_stagmode, data[22]);

  // Two-pronged approach for reliable mode changes:
  // 1. 3B03 notification with system_mode flag (notify-pull pattern)
  // 2. Direct 3B02 write with change flags (push pattern)
  // Both are needed — the 3B03 notification primes the thermostat to accept
  // the mode change, and the 3B02 write delivers the actual data.

  // 3B03 notification with system_mode flag
  auto *zones_data = get_register(sam_address_, REG_SAM_ZONES);
  if (zones_data && zones_data->size() >= 11) {
    std::vector<uint8_t> payload = {0x00, 0x3B, 0x03, 0x00, 0x00, CHANGE_MODE};
    payload.insert(payload.end(), zones_data->begin() + 3, zones_data->end());
    send_write_frame_(ADDR_THERMOSTAT, 0x01, payload);
  }

  // Direct 3B02 write with updated stagmode
  {
    std::vector<uint8_t> payload_3b02 = {0x00, 0x3B, 0x02, 0x00, 0x00, CHANGE_MODE};
    payload_3b02.insert(payload_3b02.end(), data.begin() + 3, data.end());
    // The 3B03 notification, SAM mirror and callbacks retain their usual values.
    if (mode == SYSMODE_OFF) {
      if (encoding == OffEncoding::OFF_04)
        payload_3b02[3 + REG3B02_STAGMODE] = 0x04;
      if (!info || info->size() < 64)
        ESP_LOGW("InfinitESP", "Wall firmware unavailable, using default OFF 0x05. Verify at wall");
      ESP_LOGI("InfinitESP", "OFF command 0x%02X, expected status 0x05 (wall firmware %.16s)",
               payload_3b02[3 + REG3B02_STAGMODE],
               info && info->size() >= 64 ? reinterpret_cast<const char *>(info->data() + 48) : "unknown");
    }
    send_write_frame_(ADDR_THERMOSTAT, 0x01, payload_3b02, mode);
  }

  // System mode is global (one ODU, one stagmode). Propagate the commanded
  // change to every entity immediately so all zones reflect it in lockstep;
  // the bus confirm lags, and the per-zone can_update_mode gate would otherwise
  // leave non-commanding zones on the stale mode until the next idle frame.
  for (auto *e : entities_)
    e->on_system_mode_commanded(mode);
  return true;
}

void InfinitESPComponent::set_displayed_zone(uint8_t zone) {
  if (!sam_enabled())
    return;
  if (zone < 1 || zone > 8) {
    ESP_LOGW("InfinitESP", "Displayed zone %u out of range (1-8)", zone);
    return;
  }
  auto *state_data = get_register(sam_address_, REG_SAM_STATE);
  // A short or missing 3B02 means the mirror has not filled yet. Writing a
  // partial register would zero every field we do not carry (time, stagmode,
  // zone temps), so refuse instead.
  if (!state_data || state_data->size() < REG3B02_SIZE) {
    ESP_LOGW("InfinitESP", "Set displayed zone=%u FAILED: no cached 3B02 data", zone);
    return;
  }

  std::vector<uint8_t> data = *state_data;
  // Time bytes ride along unflagged: the thermostat applies only fields
  // whose change flag is set, and flagged time from the mirror (always
  // slightly stale) would set its clock back. The UIZ generation resets its
  // seconds counter on any 3B02 write regardless of flags (issue #37).
  data[REG3B02_DISPLAYED_ZONE] = zone;
  mirror_to_sam_(REG_SAM_STATE, data);

  // Solo 3B02 write with the displayed-zone flag. UIZ-family controls apply
  // it immediately. Touch units queue it while the display sleeps and apply
  // it at the next wake, so the ACK only means the frame was accepted.
  {
    uint16_t change_flags = CHANGE_DISPLAYED_ZONE;
    std::vector<uint8_t> payload_3b02 = {0x00, 0x3B, 0x02, 0x00, (uint8_t) (change_flags >> 8), (uint8_t) (change_flags & 0xff)};
    payload_3b02.insert(payload_3b02.end(), data.begin() + 3, data.end());
    send_write_frame_(ADDR_THERMOSTAT, 0x01, payload_3b02);
  }
  ESP_LOGI("InfinitESP", "Set displayed zone=%u", zone);
}

void InfinitESPComponent::set_zone_unoccupied(uint8_t zone, bool unoccupied) {
  if (!sam_enabled())
    return;
  if (zone < 1 || zone > 8) {
    ESP_LOGW("InfinitESP", "Set unoccupied: zone %u out of range (1-8)", zone);
    return;
  }
  auto *state_data = get_register(sam_address_, REG_SAM_STATE);
  // Same refusal as set_displayed_zone: a short or missing 3B02 would zero
  // every field we do not carry.
  if (!state_data || state_data->size() < REG3B02_SIZE) {
    ESP_LOGW("InfinitESP", "Set zone %u unoccupied=%d FAILED: no cached 3B02 data", zone, unoccupied);
    return;
  }

  std::vector<uint8_t> data = *state_data;
  // Byte 21 carries every zone's bit, so change only this zone's and send the
  // others as the thermostat last reported them. The zone selector below
  // appears to make the thermostat ignore the other bits, but that is not
  // something to depend on.
  const uint8_t bit = (uint8_t) (1 << (zone - 1));
  if (unoccupied)
    data[REG3B02_UNOCCUPIED] |= bit;
  else
    data[REG3B02_UNOCCUPIED] &= (uint8_t) ~bit;
  mirror_to_sam_(REG_SAM_STATE, data);

  // Solo 3B02 write, shaped like set_displayed_zone, except for the first
  // payload byte: the selector for the zone the write is for, sent as
  // zone - 1 (verified for zones 1 and 2 only; see the header). Time bytes
  // ride along unflagged for the reason given there.
  {
    uint16_t change_flags = CHANGE_UNOCCUPIED;
    std::vector<uint8_t> payload_3b02 = {0x00, 0x3B, 0x02, (uint8_t) (zone - 1), (uint8_t) (change_flags >> 8),
                                         (uint8_t) (change_flags & 0xff)};
    payload_3b02.insert(payload_3b02.end(), data.begin() + 3, data.end());
    send_write_frame_(ADDR_THERMOSTAT, 0x01, payload_3b02);
  }
  ESP_LOGI("InfinitESP", "Set zone %u unoccupied=%d (3B02[21]=0x%02X)", zone, unoccupied, data[REG3B02_UNOCCUPIED]);
}

void InfinitESPComponent::set_displayed_clock(uint8_t weekday, uint16_t minutes) {
  if (!sam_enabled())
    return;
  const bool set_day = weekday != CLOCK_KEEP_WEEKDAY;
  const bool set_time = minutes != CLOCK_KEEP_MINUTES;
  if (!set_day && !set_time) {
    ESP_LOGW("InfinitESP", "Set displayed clock: no field selected (both sentinels)");
    return;
  }
  if (set_day && weekday > 6) {
    ESP_LOGW("InfinitESP", "Set displayed clock: weekday %u out of range (0-6)", weekday);
    return;
  }
  if (set_time && minutes > 1439) {
    ESP_LOGW("InfinitESP", "Set displayed clock: minutes %u out of range (0-1439)", minutes);
    return;
  }
  auto *state_data = get_register(sam_address_, REG_SAM_STATE);
  // A short or missing 3B02 means the mirror has not filled yet. Writing a
  // partial register would zero every field we do not carry (time, stagmode,
  // zone temps), so refuse instead.
  if (!state_data || state_data->size() < REG3B02_SIZE) {
    ESP_LOGW("InfinitESP", "Set displayed clock FAILED: no cached 3B02 data");
    return;
  }

  std::vector<uint8_t> data = *state_data;
  uint16_t change_flags = 0;
  if (set_day) {
    data[REG3B02_WEEKDAY] = weekday;
    change_flags |= CHANGE_WEEKDAY;
  }
  if (set_time) {
    data[REG3B02_MINUTES] = (uint8_t) (minutes >> 8);
    data[REG3B02_MINUTES + 1] = (uint8_t) (minutes & 0xFF);
    change_flags |= CHANGE_MINUTES;
  }
  mirror_to_sam_(REG_SAM_STATE, data);

  // Solo 3B02 write with only the clock flags (0x080/0x100/0x180). Flagged
  // clock bytes carry the caller-fresh values; every other field rides
  // unflagged and is not applied (Touch generation, PROTOCOL.md write-recipe
  // notes). Wire-verified shape 2026-09-30: {00,3B,02,mask,flags_hi,flags_lo}
  // + data[3..] is the adopted-write payload. Any applied write here resets
  // the UIZ seconds counter (issue #45) - one write per deliberate change.
  {
    std::vector<uint8_t> payload_3b02 = {0x00, 0x3B, 0x02, 0x00,
                                         (uint8_t) (change_flags >> 8), (uint8_t) (change_flags & 0xff)};
    payload_3b02.insert(payload_3b02.end(), data.begin() + 3, data.end());
    send_write_frame_(ADDR_THERMOSTAT, 0x01, payload_3b02);
  }
  ESP_LOGI("InfinitESP", "Set displayed clock: weekday=%s minutes=%s (%02u:%02u) flags=0x%03X",
           set_day ? std::to_string(weekday).c_str() : "keep",
           set_time ? std::to_string(minutes).c_str() : "keep",
           set_time ? minutes / 60 : 0, set_time ? minutes % 60 : 0, change_flags);
}

// Weekday names for the sync result string (bus order: 0=Sunday).
static const char *const CLOCK_DAY_NAMES[7] = {"SUN", "MON", "TUE", "WED",
                                               "THU", "FRI", "SAT"};

bool InfinitESPComponent::sync_clock_from_source(std::string &detail) {
  char buf[64];
  if (!sam_enabled()) {
    detail = "refused: SAM emulation disabled";
  } else {
    auto *state = get_register(sam_address_, REG_SAM_STATE);
    if (!state || state->size() < REG3B02_SIZE)
      detail = "refused: SAM mirror unfilled";
    else if (time_source_ == nullptr)
      detail = "refused: no time source configured";
    else {
      auto now = time_source_->now();
      if (!now.is_valid()) {
        detail = "refused: ESP time invalid";
      } else {
        // ESPTime day_of_week: 1=Sunday..7=Saturday; bus: 0=Sunday..6=Saturday.
        uint8_t weekday = (uint8_t) (now.day_of_week - 1);
        uint16_t minutes = (uint16_t) (now.hour * 60 + now.minute);
        set_displayed_clock(weekday, minutes);
        snprintf(buf, sizeof(buf), "synced %02u:%02u %s", now.hour, now.minute,
                 weekday < 7 ? CLOCK_DAY_NAMES[weekday] : "?");
        detail = buf;
      }
    }
  }
  last_clock_sync_result_ = detail;
  if (detail.compare(0, 7, "refused") == 0)
    ESP_LOGW("InfinitESP", "Clock sync: %s", detail.c_str());
  else
    ESP_LOGI("InfinitESP", "Clock sync: %s", detail.c_str());
  return detail.compare(0, 6, "synced") == 0;
}

// --- Default Register Initialization ---

// Pad/zero-fill a fixed-width ASCII field into a register buffer. Carrier's
// register layout uses NUL (0x00) padding (not spaces) after the string.
// File-local; shared by the SAM and ZC device-info seeds in initialize_defaults_().
static void pad_str(std::vector<uint8_t> &buf, const char *str, size_t width) {
  size_t slen = strlen(str);
  for (size_t i = 0; i < width; i++)
    buf.push_back(i < slen ? (uint8_t) str[i] : 0x00);
}

void InfinitESPComponent::initialize_defaults_() {
  // --- SAM registers ---
  if (sam_enabled()) {
    // Register 0104 - Device info (120 bytes)
    {
      std::vector<uint8_t> data;
      data.reserve(120);
      pad_str(data, "SYSTEM ACCESS MODULE", 24);    // device
      pad_str(data, "", 24);                        // location
      pad_str(data, __DATE__, 16);                  // software (auto build date)
      pad_str(data, "InfinitESP--SAM", 20);         // model
      pad_str(data, "", 12);                        // reference
      pad_str(data, "1726ESP32SAM01", 24);          // serial (week 17, 2026 = InfinitESP first working climate)
      store_register_(sam_address_, REG_DEVICE_INFO, data);
    }

    // Register 030D - SAM status (7 bytes). Live fault report, one decimal
    // status code per byte. Codes per the SAM01 install manual (issue #41
    // images, OCR'd): 45 board failure, 61 radio no coverage (5 min), 62 loss
    // of comm with the radio module (2 min), 63 radio unregistered (5 min).
    // Observed moving on the bench SAM with no bus master (2026-10-04 watch,
    // module connected: zeros ~10 s, then 61+63, then 63, then 62+63; the
    // June/Sept module-out scans read 61+62+63). 030E fault counters co-move
    // (+1 as a code activates). Serving the captured 61/62/63 bytes made a
    // UID01 tstat log SAM events 61/62/63 + "SAM RADIO TEST FAILED" (issue
    // #41); whether the tstat reads the codes from this register is tight
    // correlation, not a proven read (zeros-seed test on #41 pending). Seed
    // zeros either way: the emulated SAM has no radio, so no codes to report.
    {
      std::vector<uint8_t> data(7, 0);
      store_register_(sam_address_, REG_SAM_STATUS, data);
    }

    // Register 040E - interface software P/N "P3534315" (17 bytes). Byte-exact
    // capture from the physical SAM (2026-06-26 full-table scan, re-confirmed
    // 2026-09-28). UID01 thermostats read this during INSTALL commissioning
    // (issue #41): an exception there makes the tstat disown the SAM entirely.
    {
      std::vector<uint8_t> data = {'P', '3', '5', '3', '4', '3', '1', '5'};
      data.resize(16, 0x00);
      data.push_back(0x02);
      store_register_(sam_address_, REG_SAM_INTF_PN, data);
    }

    // Register 0420 - interface config (20 bytes, byte-exact physical-SAM capture).
    // Undecoded; seeded so reads match real hardware instead of excepting.
    {
      std::vector<uint8_t> data = {0x00, 0x00, 0x73, 0xFF, 0xFF, 0x57, 0xFF, 0x57,
                                   0x00, 0xFF, 0xFF, 0x03, 0x18, 0x54, 0x18, 0x6A,
                                   0x54, 0x54, 0x00, 0x00};
      store_register_(sam_address_, REG_SAM_INTF_CFG, data);
    }

    // Register 3B02 - System state (29 bytes)
    {
      std::vector<uint8_t> data(REG3B02_SIZE, 0);
      data[REG3B02_ACTIVE_ZONES] = 0x01;                          // zone 1
      for (int i = 0; i < 8; i++) data[REG3B02_TEMPS + i] = 70;   // 70°F
      for (int i = 0; i < 8; i++) data[REG3B02_HUMIDITY + i] = 50; // 50%
      data[REG3B02_OUTDOOR_TEMP] = 70;                             // 70°F
      data[REG3B02_STAGMODE] = 0x05;                               // stage=0, mode=off
      data[REG3B02_WEEKDAY] = 0x01;                                // Monday
      data[REG3B02_MINUTES] = 0x01;                                // 480 (8:00am) BE high byte
      data[REG3B02_MINUTES + 1] = 0xE0;                            // BE low byte
      data[REG3B02_DISPLAYED_ZONE] = 0x01;
      store_register_(sam_address_, REG_SAM_STATE, data);
    }

    // Register 3B03 - Zone settings (150 bytes)
    {
      std::vector<uint8_t> data(REG3B03_SIZE, 0);
      data[REG3B03_ACTIVE_ZONES] = 0x01;                                     // zone 1
      data[REG3B03_CHANGE_FLAGS] = 0x00;
      // fan_mode[8]: all auto (0)
      for (int i = 0; i < 8; i++) data[REG3B03_HEAT_SETPOINTS + i] = 68;    // 68°F
      for (int i = 0; i < 8; i++) data[REG3B03_COOL_SETPOINTS + i] = 76;    // 76°F
      for (int i = 0; i < 8; i++) data[REG3B03_HUMIDITY_SETPOINTS + i] = 50; // 50%
      // hold_duration[8]: all 0
      const char *zone_names[] = {"Zone 1", "Zone 2", "Zone 3", "Zone 4",
        "Zone 5", "Zone 6", "Zone 7", "Zone 8"};
      for (int z = 0; z < 8; z++) {
        uint16_t name_offset = REG3B03_ZONE_NAMES + (z * 12);
        strncpy(reinterpret_cast<char *>(&data[name_offset]), zone_names[z], 12);
      }
      store_register_(sam_address_, REG_SAM_ZONES, data);
    }

    // SAM register 0x3B04 is NOT seeded: the thermostat never reads it from the
    // SAM (confirmed by snoop), and 3B04 is a change-notification frame format,
    // not a flat config (see REG3B04_FLAG_* in the header).
    // Vacation config lives in the vacation_* members and is pushed on demand.

    // Register 3B05 - Accessories (11 bytes; layout: header comment on the
    // REG3B05_* constants — life % at 3/4/5/9, reminders at 6/7/8/10). The
    // seed is replaced by the tstat's own image once the slow poll's 3B05
    // reply lands (mirror), so these zeros only ever serve pre-first-reply.
    {
      std::vector<uint8_t> data(11, 0);
      store_register_(sam_address_, REG_SAM_ACCESSORIES, data);
    }

    // Register 3B06 - Dealer info (52 bytes)
    // Seed values follow Infinitude's current CarBus::SAM 3B06 guess (our own RE,
    // not a Carrier source). Only the byte-1 metric_units flag is live-confirmed;
    // the config fields (deadband/cph/periods/programs) and dealer_name/phone
    // offsets are guesses. byte 7 was previously guessed 'temp_units' but is
    // observed 0xFF on Touch (the F/C ASCII codes live only on the RS-232 port,
    // not in this register). bus_uses_celsius() reads the runtime metric_units_
    // member (set from the thermostat's 3B06 push), not this seed byte, so the
    // seed here only affects the cached default register.
    {
      std::vector<uint8_t> data(REG3B06_SIZE, 0);
      data[REG3B06_BACKLIGHT] = 8;           // level 8
      data[REG3B06_METRIC_UNITS] = 0;        // English (°F)
      data[REG3B06_DEADBAND] = 3;
      data[REG3B06_CYCLES_PER_HOUR] = 4;
      data[REG3B06_SCHEDULE_PERIODS] = 4;
      data[REG3B06_PROGRAMS_ENABLED] = 1;
      data[7] = 0xFF;                        // unknown2 (Touch observes 0xFF)
      data[8] = 0xFF;                        // unknown3
      data[9] = 1;                           // programs_enabled_2
      data[10] = 0;                          // metric_units mirror (English)
      strncpy(reinterpret_cast<char *>(&data[REG3B06_DEALER_NAME]), "InfinitESP", 20);
      // dealer_phone at offset 32: all zeros
      store_register_(sam_address_, REG_SAM_DEALER, data);
    }

    // Register 3B0E - Activity flag (1 byte)
    {
      std::vector<uint8_t> data = {0};
      store_register_(sam_address_, REG_SAM_ACTIVITY, data);
    }

    ESP_LOGI("InfinitESP", "Initialized %d SAM registers at address 0x%02X",
    device_registers_[sam_address_].size(), sam_address_);
  } else {
    ESP_LOGI("InfinitESP", "SAM emulation disabled (sam_address=0)");
  }

  // --- Zone Controller registers ---
  // Two controllers are emulated when zc_enabled(): the primary at zc_address_
  // (0x60, system zones 1-4) and a secondary at zc_address_+1 (0x61, zones 5-8),
  // matching a real two-controller Carrier damper system (issue #9). Each is a
  // full SYSTXCC4ZC01 with a distinct serial. Based on SYSTXCC4ZC01 captures.
  //
  // The secondary (0x61) is only emulated when a zone >4 has a temperature
  // sensor wired (zc_secondary_enabled_()). An empty 0x61 would still answer
  // the thermostat's 3405 presence probe and get commissioned, forcing an
  // 8-zone install even when the system only has zones 1-4 active.
  if (zc_enabled()) {
    auto seed_zc = [this](uint8_t zc_addr, const char *serial, bool is_secondary) {
      // Register 0104 - Device info (120 bytes)
      {
        std::vector<uint8_t> data;
        data.reserve(120);
        pad_str(data, "INFINITESP ZONE CTRL", 24);  // device
        pad_str(data, "", 24);                       // location
        pad_str(data, __DATE__, 16);                 // software
        pad_str(data, "SYSTXCC4ZC01", 20);           // model (real model so thermostat recognizes it)
        pad_str(data, "INFD-ZC-01", 12);              // reference
        pad_str(data, serial, 24);                    // serial (week 17, 2026; unique per controller)
        store_register_(zc_addr, REG_DEVICE_INFO, data);
      }

      // Register 0302 - Zone sensor readings (24 bytes, TLV format)
      // Six entries of [tag, id, val_hi, val_lo] in id order:
      //   z1(0x01) z2(0x02) z3(0x03) z4(0x04) LAT(0x14) HPT(0x1C).
      // tag 0x01 = present, 0x04 = not installed. °F = uint16_BE / 16.
      // Each controller reports its OWN four local zones (system zones N..N+3).
      // Local zone 1 is thermostat-direct (not installed); 2-4 report 73°F until
      // an external temperature_sensor overrides them. LAT/HPT report
      // not-installed (InfinitESP has no thermistors on those ports).
      {
        // 73°F → 73×16 = 1168 = 0x0490
        std::vector<uint8_t> data = {
          0x04, 0x01, 0x00, 0x00,               // local zone 1: not installed (thermostat-direct)
          0x01, 0x02, 0x04, 0x90,               // local zone 2: 73°F
          0x01, 0x03, 0x04, 0x90,               // local zone 3: 73°F
          0x01, 0x04, 0x04, 0x90,               // local zone 4: 73°F
          0x04, 0x14, 0x00, 0x00,               // LAT (leaving air temp): not installed
          0x04, 0x1C, 0x00, 0x00,               // HPT: not installed
        };
        store_register_(zc_addr, REG_ZC_ZONE_STATUS, data);
      }

      // Register 0319 - Damper state feedback (8 bytes)
      // Primary: start all zones detected (0x0F); mirrors 0308 writes at runtime.
      // Secondary: all-FF — a real secondary's 0319 is unpopulated (issue #9 wire
      // capture: 0x61 returns FF FF FF FF on every 0319 poll). mirror_damper_to_0319_
      // keeps it FF; seeding FF avoids a boot-window mismatch.
      {
        std::vector<uint8_t> data = is_secondary
            ? std::vector<uint8_t>{0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF}
            : std::vector<uint8_t>{0x0F, 0x0F, 0x0F, 0x0F, 0xFF, 0xFF, 0xFF, 0xFF};
        store_register_(zc_addr, REG_ZC_ZONE_CONFIG, data);
      }

      // Register 030D - Diagnostics (7 bytes, all zeros). Real ZC serves
      // zeros: 2372 replies in a 16 h capture (issue #41), on the same 23 s
      // health round as IDU/NIM/SAM/satellites.
      // Shared register number with SAM 030D but different device address
      {
        std::vector<uint8_t> data(7, 0);
        store_register_(zc_addr, REG_SAM_STATUS, data);
      }

      // Register 3404 - Heartbeat flag (1 byte)
      {
        std::vector<uint8_t> data = {0x00};
        store_register_(zc_addr, REG_ZC_HEARTBEAT, data);
      }

      // Register 3405 - Presence probe (discovery register, 3 bytes)
      {
        std::vector<uint8_t> data = {0x00, 0x00, 0x00};
        store_register_(zc_addr, REG_ZC_PRESENCE, data);
      }

      // Register 0310 - Cycle counters (12 bytes, 3 key-value entries)
      // Values from real SYSTXCC4ZC01 capture
      {
        std::vector<uint8_t> data = {
          0x38, 0x00, 0x00, 0x01,
          0x39, 0x00, 0x00, 0x01,
          0x2B, 0x00, 0x00, 0x7E,
        };
        store_register_(zc_addr, REG_ZC_CYCLES, data);
      }

      // Register 0311 - Runtime hours (12 bytes, 3 key-value entries)
      // Values from real SYSTXCC4ZC01 capture
      {
        std::vector<uint8_t> data = {
          0x3A, 0x00, 0x00, 0x00,
          0x3B, 0x00, 0x00, 0x00,
          0x2C, 0x00, 0x7E, 0xED,
        };
        store_register_(zc_addr, REG_ZC_RUNTIME, data);
      }

      ESP_LOGI("InfinitESP", "Initialized %d ZC registers at address 0x%02X",
               device_registers_[zc_addr].size(), zc_addr);
    };
    seed_zc(zc_address_, "2726ESP32ZC01", false);       // 0x60 — system zones 1-4
    // Secondary 0x61 only when a zone >4 is configured; otherwise it would be
    // discovered and commission zones 5-8 that have no sensors.
    if (zc_secondary_enabled_())
      seed_zc((uint8_t) (zc_address_ + 1), "2726ESP32ZC02", true);  // 0x61 — system zones 5-8
    else
      ESP_LOGI("InfinitESP", "No zones >4 configured — secondary ZC at 0x%02X not emulated",
               (uint8_t) (zc_address_ + 1));
  }

  // --- NIM registers ---
  // Seeds match the real SYSTXCCNIM01 byte-for-byte on every register we have
  // observed (issue #41 16 h capture, issue #55 3.85 h capture; PROTOCOL.md
  // "NIM (0x80)"). The real device's idle 0316/030E/3404/3405/0302 replies
  // are constants; 0316 mutates only via the 0305 demand mirror and the
  // defrost input; 0311's powered-hours BE16 ticks hourly.
  if (nim_enabled()) {
    // Register 0104 - Device info (120 bytes). Model is the real one so the
    // tstat recognizes the device (same rationale as the ZC seed); serial
    // follows the WWYY convention — week 40 2026, when NIM emulation first
    // became functional.
    {
      std::vector<uint8_t> data;
      data.reserve(120);
      pad_str(data, "EXCALIBUR NIM", 24);        // device (real NIM's own string)
      pad_str(data, "", 24);                       // location
      pad_str(data, __DATE__, 16);                  // software (build date)
      pad_str(data, "SYSTXCCNIM01", 20);           // model (real model)
      pad_str(data, "INFD-NIM-01", 12);             // reference
      pad_str(data, "4026ESP32NIM01", 24);          // serial
      store_register_(nim_address_, REG_DEVICE_INFO, data);
    }

    // Register 0316 - Status (15 bytes): idle all-zero except [10]=0x01.
    // [0]/[2] mirror the 0305 demand; [14] is the defrost input flag.
    {
      std::vector<uint8_t> data(NIM_STATUS_SIZE, 0);
      data[NIM_STATUS_CONST] = 0x01;
      store_register_(nim_address_, REG_NIM_STATUS, data);
    }

    // Register 0305 - Demand (12 bytes, tstat write): seed idle zeros so the
    // register exists for raw_register sensors before the first write.
    store_register_(nim_address_, REG_NIM_DEMAND, std::vector<uint8_t>(12, 0));

    // Register 0302 - descriptor (4 B). Byte-exact from the real NIM
    // (#55 capture: 1039 reads, all identical). Same 04 11 prefix as the
    // furnace's 0302: an IDU-class generic descriptor. The Touch generation
    // polls it standing every ~13 s; the UID01 never reads it.
    store_register_(nim_address_, REG_NIM_DESCRIPTOR, {0x04, 0x11, 0x00, 0x00});

    // Register 030D - Diagnostics (7 bytes, always zeros on the real device)
    store_register_(nim_address_, REG_NIM_DIAG, std::vector<uint8_t>(7, 0));

    // Register 030E - Config status (8 bytes). Byte-exact idle value from the
    // capture (byte 1 was 01 only while Furnace-Only was active; 45/46/53
    // stayed constant — settings, not live temperatures).
    {
      std::vector<uint8_t> data = {0x10, 0x00, 0x2D, 0x00, 0x2E, 0x00, 0x35, 0x00};
      store_register_(nim_address_, REG_NIM_CFG_STATUS, data);
    }

    // Registers 0310/0311 - counters (32 B each, IDU fault-table shape: the
    // 0x23/0x25 lead bytes match the furnace's 0310/0311). Captured 2026-10-20
    // (#55, 3.85 h idle): 0310 constant across 439 reads. 0311 constant
    // except the BE16 at [30..31], a powered-hours counter ticking exactly
    // hourly (23425 -> 23428 over the window, system idle: it counts NIM
    // powered time, not compressor runtime). Seed copies the captured bytes
    // but starts the hours counter at zero, then ticks it hourly like the
    // real device. Reboot resets it (no NVS), which reads as a young NIM.
    {
      const uint8_t cycles[32] = {0x23, 0x00, 0x94, 0xFA, 0x24, 0x00, 0x00, 0x61,
                                  0x28, 0x00, 0x18, 0xCE, 0x27, 0x00, 0x02, 0x27,
                                  0x3C, 0x00, 0x1D, 0xF0, 0x38, 0x00, 0x00, 0x13,
                                  0x90, 0x00, 0x00, 0x12, 0xB0, 0x00, 0x02, 0xE8};
      store_register_(nim_address_, REG_NIM_CYCLES,
                      std::vector<uint8_t>(cycles, cycles + sizeof(cycles)));
      const uint8_t runtime[32] = {0x25, 0x00, 0x0B, 0x69, 0x26, 0x00, 0x00, 0x01,
                                   0x2A, 0x00, 0x00, 0x50, 0x29, 0x00, 0x00, 0x85,
                                   0x3D, 0x00, 0x00, 0x00, 0x3A, 0x00, 0x00, 0x00,
                                   0x3B, 0x00, 0x00, 0x00, 0x2C, 0x02, 0x00, 0x00};
      store_register_(nim_address_, REG_NIM_RUNTIME,
                      std::vector<uint8_t>(runtime, runtime + sizeof(runtime)));
    }
    set_interval("nim_runtime_hours", 60UL * 60UL * 1000UL, [this]() {
      const auto *data = get_register(nim_address_, REG_NIM_RUNTIME);
      if (data == nullptr || data->size() != 32)
        return;
      uint16_t hours = ((*data)[30] << 8) | (*data)[31];
      if (hours == 0xFFFF)
        return;
      hours++;
      std::vector<uint8_t> copy = *data;
      copy[30] = hours >> 8;
      copy[31] = hours & 0xFF;
      store_register_(nim_address_, REG_NIM_RUNTIME, copy);
      notify_entities_(nim_address_, REG_NIM_RUNTIME);
    });

    // Register 3404 - Heartbeat (1 byte) and 3405 - Presence (3 bytes):
    // the table-34 handshake shared with the ZC.
    store_register_(nim_address_, REG_ZC_HEARTBEAT, {0x00});
    store_register_(nim_address_, REG_ZC_PRESENCE, {0x00, 0x00, 0x00});

    // REG_NIM_CONFIG (031C) is intentionally NOT seeded: the real NIM never
    // answers reads of it (handle_read_request_ stays silent), so a seed would
    // be dead data. Writes are accepted and stored by the write handler.

    ESP_LOGI("InfinitESP", "Initialized %d NIM registers at address 0x%02X",
             device_registers_[nim_address_].size(), nim_address_);
  }
}

bool InfinitESPComponent::bus_uses_celsius() const {
  switch (temperature_unit_) {
    case TemperatureUnit::CELSIUS:   return true;
    case TemperatureUnit::FAHRENHEIT: return false;
    case TemperatureUnit::AUTO:
      // Prefer the authoritative metric-units flag from 3B06 (sam emulated) or
      // 3B05 (sam not emulated) — data[1]: 0=English/°F, 1=Metric/°C. Falls back
      // to the zone-temp heuristic only before the first authoritative read.
      if (metric_units_known_)
        return metric_units_;
      return bus_celsius_detected_;
  }
  return false;  // unreachable
}

float InfinitESPComponent::bus_temp_to_celsius(float bus_value) const {
  if (bus_uses_celsius())
    return bus_value;  // already °C
  return (bus_value - 32.0f) * (5.0f / 9.0f);  // °F → °C
}

float InfinitESPComponent::celsius_to_bus_temp(float celsius) const {
  if (bus_uses_celsius())
    return celsius;  // bus wants °C
  return celsius * (9.0f / 5.0f) + 32.0f;  // °C → °F
}

float InfinitESPComponent::comfort_byte_to_celsius(uint8_t raw) const {
  if (bus_uses_celsius())
    return (float) raw / 2.0f;  // half-degree °C
  // °F mode: raw is whole °F, convert to °C
  return ((float) raw - 32.0f) * (5.0f / 9.0f);
}

bool InfinitESPComponent::comfort_refine_setpoints(uint8_t zone, uint8_t heat_bus, uint8_t cool_bus,
                                                   bool holding, float *heat_c, float *cool_c) const {
  // Wire-proven 2026-10-13 (issue #49): wall set 21.5 °C -> 400A MANUAL cool
  // raw 43 (°C×2) + hold, while 3B03 serves 22. The row is the truth; 3B03 is
  // the rounded view. See PROTOCOL units section for the generation split.
  if (!bus_uses_celsius())
    return false;
  auto *row = get_register(ADDR_THERMOSTAT, comfort_reg_for_zone(zone));
  if (!row || row->size() < COMFORT_ACTIVITY_COUNT * COMFORT_ENTRY_SIZE)
    return false;
  float sp_ht = setpoint_to_celsius(heat_bus);
  float sp_cl = setpoint_to_celsius(cool_bus);
  // Adjacent halves share one rounded 3B03 byte (21.5 and 22.0 both round to
  // 22), so agreement is checked against the rounding band, not equality.
  static const float BAND = 0.75f;
  // Manual first while holding (live override values live there); otherwise
  // schedule activities in index order, manual excluded.
  const uint8_t order[COMFORT_ACTIVITY_COUNT] = {COMFORT_MANUAL, COMFORT_HOME, COMFORT_AWAY,
                                                 COMFORT_SLEEP, COMFORT_WAKE};
  for (uint8_t i = 0; i < COMFORT_ACTIVITY_COUNT; i++) {
    uint8_t a = order[i];
    if (a == COMFORT_MANUAL && !holding)
      continue;
    uint8_t base = a * COMFORT_ENTRY_SIZE;
    float ht_c = comfort_byte_to_celsius((*row)[base + 0]);
    float cl_c = comfort_byte_to_celsius((*row)[base + 1]);
    if (fabsf(ht_c - sp_ht) <= BAND && fabsf(cl_c - sp_cl) <= BAND) {
      *heat_c = ht_c;
      *cool_c = cl_c;
      ESP_LOGD("InfinitESP", "Zone %d setpoint refined from activity %u: %.1f/%.1f °C",
               zone, a, ht_c, cl_c);
      return true;
    }
  }
  return false;
}

float InfinitESPComponent::vacation_byte_to_celsius(uint8_t raw) const {
  // 4012 vacation bytes: °C×2 in °C mode, whole °F otherwise (verified
  // 2026-06-14 F/C register diff). Same math as comfort rows — see the header
  // comment for why this stays a separate function.
  if (bus_uses_celsius())
    return (float) raw / 2.0f;
  return ((float) raw - 32.0f) * (5.0f / 9.0f);
}

uint8_t InfinitESPComponent::celsius_to_comfort_byte(float celsius) const {
  if (bus_uses_celsius())
    return (uint8_t) roundf(celsius * 2.0f);  // °C → half-degree
  return (uint8_t) roundf(celsius * (9.0f / 5.0f) + 32.0f);  // °C → °F
}

float InfinitESPComponent::setpoint_to_celsius(uint8_t raw) const {
  if (bus_uses_celsius())
    return (float) raw;  // whole °C
  return ((float) raw - 32.0f) * (5.0f / 9.0f);  // °F → °C
}

uint8_t InfinitESPComponent::celsius_to_setpoint(float celsius) const {
  if (bus_uses_celsius())
    return (uint8_t) roundf(celsius);  // whole °C
  return (uint8_t) roundf(celsius * (9.0f / 5.0f) + 32.0f);  // °C → °F
}

void InfinitESPComponent::cache_wifi_credentials_(const std::string &ssid, const std::string &password) {
  if (ssid.empty())
    return;

  // Only write to NVS if credentials have changed
  if (ssid == cached_wifi_ssid_ && password == cached_wifi_password_) {
    ESP_LOGD("InfinitESP", "WiFi cache unchanged (SSID=%s)", ssid.c_str());
    return;
  }

  cached_wifi_ssid_ = ssid;
  cached_wifi_password_ = password;
  wifi_cache_dirty_ = true;

  CachedWifi cached{};
  strncpy(cached.ssid, ssid.c_str(), sizeof(cached.ssid) - 1);
  strncpy(cached.password, password.c_str(), sizeof(cached.password) - 1);

  if (wifi_pref_.save(&cached)) {
    global_preferences->sync();
    ESP_LOGI("InfinitESP", "Cached WiFi credentials: SSID=%s (saved to NVS)", ssid.c_str());
  } else {
    ESP_LOGW("InfinitESP", "Failed to save WiFi credentials to NVS");
  }
}

void InfinitESPComponent::inject_cached_wifi_() {
  if (cached_wifi_ssid_.empty())
    return;

#ifdef USE_WIFI
  auto *wifi = wifi::global_wifi_component;
  if (wifi == nullptr)
    return;

  if (wifi->is_connected()) {
    ESP_LOGD("InfinitESP", "WiFi already connected, skipping cached credential injection");
    return;
  }

  ESP_LOGI("InfinitESP", "Injecting cached WiFi credentials: SSID=%s (WiFi not connected)",
           cached_wifi_ssid_.c_str());
  wifi->save_wifi_sta(cached_wifi_ssid_, cached_wifi_password_);
#else
  ESP_LOGD("InfinitESP", "WiFi component not available, cannot inject cached credentials");
#endif
}

void InfinitESPComponent::update_status_led_() {
  // Skip if no status LED is configured at all
#if !defined(USE_INFINITESP_STATUS_LED_PIN) && !defined(USE_INFINITESP_STATUS_LIGHT)
  return;
#else
  // Determine subsystem states
  bool wifi_connected = false;
#ifdef USE_WIFI
  wifi_connected = wifi::global_wifi_component != nullptr &&
                   wifi::global_wifi_component->is_connected();
#endif

  // Sequential: bus first, then wifi. LED shows which step we're stuck on.
  StatusLedState new_state = StatusLedState::BUS_NOT_READY;
  if (bus_online_ && wifi_connected)
    new_state = StatusLedState::ALL_GOOD;
  else if (bus_online_)
    new_state = StatusLedState::WIFI_NOT_READY;
  // else: bus not ready, regardless of wifi state

  uint32_t now = millis();

  // --- Pin mode: simple digital on/off ---
#ifdef USE_INFINITESP_STATUS_LED_PIN
  if (status_led_gpio_ != nullptr) {
    bool target = false;

    switch (new_state) {
      case StatusLedState::ALL_GOOD:
        target = true;  // solid on
        break;
      case StatusLedState::WIFI_NOT_READY:
        // Fast blink: 250ms period
        target = ((now / 250) % 2) == 0;
        break;
      case StatusLedState::BUS_NOT_READY:
        // Slow blink: 1s period
        target = ((now / 1000) % 2) == 0;
        break;
    }

    if (target != status_led_physical_) {
      status_led_physical_ = target;
      status_led_gpio_->digital_write(target);
    }
  }
#endif

  // --- Light mode: ESPHome light API with RGB support ---
#ifdef USE_INFINITESP_STATUS_LIGHT
  if (status_light_ != nullptr) {
    bool state_changed = (new_state != status_led_state_);

    // For solid states, throttle to 500ms. For blink states, update every 100ms.
    if (state_changed || (new_state == StatusLedState::BUS_NOT_READY)) {
      if (!state_changed && (now - status_light_last_update_ < 100))
        return;
    } else {
      if (now - status_light_last_update_ < 500)
        return;
    }

    switch (new_state) {
      case StatusLedState::ALL_GOOD:
        // Solid green — everything connected
        if (state_changed) {
          if (status_light_has_rgb_) {
            status_light_->turn_on()
                .set_color_mode(light::ColorMode::RGB)
                .set_rgb(0.0f, 1.0f, 0.0f)
                .set_brightness(0.32f)
                .set_transition_length_if_supported(500)
                .perform();
          } else {
            status_light_->turn_on()
                .set_brightness(0.32f)
                .set_transition_length_if_supported(500)
                .perform();
          }
        }
        break;

      case StatusLedState::WIFI_NOT_READY:
        // Blue blink — bus up, wifi not connected
        if (status_light_has_rgb_) {
          bool phase = ((now / 500) % 2) == 0;
          if (phase) {
            status_light_->turn_on()
                .set_color_mode(light::ColorMode::RGB)
                .set_rgb(0.0f, 0.4f, 1.0f)
                .set_brightness(0.32f)
                .set_transition_length_if_supported(200)
                .perform();
          } else {
            status_light_->turn_off()
                .set_transition_length_if_supported(200)
                .perform();
          }
        } else {
          bool phase = ((now / 250) % 2) == 0;
          if (phase) {
            status_light_->turn_on().set_brightness(0.32f).perform();
          } else {
            status_light_->turn_off().perform();
          }
        }
        break;

      case StatusLedState::BUS_NOT_READY:
        // Yellow blink — bus not fully online yet
        if (status_light_has_rgb_) {
          bool phase = ((now / 1000) % 2) == 0;
          if (phase) {
            status_light_->turn_on()
                .set_color_mode(light::ColorMode::RGB)
                .set_rgb(1.0f, 0.8f, 0.0f)
                .set_brightness(0.32f)
                .set_transition_length_if_supported(300)
                .perform();
          } else {
            status_light_->turn_off()
                .set_transition_length_if_supported(300)
                .perform();
          }
        } else {
          bool phase = ((now / 1000) % 2) == 0;
          if (phase) {
            status_light_->turn_on().set_brightness(0.32f).perform();
          } else {
            status_light_->turn_off().perform();
          }
        }
        break;
    }

    status_led_state_ = new_state;
    status_light_last_update_ = now;
  }
#endif

  status_led_state_ = new_state;
#endif  // has at least one status LED mode
}

// --- Bus Traffic Capture ---

// Privacy redaction for the JSONL stream and REPORT?. Two classes:
//
// Dropped outright: registers whose entire payload is credentials or
// dealer PII. Frames are never offered to the stream and entries do not
// appear in REPORT? regs[]/writes[] - an all-null row carries no signal.
//
// Serial-masked: registers that are mostly public (names, models, config
// tables) but embed install-identifying serials. The first four serial
// bytes survive - Carrier serials lead with the WWYY week+year of
// manufacture, which diagnostics want - and the rest of the serial region
// masks to '*' (0x2A), preserving length and layout. The raw TCP tap
// (2373/4242) is NOT redacted; it stays the maintainer/bench tool,
// documented as containing credentials.
static bool register_is_dropped_(uint16_t reg) {
  switch (reg) {
    case REG_TSTAT_WIFI:            // 0x4608: SSID, password, hostname, MAC
    case 0x4609:                    // cloud endpoint config
    case 0x460A:                    // dealer name, phone, license
    case REG_TSTAT_WIFI_PROFILES:   // 0x460B: stored WiFi profiles (passwords)
    case REG_TSTAT_WIFI_SCAN:       // 0x460C: live WiFi scan results
      return true;
    default:
      return false;
  }
}

// Serial regions as register-relative [start, end) byte ranges with the
// number of leading bytes kept. 0104 carries two serial fields (offsets 84
// and 96; live-confirmed on tstat/furnace/ODU captures where both hold
// WWYY-prefixed serials). 060A carries two 16-byte option-board serials at
// 0 and 16 (Sanhua). Regions beyond the payload length are ignored.
struct SerialRegion {
  uint16_t reg;
  size_t start;
  size_t keep;
  size_t end;
};
static const SerialRegion SERIAL_REGIONS[] = {
    {REG_DEVICE_INFO, 84, 4, 96},    // component serial: keep WWYY prefix
    {REG_DEVICE_INFO, 96, 4, 120},   // device serial: keep WWYY prefix
    {0x060A, 0, 4, 32},              // option-board serials
};

static bool register_has_serials_(uint16_t reg) {
  for (const auto &sr : SERIAL_REGIONS)
    if (sr.reg == reg)
      return true;
  return false;
}

// Mask serial suffixes in a payload copy ('*' bytes, length-preserving).
static void redact_serial_regions_(uint16_t reg, uint8_t *data, size_t len) {
  for (const auto &sr : SERIAL_REGIONS) {
    if (sr.reg != reg)
      continue;
    size_t from = std::min(sr.start + sr.keep, len);
    size_t to = std::min(sr.end, len);
    for (size_t i = from; i < to; i++)
      data[i] = '*';
  }
}

// Serials redact in place for REPORT? dev entries: keep the first four
// characters (the WWYY manufacture week/year), mask the rest, length
// preserved.
static void redact_serial_(char *s) {
  for (size_t i = 4, n = strlen(s); i < n; i++)
    s[i] = '*';
}

void InfinitESPComponent::log_traffic_(uint8_t src, uint8_t dst, uint8_t func, uint16_t reg_key,
                                         const std::vector<uint8_t> &payload) {
  TrafficKey key{src, dst, func, reg_key};
  auto &entry = traffic_log_[key];
  entry.count++;
  entry.last_payload = payload;
  entry.last_seen_ms = millis();

  // JSONL stream: one line per dispatched frame (RX post-validate, TX at
  // transmit). Dropped registers (credentials/dealer PII) are never offered.
  // Serial-bearing registers get a masked copy: serial prefixes kept (WWYY
  // manufacture date derivable), suffixes starred. The data field is the
  // register bytes (payload after [idx, table, row]).
  if (frame_sink_ != nullptr && payload.size() >= 3 && !register_is_dropped_(reg_key)) {
    const uint8_t *data = payload.data() + 3;
    size_t dlen = payload.size() - 3;
    uint8_t masked[128];
    if (register_has_serials_(reg_key) && dlen > 0) {
      dlen = std::min(dlen, sizeof(masked));
      memcpy(masked, payload.data() + 3, dlen);
      redact_serial_regions_(reg_key, masked, dlen);
      data = masked;
    }
    frame_sink_->offer_frame(entry.last_seen_ms, src, dst, func, reg_key, data, dlen);
  }

  // Capture write frames for protocol analysis
  if (func == FUNC_WRITE) {
    write_captures_.push_back({src, dst, reg_key, payload});
    if (write_captures_.size() > WRITE_CAPTURE_MAX)
      write_captures_.pop_front();
  }
}

// Emit a JSON string literal (with surrounding quotes) via write_fn, escaping every byte
// that would break the JSON or the transport: ", \, control chars, and any non-ASCII
// byte. Non-ASCII bytes (including 0xFF, which is telnet IAC on the ASCII socket) become
// \u00XX, so the output is pure ASCII and always valid JSON. Batched through a small
// stack buffer. No heap allocation.
static void emit_json_string_(void (*write_fn)(const uint8_t *, size_t, void *), void *ctx, const char *s) {
  char esc[40];
  size_t m = 0;
  auto flush = [&]() { if (m) { write_fn((const uint8_t *) esc, m, ctx); m = 0; } };
  auto put = [&](char c) {
    if (m == sizeof(esc)) flush();
    esc[m++] = c;
  };

  write_fn((const uint8_t *) "\"", 1, ctx);
  if (s) {
    for (; *s; ++s) {
      unsigned char c = (unsigned char) *s;
      if (c == '"' || c == '\\') {
        put('\\');
        put((char) c);
      } else if (c < 0x20 || c >= 0x7f) {
        put('\\');
        put('u');
        put('0');
        put('0');
        put("0123456789ABCDEF"[c >> 4]);
        put("0123456789ABCDEF"[c & 0x0F]);
      } else {
        put((char) c);
      }
    }
  }
  flush();
  write_fn((const uint8_t *) "\"", 1, ctx);
}

void InfinitESPComponent::stream_bus_report_(void (*write_fn)(const uint8_t *, size_t, void *), void *ctx) {
  // Stream a JSON diagnostic report via a write callback (UART/TCP socket).
  // Uses only a 256-byte stack buffer — no heap allocation regardless of report size.
  // Full register hex dumps, no truncation.
  auto emit = [&](const char *s) { write_fn((const uint8_t *)s, strlen(s), ctx); };
  char buf[256];
  int n;
  // snprintf truncates at sizeof(buf) - 1 but returns the untruncated length,
  // so never hand write_fn more than the buffer holds.
  auto emit_buf = [&](int len) {
    write_fn((const uint8_t *) buf, std::min(len, (int) sizeof(buf) - 1), ctx);
  };

  // Report metadata, in two parts. The single call outgrew the buffer once
  // the frame counters reached seven digits.
  n = snprintf(buf, sizeof(buf),
    "{\"fw\":\"InfinitESP 0.1\",\"ver\":\"%s\",\"up\":%u,\"bus\":\"%s\","
    "\"sam\":\"%02X\",\"zc\":\"%02X\","
    "\"temp_unit\":\"%s\",\"temp_cfg\":\"%s\",",
    INFINITESP_VERSION, (unsigned)(millis()/1000), bus_online_?"on":"off",
    sam_address_, zc_address_,
    bus_uses_celsius() ? "C" : "F",
    temperature_unit_ == TemperatureUnit::AUTO ? "auto" : temperature_unit_ == TemperatureUnit::CELSIUS ? "C" : "F");
  emit_buf(n);
  n = snprintf(buf, sizeof(buf),
    "\"rx\":%u,\"tx\":%u,\"crc\":%u,\"ing\":%u,\"rsync\":%u,\"exp\":%u,\"got\":%u,\"to\":%u,\"ack\":%u,"
    "\"hwm\":%u,\"ovf\":%u,\"prg\":%u,\"pp\":%u",
    (unsigned)diag_frames_parsed_, (unsigned)diag_tx_seq_,
    (unsigned)diag_crc_fail_, (unsigned)diag_ingress_drop_, (unsigned)diag_resync_,
    (unsigned)diag_reply_expected_,
    (unsigned)diag_reply_received_, (unsigned)diag_reply_timeout_, (unsigned)diag_ack_consumed_,
    (unsigned)diag_uart_hwm_, (unsigned)diag_uart_overflow_events_,
    (unsigned)diag_poll_purged_, (unsigned)pending_polls_.size());
  emit_buf(n);

  // Devices
  emit(",\"dev\":[");
  bool first = true;
  for (auto &akv : device_registers_) {
    auto it = akv.second.find(REG_DEVICE_INFO);
    if (it == akv.second.end()) {
      // Identity fallback: some thermostats never poll the ODU's 0104 (issue
      // #21 — the ODU vanished from REPORT dev); the 3E family serves model
      // and serial at 3E08/3E09 instead. Synthesize the entry so the ODU is
      // visible with model+serial. Name "ODU" distinguishes it from 0104
      // device names (e.g. "VAR SPD COMP VERSION").
      if ((akv.first >> 4) != CLASS_OUTDOOR_UNIT)
        continue;
      auto m = akv.second.find(REG_ODU_3E_MODEL);
      auto s = akv.second.find(REG_ODU_3E_SERIAL);
      if (m == akv.second.end() || s == akv.second.end())
        continue;
      char model[17] = {}, serial[17] = {};
      memcpy(model, m->second.data(), std::min((size_t) 16, m->second.size()));
      memcpy(serial, s->second.data(), std::min((size_t) 16, s->second.size()));
      for (int i = 15; i >= 0 && (model[i] == ' ' || model[i] == 0); i--) model[i] = 0;
      for (int i = 15; i >= 0 && (serial[i] == ' ' || serial[i] == 0); i--) serial[i] = 0;
      redact_serial_(serial);
      n = snprintf(buf, sizeof(buf), "%s{\"address\":\"%02X\",\"name\":\"ODU\",\"model\":",
                   first ? "" : ",", akv.first);
      emit_buf(n);
      emit_json_string_(write_fn, ctx, model);
      emit(",\"serial\":");
      emit_json_string_(write_fn, ctx, serial);
      emit("}");
      first = false;
      continue;
    }
    auto &d = it->second;
    char name[25] = {}, model[21] = {}, serial[25] = {};
    memcpy(name, d.data(), std::min((size_t)24, d.size()));
    if (d.size() > 64) memcpy(model, d.data()+64, std::min((size_t)20, d.size()-64));
    if (d.size() > 96) memcpy(serial, d.data()+96, std::min((size_t)24, d.size()-96));
    for (int i=23; i>=0 && name[i]==' '; i--) name[i]=0;
    for (int i=19; i>=0 && model[i]==' '; i--) model[i]=0;
    for (int i=23; i>=0 && serial[i]==' '; i--) serial[i]=0;
    redact_serial_(serial);
    n = snprintf(buf, sizeof(buf), "%s{\"address\":\"%02X\",\"name\":", first?"":",", akv.first);
    emit_buf(n);
    emit_json_string_(write_fn, ctx, name);
    emit(",\"model\":");
    emit_json_string_(write_fn, ctx, model);
    emit(",\"serial\":");
    emit_json_string_(write_fn, ctx, serial);
    emit("}");
    first = false;
  }
  emit("]");

  // Traffic summary
  emit(",\"traffic\":[");
  first = true;
  for (auto &kv : traffic_log_) {
    auto &key = kv.first;
    auto &entry = kv.second;
    const char *fn = key.func==FUNC_READ?"R":key.func==FUNC_REPLY?"P":key.func==FUNC_WRITE?"W":"E";
    n = snprintf(buf, sizeof(buf), "%s\"%02X>%02X %s %04X x%u\"",
             first?"":",", key.src, key.dst, fn, key.reg_key, (unsigned)entry.count);
    emit_buf(n);
    first = false;
  }
  emit("]");

  // Learned table names (from 0xNN01 probes as ADDR_FAKESAM)
  emit(",\"tables\":[");
  first = true;
  for (const auto &kv : table_names_) {
    n = snprintf(buf, sizeof(buf), "%s{\"address\":\"%02X\",\"table\":\"%02X\",\"name\":",
             first ? "" : ",", kv.first.first, kv.first.second);
    emit_buf(n);
    emit_json_string_(write_fn, ctx, kv.second.c_str());
    emit("}");
    first = false;
  }
  emit("]");

  // Dropped targets (poll_backoff_): explains why fault/vacation/wifi
  // entities sit at no-data on pre-cloud UIZ/UID installs (they serve no
  // 4xxx tables).
  emit(",\"dropped\":[");
  first = true;
  for (const auto &kv : poll_backoff_) {
    if (!kv.second.dropped)
      continue;
    n = snprintf(buf, sizeof(buf), "%s{\"address\":\"%02X\",\"reg\":\"%04X\"}",
             first ? "" : ",", kv.first.first, kv.first.second);
    emit_buf(n);
    first = false;
  }
  for (const auto &key : discovery_backoff_) {
    n = snprintf(buf, sizeof(buf), "%s{\"address\":\"%02X\",\"table\":\"%02X\"}",
             first ? "" : ",", key.first, key.second);
    emit_buf(n);
    first = false;
  }
  emit("]");
  emit(",\"writes\":[");
  first = true;
  for (auto &wc : write_captures_) {
    if (register_is_dropped_(wc.reg_key))
      continue;
    const uint8_t *hex_src = wc.payload.data();
    size_t hex_len = wc.payload.size();
    uint8_t masked[128];
    if (register_has_serials_(wc.reg_key) && hex_len > 3) {
      hex_len = std::min(hex_len, sizeof(masked));
      memcpy(masked, wc.payload.data(), hex_len);
      // Serial offsets are register-relative; the write payload carries the
      // [idx, table, row] header first.
      redact_serial_regions_(wc.reg_key, masked + 3, hex_len - 3);
      hex_src = masked;
    }
    n = snprintf(buf, sizeof(buf), "%s{\"src\":\"%02X\",\"dst\":\"%02X\",\"reg\":\"%04X\",\"hex\":\"",
             first?"":",", wc.src, wc.dst, wc.reg_key);
    emit_buf(n);
    for (size_t i = 0; i < hex_len; i++) {
      n = snprintf(buf, sizeof(buf), "%02X", hex_src[i]);
      emit_buf(n);
    }
    emit("\"}");
    first = false;
  }
  emit("]");

  // Hold-command audit ring (Q13). Oldest first, capped at HOLD_EVENT_MAX.
  emit(",\"hold_events\":[");
  first = true;
  for (auto &he : hold_events_) {
    n = snprintf(buf, sizeof(buf),
             "%s{\"ms\":%" PRIu32 ",\"zone\":%u,\"min\":%u,\"src\":\"%s\"}",
             first ? "" : ",", he.ms, he.zone, he.minutes, he.source);
    emit_buf(n);
    first = false;
  }
  emit("]");

  // Diagnostic write audit (REG!). Every accepted arbitrary write, newest
  // last, capped at DIAG_AUDIT_MAX; acked flips when the bare-[00] ACK lands.
  emit(",\"diag_writes\":[");
  first = true;
  for (auto &da : diag_audit_) {
    n = snprintf(buf, sizeof(buf),
             "%s{\"ms\":%" PRIu32 ",\"reg\":\"%04X\",\"dst\":\"%02X\",\"from\":\"93\",\"acked\":%s,\"src\":\"REG!\"}",
             first ? "" : ",", da.ms, da.reg, da.dst, da.acked ? "true" : "false");
    emit_buf(n);
    first = false;
  }
  emit("]");

  // Register dump — full hex. Dropped registers emit no row; serial-bearing
  // registers keep their row with serial suffixes starred in the hex
  // (2A2A..., length and layout preserved).
  emit(",\"regs\":[");
  first = true;
  for (auto &akv : device_registers_) {
    for (auto &rkv : akv.second) {
      if (register_is_dropped_(rkv.first))
        continue;
      const uint8_t *hex_src = rkv.second.data();
      size_t hex_len = rkv.second.size();
      uint8_t masked[128];
      if (register_has_serials_(rkv.first) && hex_len > 0) {
        hex_len = std::min(hex_len, sizeof(masked));
        memcpy(masked, rkv.second.data(), hex_len);
        redact_serial_regions_(rkv.first, masked, hex_len);
        hex_src = masked;
      }
      n = snprintf(buf, sizeof(buf),
               "%s{\"address\":\"%02X\",\"register\":\"%04X\",\"length\":%u,\"data\":\"",
               first?"":",", akv.first, rkv.first, (unsigned)rkv.second.size());
      emit_buf(n);
      for (size_t i = 0; i < hex_len; i++) {
        char hex[3];
        hex[0] = "0123456789ABCDEF"[hex_src[i] >> 4];
        hex[1] = "0123456789ABCDEF"[hex_src[i] & 0x0F];
        write_fn((const uint8_t *)hex, 2, ctx);
      }
      emit("\"}");
      first = false;
    }
  }
  emit("]}\r\n");
}

// --- NIM Emulation ---

void InfinitESPComponent::set_nim_defrost_sensor(binary_sensor::BinarySensor *s) {
  s->add_on_state_callback([this](bool state) { this->on_nim_defrost_input_(state); });
}

void InfinitESPComponent::on_nim_defrost_input_(bool state) {
  if (!nim_enabled())
    return;
  // Byte 14 of 0316. update_nim_status_byte_ notifies entities; fire the
  // on_defrost trigger only on an actual change (a template sensor's initial
  // false publish must not fire).
  if (update_nim_status_byte_(NIM_STATUS_DEFROST, state ? 0x01 : 0x00))
    nim_defrost_trigger_.trigger(state);
}

bool InfinitESPComponent::update_nim_status_byte_(uint8_t offset, uint8_t value) {
  const auto *data = get_register(nim_address_, REG_NIM_STATUS);
  if (!data || data->size() != NIM_STATUS_SIZE || offset >= NIM_STATUS_SIZE)
    return false;
  if ((*data)[offset] == value)
    return false;
  std::vector<uint8_t> new_data = *data;
  new_data[offset] = value;
  store_register_(nim_address_, REG_NIM_STATUS, new_data);
  notify_entities_(nim_address_, REG_NIM_STATUS);
  return true;
}

void InfinitESPComponent::handle_nim_demand_write_(const std::vector<uint8_t> &data) {
  // 0305 payload: [0] heat stage, [2] cool stage (observed 0/1 heat, 0/1/2
  // cool — stage-2 cool was commanded on a 1-stage HP, so the mirror is the
  // demand, not equipment actuals). Guarded short writes: mirror the bytes
  // that exist.
  if (data.size() > NIM_STATUS_HEAT) {
    uint8_t heat = data[NIM_STATUS_HEAT];
    if (update_nim_status_byte_(NIM_STATUS_HEAT, heat) || nim_last_heat_ < 0) {
      nim_last_heat_ = heat;
      ESP_LOGI("InfinitESP", "NIM demand: heat stage %u", heat);
      nim_heat_stage_trigger_.trigger((int) heat);
    }
  }
  if (data.size() > NIM_STATUS_COOL) {
    uint8_t cool = data[NIM_STATUS_COOL];
    if (update_nim_status_byte_(NIM_STATUS_COOL, cool) || nim_last_cool_ < 0) {
      nim_last_cool_ = cool;
      ESP_LOGI("InfinitESP", "NIM demand: cool stage %u", cool);
      nim_cool_stage_trigger_.trigger((int) cool);
    }
  }
  notify_entities_(nim_address_, REG_NIM_DEMAND);
}

void InfinitESPComponent::observe_nim_frame_(uint8_t addr, uint16_t reg_key, const std::vector<uint8_t> &data) {
  // Store first so raw_register sensors / entity readback see the frame
  // regardless of trigger wiring (the register store is address-keyed, so a
  // second class-8 device simply gets its own namespace — dual-ZC style).
  store_register_(addr, reg_key, data);

  auto fire_changed = [&](uint8_t offset, int8_t &last, Trigger<int> *trig,
                          const char *what) {
    if (data.size() > offset) {
      uint8_t value = data[offset];
      if (last < 0 || (int8_t) value != last) {
        last = (int8_t) value;
        ESP_LOGI("InfinitESP", "NIM %02X observed: %s -> %u", addr, what, value);
        trig->trigger((int) value);
      }
    }
  };

  if (reg_key == REG_NIM_DEMAND) {
    // tstat->NIM standing write, ~10 s cadence: [0] heat stage, [2] cool.
    fire_changed(NIM_STATUS_HEAT, nim_last_heat_, &nim_heat_stage_trigger_, "heat stage");
    fire_changed(NIM_STATUS_COOL, nim_last_cool_, &nim_cool_stage_trigger_, "cool stage");
  } else if (reg_key == REG_NIM_STATUS) {
    // NIM->tstat status reply: mirrors demand at [0]/[2] and carries the
    // defrost input at [14]. Diffs run independently of the demand path;
    // whichever frame arrives first wins the first-fire (last_* < 0).
    fire_changed(NIM_STATUS_HEAT, nim_last_heat_, &nim_heat_stage_trigger_, "heat stage");
    fire_changed(NIM_STATUS_COOL, nim_last_cool_, &nim_cool_stage_trigger_, "cool stage");
    if (data.size() > NIM_STATUS_DEFROST) {
      uint8_t defrost = data[NIM_STATUS_DEFROST] ? 1 : 0;
      if (nim_last_defrost_ < 0 || (int8_t) defrost != nim_last_defrost_) {
        nim_last_defrost_ = (int8_t) defrost;
        ESP_LOGI("InfinitESP", "NIM %02X observed: defrost -> %u", addr, defrost);
        nim_defrost_trigger_.trigger(defrost != 0);
      }
    }
  }

  notify_entities_(addr, reg_key);
}

// --- ZC Zone Temperature Management ---

void InfinitESPComponent::set_zc_temperature_sensor(uint8_t zone, sensor::Sensor *s) {
  if (zone < 2 || zone > 8) return;
  zc_zones_[zone].temp_sensor = s;
  s->add_on_state_callback([this, zone](float value) {
    this->on_zc_sensor_update_(zone, value);
  });
}

void InfinitESPComponent::set_zc_staleness_timeout(uint8_t zone, uint32_t timeout_ms) {
  if (zone < 2 || zone > 8) return;
  zc_zones_[zone].staleness_timeout_ms = timeout_ms;
}

bool InfinitESPComponent::zc_unit_is_fahrenheit_(const ZCZoneConfig &slot) const {
  switch (slot.sensor_unit) {
    case 1: return false;  // explicit °C
    case 2: return true;   // explicit °F
    default: return !bus_uses_celsius();  // inherit from bus
  }
}

void InfinitESPComponent::register_zc_thermistor_(ZCZoneConfig &slot, uint8_t tlv_id, sensor::Sensor *s) {
  slot.temp_sensor = s;
  s->add_on_state_callback([this, &slot, tlv_id](float value) {
    this->on_zc_thermistor_update_(slot, tlv_id, value);
  });
}

void InfinitESPComponent::set_zc_lat_sensor(sensor::Sensor *s) {
  register_zc_thermistor_(zc_lat_, ZC_ID_LAT, s);
}

void InfinitESPComponent::set_zc_hpt_sensor(sensor::Sensor *s) {
  register_zc_thermistor_(zc_hpt_, ZC_ID_HPT, s);
}

void InfinitESPComponent::on_zc_thermistor_update_(ZCZoneConfig &slot, uint8_t tlv_id, float value) {
  if (std::isnan(value))
    return;

  // Convert to °F: respect sensor_unit setting, default inherits from bus
  bool is_f = zc_unit_is_fahrenheit_(slot);
  float temp_f = is_f ? value : (value * 9.0f / 5.0f + 32.0f);

  // Wide sanity band (-40..250 °F) covers any real HVAC thermistor (supply air
  // can exceed the 40-99°F indoor band used for zones). Out of band almost
  // always means a sensor_unit misconfiguration (e.g. a °F sensor treated as °C
  // lands at 300°F+). Per the thermistor contract, an untrustworthy reading is
  // treated as unavailable: revert the entry to not-installed immediately.
  if (temp_f < ZC_THERMISTOR_MIN_F || temp_f > ZC_THERMISTOR_MAX_F) {
    ESP_LOGE("InfinitESP", "ZC %02X out of range: %.1f°F (from %.2f%s). Reverting to "
             "not-installed. Check sensor_unit config.",
             tlv_id, temp_f, value, is_f ? "F" : "C");
    slot.last_sensor_value = NAN;
    write_zc_temp_entry_(zc_address_, tlv_id, 0.0f, false);
    return;
  }

  slot.last_sensor_value = value;
  slot.last_sensor_update_ms = millis();
  ESP_LOGD("InfinitESP", "ZC %02X sensor: %.2f°%s → %.2f°F",
           tlv_id, value, is_f ? "F" : "C", temp_f);
  write_zc_temp_entry_(zc_address_, tlv_id, temp_f, true);
}

void InfinitESPComponent::write_zc_temp_entry_(uint8_t zc_addr, uint8_t tlv_id, float temp_f, bool present) {
  if (!zc_enabled())
    return;

  auto *data = get_register(zc_addr, REG_ZC_ZONE_STATUS);
  if (!data || data->size() != 24)
    return;

  // uint16 BE: °F × 16 when present; 0x0000 when not-installed
  uint16_t raw = present ? (uint16_t)(temp_f * ZC_TEMP_SCALE + 0.5f) : 0x0000;
  uint8_t tag = present ? ZC_0302_TAG_PRESENT : 0x04;
  uint8_t hi = (raw >> 8) & 0xFF;
  uint8_t lo = raw & 0xFF;

  // Scan the six TLV entries [tag, id, hi, lo] for our id, write in place.
  for (uint8_t e = 0; e + 3 < 24; e += 4) {
    if ((*data)[e + 1] != tlv_id)
      continue;
    if ((*data)[e] == tag && (*data)[e + 2] == hi && (*data)[e + 3] == lo)
      return;  // no change
    std::vector<uint8_t> new_data = *data;
    new_data[e] = tag;
    new_data[e + 2] = hi;
    new_data[e + 3] = lo;
    store_register_(zc_addr, REG_ZC_ZONE_STATUS, new_data);
    notify_entities_(zc_addr, REG_ZC_ZONE_STATUS);
    return;
  }
}

void InfinitESPComponent::on_zc_sensor_update_(uint8_t zone, float value) {
  if (std::isnan(value) || zone < 2 || zone > 8) return;
  auto &zc = zc_zones_[zone];

  // Convert to °F: respect sensor_unit setting, default inherits from bus
  bool is_f = zc_sensor_is_fahrenheit_(zone);
  float temp_f = is_f ? value : (value * 9.0f / 5.0f + 32.0f);

  // Range check (40-99°F indoor band). A value outside this band almost always
  // means a sensor_unit misconfiguration (e.g. a °F sensor treated as °C lands
  // at 104°F+; a °C sensor treated as °F lands below 40°F). Reject the value,
  // mark the sensor unavailable, and let the staleness path fall back to
  // zone-1 ambient until a plausible reading arrives. Self-heals on the next
  // in-range reading.
  if (temp_f < 40.0f || temp_f > 99.0f) {
    ESP_LOGE("InfinitESP", "ZC zone %u out of range: %.1f°F (from %.2f%s). Rejecting and falling "
             "back to zone-1 ambient. Check sensor_unit config.",
             zone, temp_f, value, is_f ? "F" : "C");
    zc.last_sensor_value = NAN;
    return;
  }

  zc.last_sensor_value = value;
  zc.last_sensor_update_ms = millis();
  ESP_LOGD("InfinitESP", "ZC zone %u sensor: %.2f°%s → %.2f°F → 0x%04X",
           zone, value, is_f ? "F" : "C", temp_f,
           (uint16_t)(temp_f * ZC_TEMP_SCALE + 0.5f));
  update_zc_zone_temp_(zone, temp_f);
}

// Zone-number wrapper around write_zc_temp_entry_(): writes the TLV entry for
// system zone N (present or not-installed) to the controller that serves it.
// Used by the sensor-fallback loop, which drives installed/not-installed per
// zone. update_zc_zone_temp_() is the present-only convenience for callbacks.
void InfinitESPComponent::write_zc_zone_temp_entry_(uint8_t zone, float temp_f, bool present) {
  if (zone < 2 || zone > 8) return;
  write_zc_temp_entry_(zc_addr_for_zone_(zone), zc_local_id_for_zone_(zone), temp_f, present);
}

void InfinitESPComponent::update_zc_zone_temp_(uint8_t zone, float temp_f) {
  if (zone < 2 || zone > 8) return;
  // System zone N → its controller's local id (1-4). zone N ≠ TLV id N for
  // zones 5-8, which live on the secondary controller (0x61) as local 1-4.
  write_zc_temp_entry_(zc_addr_for_zone_(zone), zc_local_id_for_zone_(zone), temp_f, true);
}

void InfinitESPComponent::check_zc_sensor_fallback_() {
  if (!zc_enabled()) return;

  // Need zone 1 temp for fallback — only available when SAM registers are populated
  auto *state = get_register(sam_address_, REG_SAM_STATE);
  if (!state || state->size() <= REG3B02_TEMPS) return;

  // Zone 1 temp in bus units (°F or °C depending on setting)
  float z1_bus = (float) (*state)[REG3B02_TEMPS];
  float z1_f = bus_uses_celsius() ? (z1_bus * 9.0f / 5.0f + 32.0f) : z1_bus;

  uint32_t now = millis();

  for (uint8_t zone = 2; zone <= 8; zone++) {
    auto &zc = zc_zones_[zone];

    bool has_fresh_sensor = (zc.temp_sensor != nullptr) &&
                            !std::isnan(zc.last_sensor_value) &&
                            ((now - zc.last_sensor_update_ms) < zc.staleness_timeout_ms);

    if (zc.temp_sensor == nullptr) {
      // No external sensor wired: report not-installed (tag 0x04), matching a
      // real ZC whose thermistor port has no sensor. This lets the thermostat
      // see phantom zones (e.g. unused slots on the secondary 0x61 board) as
      // absent rather than as a zone with a stuck temperature.
      write_zc_zone_temp_entry_(zone, 0.0f, false);
      continue;
    }

    float temp_f;
    if (has_fresh_sensor) {
      // Use external sensor: convert to °F
      bool is_f = zc_sensor_is_fahrenheit_(zone);
      temp_f = is_f ? zc.last_sensor_value : (zc.last_sensor_value * 9.0f / 5.0f + 32.0f);
    } else {
      // Fallback: use zone 1 current temperature
      temp_f = z1_f;
    }

    update_zc_zone_temp_(zone, temp_f);
  }

  // Thermistor ports (LAT 0x14, HPT 0x1C): only managed when a sensor is
  // configured. When the reading is fresh, the sensor callback already wrote a
  // present entry — nothing to do here. When stale (or never arrived), revert
  // the entry to not-installed so the thermostat stops seeing it. Unlike zones,
  // there is no zone-1-ambient fallback for supply-air temperature.
  struct Therm { ZCZoneConfig *slot; uint8_t id; };
  for (auto t : {Therm{&zc_lat_, ZC_ID_LAT}, Therm{&zc_hpt_, ZC_ID_HPT}}) {
    if (t.slot->temp_sensor == nullptr)
      continue;  // unconfigured: leave the seed (not-installed) untouched
    bool fresh = !std::isnan(t.slot->last_sensor_value) &&
                 ((now - t.slot->last_sensor_update_ms) < t.slot->staleness_timeout_ms);
    if (!fresh)
      write_zc_temp_entry_(zc_address_, t.id, 0.0f, false);
  }
}

}  // namespace infinitesp
}  // namespace esphome
