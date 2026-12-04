#pragma once
// Guarded like the number entity: the component root always compiles, but the
// stock switch entity only exists when a switch entity is registered.
// defines.h first — USE_SWITCH is a generated define, not a -D flag.
#include "esphome/core/defines.h"

#ifdef USE_SWITCH

#include "esphome/components/switch/switch.h"
#include "infinitesp.h"

namespace esphome {
namespace infinitesp {

// Per-zone "Away": the thermostat's own Away state for one zone (SAM 3B02
// byte 21, zones_unoccupied). ON puts the zone in Away — the wall control
// shows Away and runs the zone's Away comfort row — and OFF releases it to
// whatever it would otherwise be doing. This is the writable twin of the
// per-zone occupancy binary sensor, which reads the same bit.
//
// Not the climate's away preset: that one holds the zone at the Away row's
// numbers, and the wall control shows a hold, not Away.
//
// Deliberately NOT a Component, for the reason given in infinitesp_number.h.
class InfinitESPSwitch : public switch_::Switch, public InfinitESPEntity {
 public:
  void write_state(bool state) override;
  void on_register_update(uint8_t device_addr, uint16_t register_key) override;

 protected:
  bool read_bit_(bool &unoccupied) const;
  // Readback holdoff after a set: a pending flag plus the time of the set,
  // compared by elapsed time so it stays correct across a millis() rollover.
  bool readback_pending_{false};
  uint32_t set_ms_{0};
};

}  // namespace infinitesp
}  // namespace esphome

#endif  // USE_SWITCH
