#include "infinitesp_switch.h"

#ifdef USE_SWITCH

namespace esphome {
namespace infinitesp {

static const uint32_t READBACK_HOLDOFF_MS = 20000;

bool InfinitESPSwitch::read_bit_(bool &unoccupied) const {
  if (zone_ < 1 || zone_ > 8)
    return false;
  auto *data = parent_->get_register(parent_->get_sam_address(), REG_SAM_STATE);
  if (!data || data->size() <= REG3B02_UNOCCUPIED)
    return false;
  unoccupied = ((*data)[REG3B02_UNOCCUPIED] & (1 << (zone_ - 1))) != 0;
  return true;
}

// Set path: hand the request to the hub (guarded there by sam_enabled()) and
// publish what was asked. The thermostat adopts the bit a few seconds after
// it ACKs the write (about 8 s observed), and a 3B02 poll answered inside
// that window still carries the old bit, so readback is held off long enough
// to cover it. On a passive install the setter no-ops; publish the bit as
// the bus reports it instead of the commanded value, because nothing would
// ever correct it.
void InfinitESPSwitch::write_state(bool state) {
  if (!parent_->sam_enabled()) {
    bool unoccupied = false;
    if (this->read_bit_(unoccupied))
      this->publish_state(unoccupied);
    return;
  }
  ESP_LOGD("InfinitESP", "Zone %u away set %s", zone_, ONOFF(state));
  this->set_ms_ = millis();
  this->readback_pending_ = true;
  parent_->set_zone_unoccupied(zone_, state);
  this->publish_state(state);
}

// Readback: the zone's bit in the thermostat-served 3B02, so an Away set or
// released at the wall control shows up here too.
void InfinitESPSwitch::on_register_update(uint8_t device_addr, uint16_t register_key) {
  if (register_key != REG_SAM_STATE)
    return;
  if (this->readback_pending_) {
    if ((uint32_t) (millis() - this->set_ms_) < READBACK_HOLDOFF_MS)
      return;  // a set is settling; don't fight the UI value
    this->readback_pending_ = false;
  }
  bool unoccupied = false;
  if (!this->read_bit_(unoccupied))
    return;
  if (this->has_state() && this->state == unoccupied)
    return;
  this->publish_state(unoccupied);
}

}  // namespace infinitesp
}  // namespace esphome

#endif  // USE_SWITCH
