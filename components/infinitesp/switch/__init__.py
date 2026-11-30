import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import switch
from esphome.const import CONF_ICON, CONF_TYPE
from .. import (
    InfinitESPEntity,
    CONF_INFINITESP_ID,
    infinitesp_ns,
    register_infinitesp_entity,
)

CONF_ZONE = "zone"

InfinitESPSwitch = infinitesp_ns.class_("InfinitESPSwitch", switch.Switch, InfinitESPEntity)

# One flavor so far, keyed on `type` like the other platforms:
#   away — the thermostat's own Away state for one zone (SAM 3B02 byte 21,
#          the bit the occupancy binary sensor reads). See infinitesp_switch.h.
# NOT a Component: see infinitesp_number.h for why the hub owns the timing.
SWITCH_TYPES = {"away"}

CONFIG_SCHEMA = switch.switch_schema(InfinitESPSwitch).extend(
    {
        cv.GenerateID(CONF_INFINITESP_ID): cv.use_id(CONF_INFINITESP_ID),
        cv.Optional(CONF_TYPE, default="away"): cv.one_of(*SWITCH_TYPES, lower=True),
        cv.Required(CONF_ZONE): cv.int_range(min=1, max=8),
    }
)


async def to_code(config):
    # icon is consumed from the config dict by new_switch's setup_entity chain,
    # so inject it before registration (same approach as the number platform).
    config.setdefault(CONF_ICON, "mdi:home-export-outline")
    var = await switch.new_switch(config)
    cg.add(var.set_zone(config[CONF_ZONE]))
    await register_infinitesp_entity(var, config)
