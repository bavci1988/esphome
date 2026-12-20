"""XR806 options: diagnostics of the WLAN core's sleep."""

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.types import ConfigType

CONF_DIAGNOSE_WLAN_SLEEP = "diagnose_wlan_sleep"
CONF_WLAN_SLEEP_DIAG_ID = "wlan_sleep_diag_id"

xr806_ns = cg.esphome_ns.namespace("xr806")
XR806WlanSleepDiag = xr806_ns.class_("XR806WlanSleepDiag", cg.Component)

COMPONENT_SCHEMA = {
    # Logs the WLAN core's state around every standby and where the time awake goes; needs the WLAN firmware
    # keepalive of libretiny_power_management (the build stops otherwise)
    cv.Optional(CONF_DIAGNOSE_WLAN_SLEEP, default=False): cv.boolean,
    cv.GenerateID(CONF_WLAN_SLEEP_DIAG_ID): cv.declare_id(XR806WlanSleepDiag),
}


async def component_extra_to_code(config: ConfigType) -> None:
    if config[CONF_DIAGNOSE_WLAN_SLEEP]:
        cg.add_define("USE_XR806_WLAN_SLEEP_DIAG")
        diag = cg.new_Pvariable(config[CONF_WLAN_SLEEP_DIAG_ID])
        await cg.register_component(diag, {})
        # Imported here: a build without the diagnosis does not need libretiny_power_management
        from esphome.components.libretiny_power_management import (
            request_participant_slot,
        )

        request_participant_slot()
