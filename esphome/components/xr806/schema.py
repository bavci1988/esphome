"""XR806 options: the power design of the board, diagnostics of the WLAN core's sleep."""

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.const import CONF_BOARD
from esphome.types import ConfigType

CONF_POWER_SUPPLY = "power_supply"
CONF_DIAGNOSE_WLAN_SLEEP = "diagnose_wlan_sleep"
CONF_WLAN_SLEEP_DIAG_ID = "wlan_sleep_diag_id"

xr806_ns = cg.esphome_ns.namespace("xr806")
XR806WlanSleepDiag = xr806_ns.class_("XR806WlanSleepDiag", cg.Component)

# How the board makes the chip's core voltage: the internal LDO, or the internal DC-DC converter
# (an inductor at VDD_LX). The firmware and the bootloader must match it, or the SDK stops at boot.
POWER_SUPPLIES = ("ldo", "dcdc")
# Modules whose power design is fixed
LDO_BOARDS = ("wxu",)

COMPONENT_SCHEMA = {
    cv.Optional(CONF_POWER_SUPPLY, default="ldo"): cv.one_of(
        *POWER_SUPPLIES, lower=True
    ),
    # Logs the WLAN core's state around every standby and where the time awake goes; needs the WLAN firmware
    # keepalive of libretiny_power_management (the build stops otherwise)
    cv.Optional(CONF_DIAGNOSE_WLAN_SLEEP, default=False): cv.boolean,
    cv.GenerateID(CONF_WLAN_SLEEP_DIAG_ID): cv.declare_id(XR806WlanSleepDiag),
}


def _final_validate(config: ConfigType) -> ConfigType:
    if config[CONF_POWER_SUPPLY] != "ldo" and config[CONF_BOARD] in LDO_BOARDS:
        raise cv.Invalid(
            f"The {config[CONF_BOARD]} module makes its core voltage with the internal LDO",
            path=[CONF_POWER_SUPPLY],
        )
    return config


FINAL_VALIDATE_SCHEMA = _final_validate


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
    if config[CONF_POWER_SUPPLY] == "dcdc":
        # Selects the SDK configuration and the bootloader for the DC-DC converter
        cg.add_platformio_option("board_build.xr806_power", "dcdc")
