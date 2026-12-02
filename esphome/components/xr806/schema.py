"""XR806 options: the power design of the board."""

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.const import CONF_BOARD
from esphome.types import ConfigType

CONF_POWER_SUPPLY = "power_supply"

# How the board makes the chip's core voltage: the internal LDO, or the internal DC-DC converter
# (an inductor at VDD_LX). The firmware and the bootloader must match it, or the SDK stops at boot.
POWER_SUPPLIES = ("ldo", "dcdc")
# Modules whose power design is fixed
LDO_BOARDS = ("wxu",)

COMPONENT_SCHEMA = {
    cv.Optional(CONF_POWER_SUPPLY, default="ldo"): cv.one_of(
        *POWER_SUPPLIES, lower=True
    ),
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
    if config[CONF_POWER_SUPPLY] == "dcdc":
        # Selects the SDK configuration and the bootloader for the DC-DC converter
        cg.add_platformio_option("board_build.xr806_power", "dcdc")
