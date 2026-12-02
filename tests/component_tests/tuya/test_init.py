"""Tests for Tuya configuration validation."""

import pytest

from esphome import config_validation as cv
from esphome.components import uart
from esphome.components.esp32 import KEY_BOARD, KEY_VARIANT, VARIANT_ESP32
from esphome.components.tuya import (
    AUTO_LOAD,
    CONF_FORCE_TIME_SYNC,
    CONFIG_SCHEMA,
    FINAL_VALIDATE_SCHEMA,
)
from esphome.config import Config
from esphome.const import CONF_ID, CONF_TIME_ID, CONF_UART_ID, PlatformFramework
from esphome.core import ID
from esphome.cpp_generator import MockObjClass
from tests.component_tests.types import SetCoreConfigCallable


def test_force_time_sync_accepts_time_id() -> None:
    config = CONFIG_SCHEMA(
        {
            CONF_FORCE_TIME_SYNC: True,
            CONF_TIME_ID: "tuya_time",
        }
    )

    assert config[CONF_FORCE_TIME_SYNC] is True


def test_force_time_sync_requires_time_id() -> None:
    with pytest.raises(cv.Invalid, match="force_time_sync requires time_id"):
        CONFIG_SCHEMA({CONF_FORCE_TIME_SYNC: True})


def test_auto_load_requests_uart_for_probe_and_config() -> None:
    assert AUTO_LOAD(None) == ["uart"]
    assert AUTO_LOAD({"id": "x"}) == ["uart"]


def _esp32(set_core_config: SetCoreConfigCallable) -> None:
    set_core_config(
        PlatformFramework.ESP32_IDF,
        platform_data={KEY_BOARD: "esp32dev", KEY_VARIANT: VARIANT_ESP32},
    )


def test_auto_baud_off_by_default(set_core_config: SetCoreConfigCallable) -> None:
    _esp32(set_core_config)

    assert CONFIG_SCHEMA({"protocol": "low_power"})["auto_baud"] is False


def test_auto_baud_requires_low_power(set_core_config: SetCoreConfigCallable) -> None:
    _esp32(set_core_config)
    with pytest.raises(cv.Invalid, match="auto_baud requires protocol: low_power"):
        CONFIG_SCHEMA({"auto_baud": True})


@pytest.mark.parametrize(
    "platform_framework",
    [
        PlatformFramework.ESP8266_ARDUINO,
        PlatformFramework.ESP32_IDF,
        PlatformFramework.BK72XX_ARDUINO,
        PlatformFramework.RTL87XX_ARDUINO,
        PlatformFramework.LN882X_ARDUINO,
        PlatformFramework.XR806_ARDUINO,
    ],
)
def test_auto_baud_accepted_with_load_settings(
    set_core_config: SetCoreConfigCallable, platform_framework: PlatformFramework
) -> None:
    set_core_config(platform_framework)

    assert CONFIG_SCHEMA({"protocol": "low_power", "auto_baud": True})["auto_baud"]


@pytest.mark.parametrize(
    "platform_framework",
    [PlatformFramework.RP2040_ARDUINO, PlatformFramework.HOST_NATIVE],
)
def test_auto_baud_rejected_without_load_settings(
    set_core_config: SetCoreConfigCallable, platform_framework: PlatformFramework
) -> None:
    # These UARTs cannot change their rate at run time
    set_core_config(platform_framework)
    with pytest.raises(cv.Invalid, match="auto_baud is only supported on ESP8266"):
        CONFIG_SCHEMA({"protocol": "low_power", "auto_baud": True})


@pytest.mark.parametrize(
    ("platform_framework", "platform_data", "bus_type", "accepted"),
    [
        (
            PlatformFramework.ESP32_IDF,
            {KEY_BOARD: "esp32dev", KEY_VARIANT: VARIANT_ESP32},
            uart.IDFUARTComponent,
            True,
        ),
        (
            PlatformFramework.ESP32_IDF,
            {KEY_BOARD: "esp32dev", KEY_VARIANT: VARIANT_ESP32},
            uart.VirtualUARTComponent,
            False,
        ),
        (PlatformFramework.BK72XX_ARDUINO, None, uart.LibreTinyUARTComponent, True),
        (PlatformFramework.XR806_ARDUINO, None, uart.LibreTinyUARTComponent, True),
        (PlatformFramework.BK72XX_ARDUINO, None, uart.VirtualUARTComponent, False),
        # ESP8266 changes the rate with load_settings(), which every UART has
        (PlatformFramework.ESP8266_ARDUINO, None, uart.VirtualUARTComponent, True),
    ],
)
def test_auto_baud_needs_the_uart_component(
    set_core_config: SetCoreConfigCallable,
    platform_framework: PlatformFramework,
    platform_data: dict | None,
    bus_type: MockObjClass,
    accepted: bool,
) -> None:
    bus_id = ID("bus", is_declaration=True, type=bus_type)
    full = Config()
    full["uart"] = [{CONF_ID: bus_id}]
    full.declare_ids.append((bus_id, ["uart", 0, CONF_ID]))
    set_core_config(platform_framework, platform_data=platform_data, full_config=full)
    config = {"protocol": "low_power", "auto_baud": True, CONF_UART_ID: ID("bus")}
    if accepted:
        assert FINAL_VALIDATE_SCHEMA(config) is config
    else:
        with pytest.raises(cv.Invalid, match="needs a UART of the uart component"):
            FINAL_VALIDATE_SCHEMA(config)
