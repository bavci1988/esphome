"""Tests for Tuya configuration validation."""

from pathlib import Path

import pytest

from esphome import config, config_validation as cv, yaml_util
from esphome.components import uart
from esphome.components.esp32 import KEY_BOARD, KEY_VARIANT, VARIANT_ESP32
from esphome.components.tuya import (
    AUTO_LOAD,
    CONF_DATAPOINT_ACK,
    CONF_FORCE_TIME_SYNC,
    CONF_MCU_WATCHDOG,
    CONF_MISSED_HEARTBEATS,
    CONFIG_SCHEMA,
    FINAL_VALIDATE_SCHEMA,
)
from esphome.config import Config
from esphome.const import (
    CONF_ACTION,
    CONF_HEARTBEAT,
    CONF_ID,
    CONF_TIME_ID,
    CONF_UART_ID,
    PlatformFramework,
)
from esphome.core import CORE, ID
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


def test_protocol_defaults_to_standard() -> None:
    config = CONFIG_SCHEMA({})

    assert config["protocol"] == "standard"


def _esp32(set_core_config: SetCoreConfigCallable) -> None:
    set_core_config(
        PlatformFramework.ESP32_IDF,
        platform_data={KEY_BOARD: "esp32dev", KEY_VARIANT: VARIANT_ESP32},
    )


def test_low_power_accepts_its_options(set_core_config: SetCoreConfigCallable) -> None:
    _esp32(set_core_config)
    config = CONFIG_SCHEMA(
        {
            "protocol": "low_power",
            "mcu_wake_pin": {"number": 12, "inverted": True},
            "on_mcu_ready": [{"delay": "1s"}],
            "auto_baud": True,
        }
    )

    assert config["protocol"] == "low_power"
    assert config["auto_baud"] is True
    assert config["mcu_wake_pin"]["inverted"] is True
    assert len(config["on_mcu_ready"]) == 1


@pytest.mark.parametrize(
    ("options", "message"),
    [
        (
            {"protocol": "low_power", CONF_FORCE_TIME_SYNC: True, CONF_TIME_ID: "t"},
            "force_time_sync is unsupported for low_power",
        ),
        (
            {"protocol": "low_power", "status_pin": 14},
            "status_pin is unsupported for low_power",
        ),
        (
            {"protocol": "low_power", CONF_HEARTBEAT: False},
            "heartbeat is unsupported for low_power",
        ),
        (
            {"protocol": "low_power", CONF_DATAPOINT_ACK: True},
            "datapoint_ack is unsupported for low_power",
        ),
        (
            {"protocol": "low_power", CONF_MCU_WATCHDOG: {CONF_ACTION: "reboot"}},
            "mcu_watchdog is unsupported for low_power",
        ),
        ({"mcu_wake_pin": 12}, "mcu_wake_pin requires protocol: low_power"),
        (
            {"on_mcu_ready": [{"delay": "1s"}]},
            "on_mcu_ready requires protocol: low_power",
        ),
        ({"auto_baud": True}, "auto_baud requires protocol: low_power"),
    ],
)
def test_low_power_options_rejected(
    set_core_config: SetCoreConfigCallable, options: dict, message: str
) -> None:
    _esp32(set_core_config)
    with pytest.raises(cv.Invalid, match=message):
        CONFIG_SCHEMA(options)


def test_auto_baud_off_by_default(set_core_config: SetCoreConfigCallable) -> None:
    _esp32(set_core_config)

    assert CONFIG_SCHEMA({"protocol": "low_power"})["auto_baud"] is False


@pytest.mark.parametrize(
    "platform_framework",
    [
        PlatformFramework.RP2040_ARDUINO,
        PlatformFramework.HOST_NATIVE,
    ],
)
def test_auto_baud_rejected_without_load_settings(
    set_core_config: SetCoreConfigCallable, platform_framework: PlatformFramework
) -> None:
    # These UARTs cannot change their rate at run time
    set_core_config(platform_framework)
    with pytest.raises(cv.Invalid, match="auto_baud is only supported on ESP8266"):
        CONFIG_SCHEMA({"protocol": "low_power", "auto_baud": True})


@pytest.mark.parametrize(
    ("platform_framework", "bus_type", "accepted"),
    [
        (PlatformFramework.ESP32_IDF, uart.IDFUARTComponent, True),
        (PlatformFramework.ESP32_IDF, uart.VirtualUARTComponent, False),
        (PlatformFramework.BK72XX_ARDUINO, uart.LibreTinyUARTComponent, True),
        (PlatformFramework.XR806_ARDUINO, uart.LibreTinyUARTComponent, True),
        (PlatformFramework.BK72XX_ARDUINO, uart.VirtualUARTComponent, False),
    ],
)
def test_auto_baud_needs_the_uart_component(
    set_core_config: SetCoreConfigCallable,
    platform_framework: PlatformFramework,
    bus_type: MockObjClass,
    accepted: bool,
) -> None:
    # The rate is changed by the uart component's own UART class
    bus_id = ID("bus", is_declaration=True, type=bus_type)
    full = Config()
    full["uart"] = [{CONF_ID: bus_id}]
    full.declare_ids.append((bus_id, ["uart", 0, CONF_ID]))
    platform_data = (
        {KEY_BOARD: "esp32dev", KEY_VARIANT: VARIANT_ESP32}
        if platform_framework == PlatformFramework.ESP32_IDF
        else {}
    )
    set_core_config(platform_framework, platform_data=platform_data, full_config=full)
    config = {"protocol": "low_power", "auto_baud": True, CONF_UART_ID: ID("bus")}
    if accepted:
        assert FINAL_VALIDATE_SCHEMA(config) is config
    else:
        with pytest.raises(cv.Invalid, match="needs a UART of the uart component"):
            FINAL_VALIDATE_SCHEMA(config)


@pytest.mark.parametrize("value", [0, 21])
def test_mcu_watchdog_missed_heartbeats_range(value: int) -> None:
    with pytest.raises(cv.Invalid):
        CONFIG_SCHEMA(
            {
                CONF_MCU_WATCHDOG: {
                    CONF_ACTION: "reboot",
                    CONF_MISSED_HEARTBEATS: value,
                }
            }
        )


def test_mcu_watchdog_is_off_unless_set() -> None:
    assert CONF_MCU_WATCHDOG not in CONFIG_SCHEMA({})


WATCHDOG_DEFAULT_CONFIG = """
esphome:
  name: tuya-mcu-watchdog
rp2040:
  board: rpipicow
uart:
  id: uart_tuya
  tx_pin: GPIO0
  rx_pin: GPIO1
  baud_rate: 9600
tuya:
  uart_id: uart_tuya
  mcu_watchdog:
    action: reboot
"""


def _validation_errors(yaml: str, tmp_path: Path) -> list[str]:
    path = tmp_path / "tuya.yaml"
    path.write_text(yaml, encoding="utf-8")
    CORE.config_path = path
    result = config.validate_config(yaml_util.load_yaml(path), {})
    return [str(err) for err in result.errors]


def test_mcu_watchdog_reboot_on_any_platform(tmp_path: Path) -> None:
    assert _validation_errors(WATCHDOG_DEFAULT_CONFIG, tmp_path) == []
    assert CONFIG_SCHEMA({CONF_MCU_WATCHDOG: {CONF_ACTION: "reboot"}})[
        CONF_MCU_WATCHDOG
    ] == {
        CONF_ACTION: "reboot",
        CONF_MISSED_HEARTBEATS: 6,
    }


def test_mcu_watchdog_requires_action() -> None:
    with pytest.raises(cv.Invalid):
        CONFIG_SCHEMA({CONF_MCU_WATCHDOG: {}})


def test_heartbeat_and_datapoint_ack_defaults() -> None:
    config = CONFIG_SCHEMA({})

    assert config[CONF_HEARTBEAT] is True
    assert config[CONF_DATAPOINT_ACK] is False


def test_heartbeat_can_be_disabled() -> None:
    config = CONFIG_SCHEMA({CONF_HEARTBEAT: False, CONF_DATAPOINT_ACK: True})

    assert config[CONF_HEARTBEAT] is False
    assert config[CONF_DATAPOINT_ACK] is True


def test_mcu_watchdog_rejects_unknown_action() -> None:
    with pytest.raises(cv.Invalid):
        CONFIG_SCHEMA({CONF_MCU_WATCHDOG: {CONF_ACTION: "disable"}})


def test_mcu_watchdog_reboot_requires_heartbeat() -> None:
    with pytest.raises(cv.Invalid, match="mcu_watchdog requires heartbeat"):
        CONFIG_SCHEMA(
            {CONF_HEARTBEAT: False, CONF_MCU_WATCHDOG: {CONF_ACTION: "reboot"}}
        )


def test_heartbeat_off_rejects_reboot_watchdog_in_a_full_config(tmp_path: Path) -> None:
    yaml = WATCHDOG_DEFAULT_CONFIG + "  heartbeat: false" + chr(10)
    errors = _validation_errors(yaml, tmp_path)
    assert any("mcu_watchdog requires heartbeat" in err for err in errors), errors


def test_mcu_watchdog_action_is_case_insensitive() -> None:
    config = CONFIG_SCHEMA({CONF_MCU_WATCHDOG: {CONF_ACTION: "Reboot"}})

    assert config[CONF_MCU_WATCHDOG][CONF_ACTION] == "reboot"


@pytest.mark.parametrize("value", ["tuya", ["tuya"], 1])
def test_config_that_is_not_a_mapping_is_a_config_error(value: object) -> None:
    with pytest.raises(cv.Invalid):
        CONFIG_SCHEMA(value)


def test_invalid_heartbeat_is_reported_at_its_key() -> None:
    with pytest.raises(cv.Invalid) as excinfo:
        CONFIG_SCHEMA(
            {CONF_HEARTBEAT: "maybe", CONF_MCU_WATCHDOG: {CONF_ACTION: "reboot"}}
        )

    assert excinfo.value.path == [CONF_HEARTBEAT]


REFRESH_CONFIG = """
esphome:
  name: tuya-refresh
  on_boot:
    - tuya.refresh:
        tuya_id: tuya_mcu
esp32:
  board: esp32dev
uart:
  id: uart_tuya
  tx_pin: GPIO17
  rx_pin: GPIO16
  baud_rate: 9600
tuya:
  id: tuya_mcu
  uart_id: uart_tuya
"""


@pytest.mark.parametrize(
    ("protocol", "valid"), [("low_power", True), ("standard", False)]
)
def test_refresh_requires_low_power(tmp_path: Path, protocol: str, valid: bool) -> None:
    errors = _validation_errors(REFRESH_CONFIG + f"  protocol: {protocol}\n", tmp_path)
    if valid:
        assert errors == []
    else:
        assert any("tuya.refresh requires protocol: low_power" in e for e in errors), (
            errors
        )
