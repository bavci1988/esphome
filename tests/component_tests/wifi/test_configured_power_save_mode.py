"""Tests for wifi.configured_power_save_mode()."""

import pytest

from esphome.components import wifi
from esphome.const import CONF_POWER_SAVE_MODE, CONF_WIFI, PlatformFramework
from esphome.types import ConfigType
from tests.component_tests.types import SetCoreConfigCallable


@pytest.mark.parametrize(
    ("full_config", "expected"),
    [
        pytest.param({}, None, id="no_wifi"),
        pytest.param({CONF_WIFI: {}}, None, id="no_mode"),
        pytest.param({CONF_WIFI: {CONF_POWER_SAVE_MODE: "LIGHT"}}, "LIGHT", id="light"),
    ],
)
def test_configured_power_save_mode(
    set_core_config: SetCoreConfigCallable,
    full_config: dict[str, ConfigType],
    expected: str | None,
) -> None:
    set_core_config(PlatformFramework.ESP8266_ARDUINO, full_config=full_config)
    assert wifi.configured_power_save_mode() == expected
