"""Tests for mqtt.configured_keepalive() and mqtt.configured_reboot_timeout()."""

import pytest

from esphome.components import mqtt
import esphome.config_validation as cv
from esphome.const import (
    CONF_KEEPALIVE,
    CONF_MQTT,
    CONF_REBOOT_TIMEOUT,
    PlatformFramework,
)
from esphome.types import ConfigType
from tests.component_tests.types import SetCoreConfigCallable


@pytest.mark.parametrize(
    ("full_config", "expected"),
    [
        pytest.param({}, None, id="no_mqtt"),
        pytest.param(
            {CONF_MQTT: {CONF_KEEPALIVE: cv.TimePeriod(seconds=30)}},
            cv.TimePeriod(seconds=30),
            id="keepalive",
        ),
    ],
)
def test_configured_keepalive(
    set_core_config: SetCoreConfigCallable,
    full_config: dict[str, ConfigType],
    expected: cv.TimePeriod | None,
) -> None:
    set_core_config(PlatformFramework.ESP8266_ARDUINO, full_config=full_config)
    assert mqtt.configured_keepalive() == expected


@pytest.mark.parametrize(
    ("full_config", "expected"),
    [
        pytest.param({}, None, id="no_mqtt"),
        pytest.param(
            {CONF_MQTT: {CONF_REBOOT_TIMEOUT: cv.TimePeriod(seconds=0)}},
            cv.TimePeriod(seconds=0),
            id="never",
        ),
    ],
)
def test_configured_reboot_timeout(
    set_core_config: SetCoreConfigCallable,
    full_config: dict[str, ConfigType],
    expected: cv.TimePeriod | None,
) -> None:
    set_core_config(PlatformFramework.ESP8266_ARDUINO, full_config=full_config)
    assert mqtt.configured_reboot_timeout() == expected
