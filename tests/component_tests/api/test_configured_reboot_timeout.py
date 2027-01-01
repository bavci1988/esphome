"""Tests for api.configured_reboot_timeout()."""

import pytest

from esphome.components import api
import esphome.config_validation as cv
from esphome.const import CONF_API, CONF_REBOOT_TIMEOUT, PlatformFramework
from esphome.types import ConfigType
from tests.component_tests.types import SetCoreConfigCallable


@pytest.mark.parametrize(
    ("full_config", "expected"),
    [
        pytest.param({}, None, id="no_api"),
        pytest.param(
            {CONF_API: {CONF_REBOOT_TIMEOUT: cv.TimePeriod(minutes=15)}},
            cv.TimePeriod(minutes=15),
            id="default",
        ),
    ],
)
def test_configured_reboot_timeout(
    set_core_config: SetCoreConfigCallable,
    full_config: dict[str, ConfigType],
    expected: cv.TimePeriod | None,
) -> None:
    set_core_config(PlatformFramework.ESP8266_ARDUINO, full_config=full_config)
    assert api.configured_reboot_timeout() == expected
