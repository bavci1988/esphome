"""Tests for ota.configured_platforms()."""

import pytest

from esphome.components import ota
from esphome.const import CONF_OTA, CONF_PLATFORM, PlatformFramework
from esphome.types import ConfigType
from tests.component_tests.types import SetCoreConfigCallable


@pytest.mark.parametrize(
    ("full_config", "expected"),
    [
        pytest.param({}, frozenset(), id="no_ota"),
        pytest.param(
            {
                CONF_OTA: [
                    {CONF_PLATFORM: "esphome"},
                    {CONF_PLATFORM: "web_server"},
                ]
            },
            frozenset({"esphome", "web_server"}),
            id="two",
        ),
    ],
)
def test_configured_platforms(
    set_core_config: SetCoreConfigCallable,
    full_config: dict[str, ConfigType],
    expected: frozenset[str],
) -> None:
    set_core_config(PlatformFramework.ESP8266_ARDUINO, full_config=full_config)
    assert ota.configured_platforms() == expected
