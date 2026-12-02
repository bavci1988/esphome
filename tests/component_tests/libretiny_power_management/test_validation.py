"""Tests for the final validation of libretiny_power_management."""

from contextlib import AbstractContextManager, nullcontext
from typing import Any

import pytest

from esphome import config_validation as cv, final_validate as fv
from esphome.components.libretiny.const import (
    FAMILY_BK7231N,
    FAMILY_XR806,
    KEY_FAMILY,
    KEY_LIBRETINY,
)
from esphome.components.libretiny_power_management.power_management import (
    CONF_HA_WIFI_FW_KEEPALIVE,
    CONF_LOOP_INTERVAL,
    CONF_MIN_AWAKE_TIME,
    CONF_NETWORK,
    CONF_PING_INTERVAL,
    CONF_QUIET_TIME,
    CONF_SLEEP_INTERVAL,
    CONF_TUYA_ID,
    CONF_TUYA_LOW_POWER,
    CONF_WAKE_AFTER,
    NETWORK_STAY_CONNECTED,
    NETWORK_SUSPEND,
    _final_validate,
)
from esphome.const import (
    CONF_KEEPALIVE,
    CONF_PLATFORM,
    CONF_POWER_SAVE_MODE,
    CONF_REBOOT_TIMEOUT,
    CONF_UART_ID,
    CONF_WAKEUP_PIN,
    PlatformFramework,
)
from esphome.core import CORE
from esphome.types import ConfigType
from tests.component_tests.types import SetCoreConfigCallable

PM = {"power_management": [{CONF_PLATFORM: "libretiny_power_management"}]}
WIFI_LIGHT = {"wifi": {CONF_POWER_SAVE_MODE: "LIGHT"}}
NO_REBOOT = {CONF_REBOOT_TIMEOUT: cv.TimePeriod(seconds=0)}
# The Tuya hub tuya_mcu talks on uart_bus
TUYA_HUBS = {"tuya_mcu": {CONF_UART_ID: "uart_bus"}}


def _config(**options: Any) -> ConfigType:
    return {
        CONF_WAKE_AFTER: cv.TimePeriod(seconds=3),
        CONF_QUIET_TIME: cv.TimePeriod(milliseconds=250),
        CONF_MIN_AWAKE_TIME: cv.TimePeriod(seconds=5),
        CONF_NETWORK: NETWORK_STAY_CONNECTED,
        CONF_SLEEP_INTERVAL: 1,
        **options,
    }


@pytest.mark.parametrize(
    ("family", "config", "full_config", "expectation"),
    [
        pytest.param(FAMILY_XR806, _config(), WIFI_LIGHT, nullcontext(), id="valid"),
        pytest.param(
            FAMILY_BK7231N,
            _config(),
            WIFI_LIGHT,
            pytest.raises(cv.Invalid, match="not supported on BK7231N"),
            id="unsupported_family",
        ),
        pytest.param(
            FAMILY_XR806,
            _config(**{CONF_WAKEUP_PIN: 23}),
            WIFI_LIGHT,
            pytest.raises(cv.Invalid, match="cannot wake"),
            id="wake_pin",
        ),
        pytest.param(
            FAMILY_XR806,
            _config(**{CONF_LOOP_INTERVAL: cv.TimePeriod(seconds=1)}),
            WIFI_LIGHT,
            pytest.raises(cv.Invalid, match="only to chips that sleep by themselves"),
            id="loop_interval",
        ),
        pytest.param(
            FAMILY_XR806,
            _config(),
            WIFI_LIGHT | {"uart": [{}]},
            pytest.raises(cv.Invalid, match="needs tuya_low_power"),
            id="uart",
        ),
        pytest.param(
            FAMILY_XR806,
            _config(
                **{
                    CONF_TUYA_LOW_POWER: {
                        CONF_TUYA_ID: "tuya_mcu",
                        CONF_UART_ID: "uart_bus",
                    }
                }
            ),
            WIFI_LIGHT | {"uart": [{}]},
            nullcontext(),
            id="uart_tuya",
        ),
        pytest.param(
            FAMILY_XR806,
            _config(
                **{
                    CONF_TUYA_LOW_POWER: {
                        CONF_TUYA_ID: "tuya_mcu",
                        CONF_UART_ID: "uart_other",
                    }
                }
            ),
            WIFI_LIGHT | {"uart": [{}]},
            pytest.raises(cv.Invalid, match="must be the UART of the Tuya hub"),
            id="uart_tuya_other_bus",
        ),
        pytest.param(
            FAMILY_XR806,
            _config(),
            {"wifi": {CONF_POWER_SAVE_MODE: "NONE"}},
            pytest.raises(cv.Invalid, match="power_save_mode light or high"),
            id="power_save_off",
        ),
        pytest.param(
            FAMILY_XR806,
            _config(**{CONF_WAKE_AFTER: cv.TimePeriod(seconds=10)}),
            WIFI_LIGHT | {"mqtt": {CONF_KEEPALIVE: cv.TimePeriod(seconds=15)}},
            pytest.raises(cv.Invalid, match="half the mqtt keepalive"),
            id="mqtt_keepalive",
        ),
        pytest.param(
            FAMILY_XR806,
            _config(**{CONF_NETWORK: NETWORK_SUSPEND}),
            {"wifi": {}, "ota": [{CONF_PLATFORM: "web_server"}]},
            nullcontext(),
            id="suspend_valid",
        ),
        pytest.param(
            FAMILY_XR806,
            _config(
                **{
                    CONF_HA_WIFI_FW_KEEPALIVE: {
                        CONF_PING_INTERVAL: cv.TimePeriod(seconds=10)
                    }
                }
            ),
            WIFI_LIGHT | {"api": {}},
            nullcontext(),
            id="keepalive",
        ),
        pytest.param(
            FAMILY_XR806,
            _config(
                **{
                    CONF_HA_WIFI_FW_KEEPALIVE: {
                        CONF_PING_INTERVAL: cv.TimePeriod(seconds=10)
                    }
                }
            ),
            WIFI_LIGHT,
            pytest.raises(cv.Invalid, match="needs api"),
            id="keepalive_no_api",
        ),
        pytest.param(
            FAMILY_XR806,
            _config(
                **{
                    CONF_NETWORK: NETWORK_SUSPEND,
                    CONF_HA_WIFI_FW_KEEPALIVE: {
                        CONF_PING_INTERVAL: cv.TimePeriod(seconds=10)
                    },
                }
            ),
            {"wifi": {}, "api": NO_REBOOT},
            pytest.raises(cv.Invalid, match="needs network: stay_connected"),
            id="keepalive_suspend",
        ),
        pytest.param(
            FAMILY_XR806,
            _config(**{CONF_NETWORK: NETWORK_SUSPEND}),
            {"wifi": {}, "ota": [{CONF_PLATFORM: "esphome"}]},
            pytest.raises(cv.Invalid, match="only with ota platform web_server"),
            id="suspend_native_ota",
        ),
        pytest.param(
            FAMILY_XR806,
            _config(**{CONF_NETWORK: NETWORK_SUSPEND}),
            {"wifi": {}, "api": {CONF_REBOOT_TIMEOUT: cv.TimePeriod(minutes=15)}},
            pytest.raises(cv.Invalid, match="set api reboot_timeout: 0s"),
            id="suspend_api_reboot",
        ),
        pytest.param(
            FAMILY_XR806,
            _config(**{CONF_NETWORK: NETWORK_SUSPEND}),
            {"wifi": {}, "api": NO_REBOOT, "mqtt": NO_REBOOT},
            nullcontext(),
            id="suspend_no_reboot",
        ),
    ],
)
def test_final_validate(
    monkeypatch: pytest.MonkeyPatch,
    set_core_config: SetCoreConfigCallable,
    family: str,
    config: ConfigType,
    full_config: ConfigType,
    expectation: AbstractContextManager[Any],
) -> None:
    set_core_config(PlatformFramework.XR806_ARDUINO, full_config=PM | full_config)
    CORE.data[KEY_LIBRETINY] = {KEY_FAMILY: family}
    monkeypatch.setattr(fv, "get_declaring_config", lambda id_: TUYA_HUBS[str(id_)])
    with expectation:
        _final_validate(config)
