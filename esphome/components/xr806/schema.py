"""XR806 power management options: standby and the WLAN power settings."""

from collections.abc import Callable
import logging
from pathlib import Path

from esphome import final_validate as fv, pins
import esphome.codegen as cg
from esphome.components import ota
from esphome.components.const import CONF_ENABLED
import esphome.config_validation as cv
from esphome.const import (
    CONF_BOARD,
    CONF_ENCRYPTION,
    CONF_ID,
    CONF_KEEPALIVE,
    CONF_KEY,
    CONF_PLATFORM,
    CONF_PROTOCOL,
    CONF_REBOOT_TIMEOUT,
    CONF_TOOLCHAIN,
    CONF_UART_ID,
)
from esphome.core import CORE, ID
from esphome.cpp_helpers import register_component_source
from esphome.types import ConfigType

CONF_WLAN = "wlan"
CONF_LOWPOWER = "lowpower"
CONF_OTA_DIAGNOSTIC_READONLY = "ota_diagnostic_readonly"
CONF_NETWORK_SUSPEND = "network_suspend"
CONF_STAY_CONNECTED = "stay_connected"
CONF_DTIM = "dtim"
CONF_LISTEN_INTERVAL = "listen_interval"
CONF_STANDBY = "standby"
CONF_OTA_GUARD_ID = "ota_guard_id"
CONF_API_STANDBY_ID = "api_standby_id"
CONF_HTTP_STANDBY_ID = "http_standby_id"
CONF_MQTT_STANDBY_ID = "mqtt_standby_id"
CONF_MDNS_STANDBY_ID = "mdns_standby_id"
CONF_UART_STANDBY_ID = "uart_standby_id"
CONF_TUYA_HOST_ID = "tuya_host_id"
CONF_QUIET_TIME = "quiet_time"
CONF_MIN_AWAKE_TIME = "min_awake_time"
CONF_REQUIRE_EXTERNAL_SYNC = "require_external_sync"
CONF_WAKE_AFTER = "wake_after"
CONF_WAKE_PIN = "wake_pin"
CONF_WAKE_EDGE = "wake_edge"
CONF_POWER_SUPPLY = "power_supply"
CONF_HA_WIFI_FW_KEEPALIVE = "ha_wifi_fw_keepalive"
CONF_PING_INTERVAL = "ping_interval"
CONF_HOST_SLEEP = "host_sleep"
CONF_LOAD_AT_BOOT = "load_at_boot"
CONF_WLAN_FW_SWAP_ID = "wlan_fw_swap_id"
CONF_DIAGNOSE_WLAN_SLEEP = "diagnose_wlan_sleep"

# How the board makes the chip's core voltage: the internal LDO, or the internal DC-DC converter
# (an inductor at VDD_LX). The firmware and the bootloader must match it, or the SDK stops at boot.
POWER_SUPPLIES = ("ldo", "dcdc")
# Modules whose power design is fixed
LDO_BOARDS = ("wxu",)
# safe_mode counts from its own setup(), a little after boot.
BOOT_HOLD_MARGIN_MS = 2000

_LOGGER = logging.getLogger(__name__)

xr806_ns = cg.esphome_ns.namespace("xr806")
XR806WiFiStandby = xr806_ns.class_("XR806WiFiStandby", cg.Component)
XR806APIStandby = xr806_ns.class_("XR806APIStandby", cg.Component)
XR806StandbyController = xr806_ns.class_("XR806StandbyController", cg.Component)
XR806OTAStandbyGuard = xr806_ns.class_("XR806OTAStandbyGuard", cg.Component)
XR806HTTPStandby = xr806_ns.class_("XR806HTTPStandby", cg.Component)
XR806MQTTStandby = xr806_ns.class_("XR806MQTTStandby", cg.Component)
XR806MDNSStandby = xr806_ns.class_("XR806MDNSStandby", cg.Component)
XR806UARTStandby = xr806_ns.class_("XR806UARTStandby", cg.Component)
XR806TuyaLowPowerHost = xr806_ns.class_("XR806TuyaLowPowerHost", cg.Component)
XR806WlanFirmwareSwap = xr806_ns.class_("XR806WlanFirmwareSwap", cg.Component)

# PA pins that can wake the chip from standby; the other wake inputs are not on the WXU pads
# or are used by UART2.
_WAKE_GPIOS = (11, 12, 13, 19, 20)


def validate_wake_pin(value: object) -> int:
    """A standby wake input, written like any XR806 pin (PA20); the GPIO number."""
    number = value
    if isinstance(value, str):
        name = value.upper()
        if name.startswith("GPIO"):
            name = name[4:]
        elif name.startswith("PA"):
            name = name[2:]
        try:
            number = int(name)
        except ValueError:
            number = None
    if not isinstance(number, int) or isinstance(number, bool):
        raise cv.Invalid(f"Invalid wake pin: {value}")
    if number not in _WAKE_GPIOS:
        raise cv.Invalid(
            "wake_pin must be one of " + ", ".join(f"PA{gpio}" for gpio in _WAKE_GPIOS)
        )
    return number


# Radio settings for the standard wifi: component. DTIM and the listen interval
# apply when wifi: power_save_mode is LIGHT or HIGH.
XR806_WLAN_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(XR806WiFiStandby),
        cv.Optional(CONF_DTIM, default=1): cv.int_range(min=1, max=30),
        cv.Optional(CONF_LISTEN_INTERVAL, default=0): cv.int_range(min=0, max=30),
        cv.Optional(CONF_NETWORK_SUSPEND, default=False): cv.boolean,
        # Standby keeps the station connected; received data and the wake timer wake the chip.
        cv.Optional(CONF_STAY_CONNECTED, default=False): cv.boolean,
    }
)

# The standby coordinator does not implement any Tuya/MCU commands or UART autobaud.
# Every configured transport has an owner that must clear its fail-closed blocker.
STANDBY_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(XR806StandbyController),
        cv.GenerateID(CONF_OTA_GUARD_ID): cv.declare_id(XR806OTAStandbyGuard),
        cv.GenerateID(CONF_API_STANDBY_ID): cv.declare_id(XR806APIStandby),
        cv.GenerateID(CONF_HTTP_STANDBY_ID): cv.declare_id(XR806HTTPStandby),
        cv.GenerateID(CONF_MQTT_STANDBY_ID): cv.declare_id(XR806MQTTStandby),
        cv.GenerateID(CONF_MDNS_STANDBY_ID): cv.declare_id(XR806MDNSStandby),
        cv.GenerateID(CONF_UART_STANDBY_ID): cv.declare_id(XR806UARTStandby),
        cv.Required(CONF_ENABLED): cv.boolean,
        # The hardware timer reaches about 18.6 hours.
        cv.Optional(CONF_WAKE_AFTER, default="3s"): cv.All(
            cv.positive_time_period_milliseconds,
            cv.Range(
                min=cv.TimePeriod(milliseconds=500),
                max=cv.TimePeriod(hours=12),
            ),
        ),
        cv.Optional(CONF_QUIET_TIME, default="250ms"): cv.All(
            cv.positive_time_period_milliseconds,
            cv.Range(
                min=cv.TimePeriod(milliseconds=200),
                max=cv.TimePeriod(milliseconds=30000),
            ),
        ),
        cv.Optional(CONF_MIN_AWAKE_TIME, default="5s"): cv.All(
            cv.positive_time_period_milliseconds,
            cv.Range(
                min=cv.TimePeriod(milliseconds=1000),
                max=cv.TimePeriod(milliseconds=60000),
            ),
        ),
        cv.Optional(CONF_WAKE_PIN): validate_wake_pin,
        cv.Optional(CONF_WAKE_EDGE): cv.one_of("falling", "rising", lower=True),
        cv.Optional(CONF_REQUIRE_EXTERNAL_SYNC, default=False): cv.boolean,
    }
).extend(cv.COMPONENT_SCHEMA)

# The API connection is handed to the changed WLAN firmware's TCP keepalive, which sends a list of pre-encrypted
# PingResponses while the CPU sleeps; after the wake the host takes the connection back where the firmware left it.
# Frames the firmware can send in one sleep: its list holds 30 frames of an encrypted PingResponse (FRAME_BYTES in
# api_keepalive_offload.cpp and keepalive.c), and one stays with the host to answer Home Assistant's ping.
HA_KEEPALIVE_MAX_FRAMES = 29
# The firmware stops this long before wake_after, so that Home Assistant's own ping wakes the host (two
# PEER_IDLE_PING_MS in api_keepalive_offload.cpp).
HA_PING_WAIT_S = 40
HA_WIFI_FW_KEEPALIVE_SCHEMA = cv.Schema(
    {
        cv.Optional(CONF_ENABLED, default=False): cv.boolean,
        # Home Assistant pings after 20 s without a message from the device; the host also needs a few seconds
        # before standby (api_keepalive_offload.cpp, PEER_PING_LIMIT_MS). With 12 s a host that is awake for 5 s
        # has to send one more PingResponse and wait before every standby.
        cv.Optional(CONF_PING_INTERVAL, default="10s"): cv.All(
            cv.positive_time_period_seconds,
            cv.Range(min=cv.TimePeriod(seconds=1), max=cv.TimePeriod(seconds=12)),
        ),
        cv.Optional(CONF_HOST_SLEEP, default=True): cv.boolean,
        # False: boot with the stock WLAN firmware and load the changed one a minute later, so a broken firmware
        # still leaves time for an OTA update. True: load it at boot; after three starts without a confirmed
        # connection the stock firmware is used until the next update.
        cv.Optional(CONF_LOAD_AT_BOOT, default=False): cv.boolean,
    }
)


def ha_wifi_fw_keepalive(config: ConfigType) -> ConfigType | None:
    """Return the ha_wifi_fw_keepalive block when it is enabled."""
    keepalive = config.get(CONF_HA_WIFI_FW_KEEPALIVE)
    return keepalive if keepalive is not None and keepalive[CONF_ENABLED] else None


# The first versions of these options took a whole number of milliseconds.
_OLD_MS_KEYS = {
    CONF_WAKE_AFTER: "wake_after_ms",
    CONF_QUIET_TIME: "quiet_ms",
    CONF_MIN_AWAKE_TIME: "min_awake_ms",
}


def _old_ms_value(old_key: str) -> Callable[[ConfigType], ConfigType]:
    """The old keys took a bare number of milliseconds; give it the unit the new keys need."""

    def validator(config: ConfigType) -> ConfigType:
        if isinstance(config, dict) and isinstance(config.get(old_key), int):
            config = {**config, old_key: f"{config[old_key]}ms"}
        return config

    return validator


def _renamed_ms_keys() -> list[Callable[[ConfigType], ConfigType]]:
    """Accept the old millisecond keys of the native XR806 port, with a deprecation warning."""
    validators = []
    for key, old_key in _OLD_MS_KEYS.items():
        validators.append(_old_ms_value(old_key))
        validators.append(
            cv.rename_key(old_key, key, removed_in="2027.6.0", component="xr806")
        )
    return validators


def _ignored_option(key: str, reason: str) -> Callable[[object], object]:
    """An option of the native XR806 port that has no effect here."""

    def validator(value: object) -> object:
        _LOGGER.warning("xr806: '%s' is ignored: %s", key, reason)
        return value

    return validator


COMPONENT_SCHEMA = {
    cv.GenerateID(CONF_TUYA_HOST_ID): cv.declare_id(XR806TuyaLowPowerHost),
    cv.Optional(CONF_POWER_SUPPLY, default="ldo"): cv.one_of(
        *POWER_SUPPLIES, lower=True
    ),
    cv.Optional(CONF_WLAN, default={}): XR806_WLAN_SCHEMA,
    cv.Optional(CONF_STANDBY): cv.All(*_renamed_ms_keys(), STANDBY_SCHEMA),
    cv.GenerateID(CONF_WLAN_FW_SWAP_ID): cv.declare_id(XR806WlanFirmwareSwap),
    cv.Optional(CONF_HA_WIFI_FW_KEEPALIVE): HA_WIFI_FW_KEEPALIVE_SCHEMA,
    # Logs the WLAN core's timers, clock and the driver's frame counters around every standby.
    cv.Optional(CONF_DIAGNOSE_WLAN_SLEEP, default=False): cv.boolean,
    # Options of the native XR806 port, so its configurations keep validating
    cv.Optional(CONF_LOWPOWER): cv.All(
        cv.boolean,
        _ignored_option(CONF_LOWPOWER, "'standby:' enables power management"),
    ),
    cv.Optional(CONF_OTA_DIAGNOSTIC_READONLY): cv.All(
        cv.boolean,
        _ignored_option(
            CONF_OTA_DIAGNOSTIC_READONLY, "the LibreTiny OTA has no diagnostic mode"
        ),
    ),
    cv.Optional(CONF_TOOLCHAIN): cv.All(
        cv.string, _ignored_option(CONF_TOOLCHAIN, "LibreTiny builds with PlatformIO")
    ),
}


# UART0: TX PB0, RX PB1 (on Tuya WXU modules, the line to the MCU)
_UART0_PINS = (32, 33)


def _final_validate_logger_uart() -> None:
    full_config = fv.full_config.get()
    logger_config = full_config.get("logger")
    if (
        logger_config is None
        or str(logger_config.get("hardware_uart", "")).upper() != "UART0"
    ):
        return
    for index, uart in enumerate(full_config.get("uart", [])):
        for key in ("tx_pin", "rx_pin"):
            if (pin := uart.get(key)) is not None and pin["number"] in _UART0_PINS:
                raise cv.Invalid(
                    "logger hardware_uart UART0 would send the logs on the uart bus "
                    "(PB0/PB1); keep the logger on UART2",
                    path=["uart", index, key],
                )


def _final_validate_options(config: ConfigType) -> ConfigType:
    _final_validate_logger_uart()
    if config[CONF_POWER_SUPPLY] != "ldo" and config[CONF_BOARD] in LDO_BOARDS:
        raise cv.Invalid(
            f"The {config[CONF_BOARD]} module makes its core voltage with the internal LDO",
            path=[CONF_POWER_SUPPLY],
        )
    wlan = config[CONF_WLAN]
    standby = config.get(CONF_STANDBY)
    if wlan[CONF_NETWORK_SUSPEND] and standby is None:
        raise cv.Invalid(
            "xr806.wlan.network_suspend requires xr806.standby",
            path=[CONF_WLAN, CONF_NETWORK_SUSPEND],
        )
    if wlan[CONF_STAY_CONNECTED]:
        if standby is None:
            raise cv.Invalid(
                "xr806.wlan.stay_connected requires xr806.standby",
                path=[CONF_WLAN, CONF_STAY_CONNECTED],
            )
        if wlan[CONF_NETWORK_SUSPEND]:
            raise cv.Invalid(
                "xr806.wlan.stay_connected and network_suspend exclude each other",
                path=[CONF_WLAN, CONF_STAY_CONNECTED],
            )
        # Only a radio in power save mode stays associated while the CPU sleeps.
        wifi_config = fv.full_config.get().get("wifi")
        if wifi_config is None:
            raise cv.Invalid(
                "xr806.wlan.stay_connected requires wifi",
                path=[CONF_WLAN, CONF_STAY_CONNECTED],
            )
        if str(wifi_config.get("power_save_mode", "NONE")).upper() == "NONE":
            raise cv.Invalid(
                "xr806.wlan.stay_connected requires wifi power_save_mode light or high",
                path=[CONF_WLAN, CONF_STAY_CONNECTED],
            )
    _final_validate_ha_wifi_fw_keepalive(config)
    if standby is None:
        return config
    if not standby[CONF_ENABLED]:
        raise cv.Invalid("Remove xr806.standby when disabled", path=[CONF_STANDBY])
    if (CONF_WAKE_PIN in standby) != (CONF_WAKE_EDGE in standby):
        raise cv.Invalid(
            "xr806.standby requires explicit wake_pin and wake_edge together",
            path=[CONF_STANDBY],
        )
    if (gpio := standby.get(CONF_WAKE_PIN)) is not None and (
        pins.PIN_SCHEMA_REGISTRY.get_count("xr806", "xr806", gpio)
    ):
        # The standby call configures wake_pin directly, so ESPHome's duplicate-pin check cannot see it.
        raise cv.Invalid(
            f"xr806.standby.wake_pin PA{gpio} must be dedicated: "
            "another component already uses this GPIO",
            path=[CONF_STANDBY, CONF_WAKE_PIN],
        )
    _final_validate_standby_reachable(config)
    return config


def _final_validate_ha_wifi_fw_keepalive(config: ConfigType) -> None:
    if (keepalive := ha_wifi_fw_keepalive(config)) is None:
        return
    if not config[CONF_WLAN][CONF_STAY_CONNECTED]:
        raise cv.Invalid(
            f"xr806.{CONF_HA_WIFI_FW_KEEPALIVE} requires xr806.wlan.stay_connected",
            path=[CONF_HA_WIFI_FW_KEEPALIVE],
        )
    api_config = fv.full_config.get().get("api")
    if api_config is None or CONF_KEY not in api_config.get(CONF_ENCRYPTION, {}):
        raise cv.Invalid(
            f"xr806.{CONF_HA_WIFI_FW_KEEPALIVE} requires api with an encryption key",
            path=[CONF_HA_WIFI_FW_KEEPALIVE],
        )
    # The firmware sends a frame every ping_interval until HA_PING_WAIT_S before wake_after, and its frame list
    # is limited. With Home Assistant connected, a longer sleep ends when the list is used up.
    interval_s = keepalive[CONF_PING_INTERVAL].total_seconds
    longest_s = HA_PING_WAIT_S + interval_s * HA_KEEPALIVE_MAX_FRAMES
    if config[CONF_STANDBY][CONF_WAKE_AFTER].total_milliseconds > longest_s * 1000:
        _LOGGER.warning(
            "xr806.standby.wake_after needs more than %d keepalive frames at a "
            "ping_interval of %d s; while Home Assistant is connected the device "
            "wakes after about %d s",
            HA_KEEPALIVE_MAX_FRAMES,
            interval_s,
            longest_s,
        )


def _final_validate_standby_reachable(config: ConfigType) -> None:
    """Refuse configurations in which a service owner never lets the chip sleep."""
    full_config = fv.full_config.get()
    wlan = config[CONF_WLAN]
    uart_configs = full_config.get("uart", [])
    # UART_BUSY has a single owner, and only the Tuya low_power host owns the UART.
    if len(uart_configs) > 1:
        raise cv.Invalid("xr806.standby supports one uart bus", path=[CONF_STANDBY])
    tuya_config = full_config.get("tuya")
    if uart_configs and not (
        isinstance(tuya_config, dict) and tuya_config.get(CONF_PROTOCOL) == "low_power"
    ):
        raise cv.Invalid(
            "xr806.standby with a uart bus needs tuya with protocol: low_power, "
            "which decides with the MCU when the UART is idle",
            path=[CONF_STANDBY],
        )
    if "wifi" in full_config and not (
        wlan[CONF_NETWORK_SUSPEND] or wlan[CONF_STAY_CONNECTED]
    ):
        raise cv.Invalid(
            "xr806.standby with wifi needs xr806.wlan network_suspend or stay_connected; "
            "otherwise the WLAN link never lets the chip sleep",
            path=[CONF_WLAN],
        )
    if (api_config := full_config.get("api")) is not None and (
        "outgoing_connection" in api_config
    ):
        raise cv.Invalid(
            "xr806.standby does not support api outgoing_connection, "
            "which can start network work at any time",
            path=[CONF_STANDBY],
        )
    mqtt_config = full_config.get("mqtt")
    if wlan[CONF_STAY_CONNECTED] and mqtt_config is not None:
        # The client pings once a keepalive has passed, and brokers drop it after 1.5 keepalives,
        # so the chip must wake up at least twice per keepalive.
        keepalive = mqtt_config[CONF_KEEPALIVE]
        if (
            config[CONF_STANDBY][CONF_WAKE_AFTER].total_milliseconds * 2
            > keepalive.total_milliseconds
        ):
            raise cv.Invalid(
                f"With mqtt and xr806.wlan.stay_connected, xr806.standby.wake_after must be at "
                f"most half the mqtt keepalive ({keepalive}), or the broker drops the connection",
                path=[CONF_STANDBY, CONF_WAKE_AFTER],
            )
    if not wlan[CONF_NETWORK_SUSPEND]:
        return
    if any(
        item.get(CONF_PLATFORM) != "web_server" for item in full_config.get("ota", [])
    ):
        raise cv.Invalid(
            "xr806.wlan.network_suspend works only with ota platform web_server: the "
            "native OTA listener cannot be parked; use stay_connected instead",
            path=[CONF_WLAN, CONF_NETWORK_SUSPEND],
        )
    for domain, domain_config in (("api", api_config), ("mqtt", mqtt_config)):
        if (
            domain_config is not None
            and domain_config[CONF_REBOOT_TIMEOUT].total_milliseconds
        ):
            raise cv.Invalid(
                f"With xr806.wlan.network_suspend, no {domain} connection lasts through a "
                f"standby: set {domain} reboot_timeout: 0s, or the device keeps rebooting",
                path=[CONF_WLAN, CONF_NETWORK_SUSPEND],
            )


FINAL_VALIDATE_SCHEMA = _final_validate_options


async def _register_component(var: cg.MockObj, config: ConfigType) -> None:
    """Register a component of this platform, logged under the name "xr806".

    Core names a component after the module that registers it, which would be "xr806.schema" here.
    """
    await cg.register_component(var, config)
    cg.add(var.set_component_source_(register_component_source("xr806")))


async def _tuya_low_power_host(host_id: ID, tuya_config: ConfigType) -> None:
    """Connect a Tuya hub running protocol low_power to XR806 power management."""
    tuya = await cg.get_variable(tuya_config[CONF_ID])
    uart = await cg.get_variable(tuya_config[CONF_UART_ID])
    cg.add_global(
        cg.RawStatement('#include "esphome/components/xr806/tuya_low_power_host.h"')
    )
    host = cg.new_Pvariable(host_id, tuya, uart)
    await _register_component(host, {})


async def _participant(header: str, var_id: ID, *args: object) -> cg.MockObj:
    cg.add_global(cg.RawStatement(f'#include "esphome/components/xr806/{header}"'))
    var = cg.new_Pvariable(var_id, *args)
    await _register_component(var, {})
    return var


async def _standby_to_code(config: ConfigType) -> None:
    cfg = config[CONF_STANDBY]
    cg.add_define("USE_XR806_STANDBY_CONTROLLER")
    cg.add_global(
        cg.RawStatement('#include "esphome/components/xr806/standby_controller.h"')
    )
    controller = cg.new_Pvariable(cfg[CONF_ID])
    cg.add(controller.set_wake_after_ms(cfg[CONF_WAKE_AFTER].total_milliseconds))
    cg.add(controller.set_quiet_ms(cfg[CONF_QUIET_TIME].total_milliseconds))
    cg.add(controller.set_min_awake_ms(cfg[CONF_MIN_AWAKE_TIME].total_milliseconds))
    if (safe_mode := CORE.config.get("safe_mode")) is not None:
        # Stay awake until safe_mode has seen the boot through, so a crash in the first standby counts
        # as a failed boot only if it really is one, and OTA stays reachable after every restart.
        cg.add(
            controller.set_boot_hold_ms(
                safe_mode["boot_is_good_after"].total_milliseconds + BOOT_HOLD_MARGIN_MS
            )
        )
    if (wake_pin := cfg.get(CONF_WAKE_PIN)) is not None:
        cg.add(controller.set_wake_pin(wake_pin))
    cg.add(controller.set_wake_falling(cfg.get(CONF_WAKE_EDGE, "falling") == "falling"))
    # Transports which are absent can never have work in flight. Present transports keep
    # their initial busy vote until their owner votes idle.
    has_http = any(domain in CORE.config for domain in ("web_server", "captive_portal"))
    cg.add(controller.set_no_uart("uart" not in CORE.config))
    cg.add(controller.set_no_network("wifi" not in CORE.config))
    cg.add(controller.set_no_api("api" not in CORE.config))
    cg.add(controller.set_no_ota("ota" not in CORE.config))
    cg.add(controller.set_no_mdns("mdns" not in CORE.config))
    cg.add(controller.set_no_http(not has_http))
    cg.add(controller.set_no_mqtt("mqtt" not in CORE.config))
    cg.add(controller.set_external_sync_required(cfg[CONF_REQUIRE_EXTERNAL_SYNC]))
    cg.add(controller.set_require_uart_participant("uart" in CORE.config))
    cg.add(controller.set_stay_connected(config[CONF_WLAN][CONF_STAY_CONNECTED]))
    await _register_component(controller, cfg)

    if uart_configs := CORE.config.get("uart"):
        cg.add_define("USE_XR806_UART_STANDBY")
        uart = await cg.get_variable(uart_configs[0][CONF_ID])
        await _participant("uart_standby.h", cfg[CONF_UART_STANDBY_ID], uart)
    if has_http:
        cg.add_define("USE_XR806_HTTP_STANDBY")
        await _participant("http_standby.h", cfg[CONF_HTTP_STANDBY_ID])
    if "api" in CORE.config:
        api_standby = await _participant("api_standby.h", cfg[CONF_API_STANDBY_ID])
        if (keepalive := ha_wifi_fw_keepalive(config)) is not None:
            cg.add_define("USE_XR806_API_KEEPALIVE_OFFLOAD")
            if keepalive[CONF_LOAD_AT_BOOT]:
                cg.add_define("USE_XR806_WLAN_FW_LOAD_AT_BOOT")
            # The offload takes the frames the API writes, and the WLAN driver's firmware reads get the changed
            # firmware; xr806_wlan_fw.py builds that firmware and links it into the application.
            for symbol in ("lwip_write", "lwip_writev", "image_rw"):
                cg.add_build_flag(f"-Wl,--wrap={symbol}")
            # post: the link target exists by then, so the firmware can be made a dependency of it.
            cg.add_platformio_option(
                "extra_scripts",
                [
                    f"post:{Path(__file__).parent / 'build_support' / 'xr806_wlan_fw.py.script'}"
                ],
            )
            await _participant("wlan_fw_swap.h", config[CONF_WLAN_FW_SWAP_ID])
            cg.add(
                api_standby.set_keepalive_offload(
                    keepalive[CONF_PING_INTERVAL].total_seconds,
                    keepalive[CONF_HOST_SLEEP],
                )
            )
    if "mqtt" in CORE.config:
        await _participant("mqtt_standby.h", cfg[CONF_MQTT_STANDBY_ID])
    if "mdns" in CORE.config:
        await _participant("mdns_standby.h", cfg[CONF_MDNS_STANDBY_ID])
    if ota_configs := CORE.config.get("ota"):
        ota.request_ota_state_listeners()
        ota_guard = await _participant("standby_ota_guard.h", cfg[CONF_OTA_GUARD_ID])
        # Web server uploads share the HTTP listener and its vote; native OTA has a listener of its own.
        cg.add(
            ota_guard.set_http_only(
                all(item.get("platform") == "web_server" for item in ota_configs)
            )
        )


async def component_extra_to_code(config: ConfigType) -> None:
    if config[CONF_POWER_SUPPLY] == "dcdc":
        # Selects the SDK configuration and the bootloader for the DC-DC converter
        cg.add_platformio_option("board_build.xr806_power", "dcdc")

    if config[CONF_DIAGNOSE_WLAN_SLEEP]:
        cg.add_define("USE_XR806_WLAN_SLEEP_DIAG")
    if CONF_STANDBY in config:
        await _standby_to_code(config)

    if "wifi" in CORE.config:
        wlan = config[CONF_WLAN]
        cg.add_global(cg.RawStatement("#include <xr806_pm.h>"))
        cg.add(
            cg.RawExpression(
                f"xr806_wlan_set_power_save({wlan[CONF_DTIM]}, {wlan[CONF_LISTEN_INTERVAL]})"
            )
        )
        if CONF_STANDBY in config:
            # Owns NETWORK_BUSY and the WLAN wakelock; parks the link only with network_suspend.
            await _participant(
                "wifi_standby.h",
                wlan[CONF_ID],
                wlan[CONF_NETWORK_SUSPEND],
                wlan[CONF_STAY_CONNECTED],
            )

    tuya_config = CORE.config.get("tuya")
    # An AutoLoad marker (tuya loaded only as a base class) is not a configuration.
    if isinstance(tuya_config, dict) and tuya_config.get(CONF_PROTOCOL) == "low_power":
        await _tuya_low_power_host(config[CONF_TUYA_HOST_ID], tuya_config)
