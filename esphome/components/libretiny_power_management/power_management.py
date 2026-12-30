"""Light sleep with the Wi-Fi link kept up, for LibreTiny chips."""

import logging

from esphome import final_validate as fv, pins
import esphome.codegen as cg
from esphome.components import (
    api,
    libretiny,
    mqtt,
    ota,
    power_management,
    safe_mode,
    tuya,
    uart,
    wifi,
)
from esphome.components.libretiny.const import FAMILY_XR806
import esphome.config_validation as cv
from esphome.const import CONF_ID, CONF_UART_ID, CONF_WAKEUP_PIN
from esphome.core import CORE, ID
from esphome.types import ConfigType

from . import DOMAIN, request_participant_slot

_LOGGER = logging.getLogger(__name__)

CODEOWNERS = ["@bavci1988"]
DEPENDENCIES = ["libretiny"]

CONF_WAKE_AFTER = "wake_after"
CONF_QUIET_TIME = "quiet_time"
CONF_MIN_AWAKE_TIME = "min_awake_time"
CONF_WAKEUP_EDGE = "wakeup_edge"
CONF_NETWORK = "network"
CONF_SLEEP_INTERVAL = "sleep_interval"
CONF_LISTEN_INTERVAL = "listen_interval"
CONF_LOOP_INTERVAL = "loop_interval"
CONF_WIFI_ID = "wifi_id"
CONF_API_ID = "api_id"
CONF_HTTP_ID = "http_id"
# Not "mqtt_id": the mqtt component takes every mqtt_id in the config for an MQTT entity
CONF_MQTT_STANDBY_ID = "mqtt_standby_id"
CONF_MDNS_ID = "mdns_id"
CONF_OTA_ID = "ota_id"
CONF_HA_WIFI_FW_KEEPALIVE = "ha_wifi_fw_keepalive"
CONF_PING_INTERVAL = "ping_interval"
CONF_HOST_SLEEP = "host_sleep"
CONF_LOAD_AT_BOOT = "load_at_boot"
CONF_FIRMWARE_ID = "firmware_id"
CONF_DIAGNOSE_WLAN_SLEEP = "diagnose_wlan_sleep"
CONF_WLAN_SLEEP_DIAG_ID = "wlan_sleep_diag_id"
CONF_TUYA_LOW_POWER = "tuya_low_power"
CONF_TUYA_ID = "tuya_id"
CONF_UART_STANDBY_ID = "uart_standby_id"

NETWORK_STAY_CONNECTED = "stay_connected"
NETWORK_SUSPEND = "suspend"

# How a family sleeps: on request (lt_light_sleep_enter) or by itself while idle (lt_light_sleep_allow)
SLEEP_ON_REQUEST = "on_request"
SLEEP_AUTO = "auto"
FAMILY_SLEEP = {FAMILY_XR806: SLEEP_ON_REQUEST}
# GPIOs that can wake the chip from a sleep on request. XR806: PA10 to PA23 are wake inputs; PA21 and PA22 carry
# the log UART, PA23 selects the boot mode.
FAMILY_WAKEUP_PINS = {FAMILY_XR806: range(10, 21)}
# safe_mode counts from its own setup(), a little after boot
BOOT_HOLD_MARGIN_MS = 2000

ns = cg.esphome_ns.namespace("libretiny_power_management")
StandbyController = ns.class_(
    "StandbyController", power_management.PowerManagementComponent
)
StandbyPolicy = ns.class_("StandbyPolicy")
StandbyWiFi = ns.class_("StandbyWiFi", cg.Component)
StandbyAPI = ns.class_("StandbyAPI", cg.Component)
StandbyHTTP = ns.class_("StandbyHTTP", cg.Component)
StandbyMQTT = ns.class_("StandbyMQTT", cg.Component)
StandbyMDNS = ns.class_("StandbyMDNS", cg.Component)
StandbyOTAGuard = ns.class_("StandbyOTAGuard", cg.Component)
XR806WiFiKeepalive = ns.class_("XR806WiFiKeepalive", cg.Component)
XR806WlanFirmwareSwap = ns.class_("XR806WlanFirmwareSwap", cg.Component)
XR806WlanSleepDiag = ns.class_("XR806WlanSleepDiag", cg.Component)
StandbyUART = ns.class_("StandbyUART", cg.Component)
TuyaHost = ns.class_("TuyaHost", cg.Component)

# The MCU decides when the module may sleep; the host owns the MCU UART
TUYA_LOW_POWER_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(TuyaHost),
        cv.GenerateID(CONF_UART_STANDBY_ID): cv.declare_id(StandbyUART),
        cv.Required(CONF_TUYA_ID): cv.use_id(tuya.TuyaLowPowerUART),
        cv.Required(CONF_UART_ID): cv.use_id(uart.UARTComponent),
    }
)

# XR806: the API connection is handed to the changed WLAN firmware's TCP keepalive, which sends a list of
# pre-encrypted PingResponses while the CPU sleeps; after the wake the host takes the connection back where the
# firmware left it. Frames the firmware can send in one sleep: its list holds 30 frames of an encrypted PingResponse
# (XR806_KEEPALIVE_FRAME_BYTES), and one stays with the host to answer Home Assistant's ping.
HA_KEEPALIVE_MAX_FRAMES = 29
# The firmware stops this long before wake_after, so that Home Assistant's own ping wakes the host (two
# PEER_IDLE_PING_MS in xr806_wifi_keepalive.cpp).
HA_PING_WAIT_S = 40
# PEER_PING_LIMIT_MS and SETTLE_MS in xr806_wifi_keepalive.cpp: the keepalive refreshes Home Assistant's idle timer
# once the last write plus ping_interval passes the limit, and waits SETTLE_MS after that
HA_PEER_PING_LIMIT_MS = 17000
HA_SETTLE_MS = 2000
# Both steps run only on main loop passes, which can take longer than 16 ms each; the drain of the other
# services comes on top. Room for that, so the keepalive does not refresh again before the quiet time is over.
HA_TIMING_SLACK_MS = 500
HA_WIFI_FW_KEEPALIVE_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(XR806WiFiKeepalive),
        cv.GenerateID(CONF_FIRMWARE_ID): cv.declare_id(XR806WlanFirmwareSwap),
        # Home Assistant pings after 20 s without a message from the device; the host also needs a few seconds
        # before standby (PEER_PING_LIMIT_MS). With 12 s a host that is awake for 5 s has to send one more
        # PingResponse and wait before every standby.
        cv.Optional(CONF_PING_INTERVAL, default="10s"): cv.All(
            cv.positive_time_period_seconds,
            cv.Range(min=cv.TimePeriod(seconds=1), max=cv.TimePeriod(seconds=12)),
        ),
        cv.Optional(CONF_HOST_SLEEP, default=True): cv.boolean,
        # False: boot with the stock WLAN firmware and load the changed one a minute later, so a broken firmware
        # still leaves time for an OTA update. True: load it at boot; after three starts without a confirmed
        # connection the stock firmware is used until the next update.
        cv.Optional(CONF_LOAD_AT_BOOT, default=False): cv.boolean,
        # Measuring aid: logs the WLAN core's state around every standby and where the time awake goes
        # (xr806_wlan_sleep_diag.h)
        cv.Optional(CONF_DIAGNOSE_WLAN_SLEEP, default=False): cv.boolean,
        cv.GenerateID(CONF_WLAN_SLEEP_DIAG_ID): cv.declare_id(XR806WlanSleepDiag),
    }
)


def _time_range(minimum: cv.TimePeriod, maximum: cv.TimePeriod) -> cv.All:
    return cv.All(
        cv.positive_time_period_milliseconds, cv.Range(min=minimum, max=maximum)
    )


CONFIG_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(StandbyController),
            cv.GenerateID(CONF_WIFI_ID): cv.declare_id(StandbyWiFi),
            cv.GenerateID(CONF_API_ID): cv.declare_id(StandbyAPI),
            cv.GenerateID(CONF_HTTP_ID): cv.declare_id(StandbyHTTP),
            cv.GenerateID(CONF_MQTT_STANDBY_ID): cv.declare_id(StandbyMQTT),
            cv.GenerateID(CONF_MDNS_ID): cv.declare_id(StandbyMDNS),
            cv.GenerateID(CONF_OTA_ID): cv.declare_id(StandbyOTAGuard),
            # The XR806 wake timer reaches about 18.6 hours
            cv.Optional(CONF_WAKE_AFTER, default="3s"): _time_range(
                cv.TimePeriod(milliseconds=500), cv.TimePeriod(hours=12)
            ),
            cv.Optional(CONF_QUIET_TIME, default="250ms"): _time_range(
                cv.TimePeriod(milliseconds=200), cv.TimePeriod(seconds=30)
            ),
            cv.Optional(CONF_MIN_AWAKE_TIME, default="5s"): _time_range(
                cv.TimePeriod(seconds=1), cv.TimePeriod(seconds=60)
            ),
            cv.Optional(CONF_WAKEUP_PIN): pins.internal_gpio_input_pin_number,
            cv.Optional(CONF_WAKEUP_EDGE): cv.one_of("falling", "rising", lower=True),
            cv.Optional(CONF_NETWORK, default=NETWORK_STAY_CONNECTED): cv.one_of(
                NETWORK_STAY_CONNECTED, NETWORK_SUSPEND, lower=True
            ),
            cv.Optional(CONF_SLEEP_INTERVAL, default=1): cv.int_range(min=1, max=30),
            cv.Optional(CONF_LISTEN_INTERVAL, default=0): cv.int_range(min=0, max=30),
            cv.Optional(CONF_HA_WIFI_FW_KEEPALIVE): HA_WIFI_FW_KEEPALIVE_SCHEMA,
            cv.Optional(CONF_TUYA_LOW_POWER): TUYA_LOW_POWER_SCHEMA,
            cv.Optional(CONF_LOOP_INTERVAL): _time_range(
                cv.TimePeriod(milliseconds=16), cv.TimePeriod(seconds=10)
            ),
        }
    ).extend(cv.COMPONENT_SCHEMA),
    cv.has_none_or_all_keys(CONF_WAKEUP_PIN, CONF_WAKEUP_EDGE),
)


def _sleep_mode() -> str | None:
    return FAMILY_SLEEP.get(libretiny.get_libretiny_family())


def _final_validate_ha_wifi_fw_keepalive(config: ConfigType, family: str) -> None:
    if (keepalive := config.get(CONF_HA_WIFI_FW_KEEPALIVE)) is None:
        return
    if family != FAMILY_XR806:
        raise cv.Invalid(
            f"{CONF_HA_WIFI_FW_KEEPALIVE} is only available on XR806",
            path=[CONF_HA_WIFI_FW_KEEPALIVE],
        )
    if config[CONF_NETWORK] != NETWORK_STAY_CONNECTED:
        raise cv.Invalid(
            f"{CONF_HA_WIFI_FW_KEEPALIVE} needs {CONF_NETWORK}: {NETWORK_STAY_CONNECTED}",
            path=[CONF_HA_WIFI_FW_KEEPALIVE],
        )
    if "api" not in fv.full_config.get():
        raise cv.Invalid(
            f"{CONF_HA_WIFI_FW_KEEPALIVE} needs api", path=[CONF_HA_WIFI_FW_KEEPALIVE]
        )
    interval_ms = keepalive[CONF_PING_INTERVAL].total_milliseconds
    quiet_budget_ms = (
        HA_PEER_PING_LIMIT_MS - HA_SETTLE_MS - HA_TIMING_SLACK_MS - interval_ms
    )
    if config[CONF_QUIET_TIME].total_milliseconds >= quiet_budget_ms:
        raise cv.Invalid(
            f"With {CONF_HA_WIFI_FW_KEEPALIVE} and a {CONF_PING_INTERVAL} of {interval_ms} ms, "
            f"{CONF_QUIET_TIME} must stay below {max(quiet_budget_ms, 0)} ms, or the chip never sleeps",
            path=[CONF_QUIET_TIME],
        )
    # The firmware sends a frame every ping_interval until HA_PING_WAIT_S before wake_after, and its frame list
    # is limited. With Home Assistant connected, a longer sleep ends when the list is used up.
    interval_s = keepalive[CONF_PING_INTERVAL].total_seconds
    longest_s = HA_PING_WAIT_S + interval_s * HA_KEEPALIVE_MAX_FRAMES
    if config[CONF_WAKE_AFTER].total_milliseconds > longest_s * 1000:
        _LOGGER.warning(
            "%s needs more than %d keepalive frames at a ping_interval of %d s; while Home Assistant is "
            "connected the device wakes after about %d s",
            CONF_WAKE_AFTER,
            HA_KEEPALIVE_MAX_FRAMES,
            interval_s,
            longest_s,
        )


_validate_single_instance = fv.unique_platform_key(
    domain=power_management.DOMAIN,
    platform=DOMAIN,
    message=f"Only one {DOMAIN} instance is allowed",
)


def _final_validate(config: ConfigType) -> ConfigType:
    _validate_single_instance(config)
    family = libretiny.get_libretiny_family()
    if (mode := _sleep_mode()) is None:
        raise cv.Invalid(f"{DOMAIN} is not supported on {family}")
    if (pin := config.get(CONF_WAKEUP_PIN)) is not None and (
        mode != SLEEP_ON_REQUEST or pin not in FAMILY_WAKEUP_PINS.get(family, ())
    ):
        raise cv.Invalid(
            f"GPIO{pin} cannot wake the {family} from light sleep",
            path=[CONF_WAKEUP_PIN],
        )
    if CONF_LOOP_INTERVAL in config and mode != SLEEP_AUTO:
        raise cv.Invalid(
            f"{CONF_LOOP_INTERVAL} applies only to chips that sleep by themselves",
            path=[CONF_LOOP_INTERVAL],
        )
    _final_validate_ha_wifi_fw_keepalive(config, family)
    full_config = fv.full_config.get()
    if "uart" in full_config and CONF_TUYA_LOW_POWER not in config:
        raise cv.Invalid(
            f"{DOMAIN} with a uart bus needs {CONF_TUYA_LOW_POWER}: the MCU must agree before a sleep "
            "cuts off its transfers"
        )
    # The host watches and switches the receiver of its uart_id, so it must be the bus the hub talks on
    if (
        low_power := config.get(CONF_TUYA_LOW_POWER)
    ) is not None and not uart.subtree_references_uart(
        fv.get_declaring_config(low_power[CONF_TUYA_ID]), str(low_power[CONF_UART_ID])
    ):
        raise cv.Invalid(
            f"{CONF_UART_ID} must be the UART of the Tuya hub '{low_power[CONF_TUYA_ID]}'",
            path=[CONF_TUYA_LOW_POWER, CONF_UART_ID],
        )
    suspend = config[CONF_NETWORK] == NETWORK_SUSPEND
    # Only a station in power save mode stays associated while the chip sleeps
    if (
        not suspend
        and (mode_of_wifi := wifi.configured_power_save_mode()) is not None
        and str(mode_of_wifi).upper() == "NONE"
    ):
        raise cv.Invalid(
            f"{CONF_NETWORK}: {NETWORK_STAY_CONNECTED} needs wifi power_save_mode light or high",
            path=[CONF_NETWORK],
        )
    if suspend and mode != SLEEP_ON_REQUEST:
        raise cv.Invalid(
            f"{CONF_NETWORK}: {NETWORK_SUSPEND} needs a chip that sleeps on request",
            path=[CONF_NETWORK],
        )
    # The client pings once a keepalive has passed, and brokers drop it after 1.5 keepalives,
    # so the chip must wake up at least twice per keepalive.
    if (
        not suspend
        and (keepalive := mqtt.configured_keepalive()) is not None
        and config[CONF_WAKE_AFTER].total_milliseconds * 2
        > keepalive.total_milliseconds
    ):
        raise cv.Invalid(
            f"With mqtt, {CONF_WAKE_AFTER} must be at most half the mqtt keepalive ({keepalive}), "
            "or the broker drops the connection",
            path=[CONF_WAKE_AFTER],
        )
    if not suspend:
        return config
    if ota.configured_platforms() - {"web_server"}:
        raise cv.Invalid(
            f"{CONF_NETWORK}: {NETWORK_SUSPEND} works only with ota platform web_server: the "
            f"native OTA listener cannot be parked; use {NETWORK_STAY_CONNECTED} instead",
            path=[CONF_NETWORK],
        )
    for domain, timeout in (
        ("api", api.configured_reboot_timeout()),
        ("mqtt", mqtt.configured_reboot_timeout()),
    ):
        if timeout is not None and timeout.total_milliseconds:
            raise cv.Invalid(
                f"With {CONF_NETWORK}: {NETWORK_SUSPEND}, no {domain} connection lasts through a sleep: "
                f"set {domain} reboot_timeout: 0s, or the device keeps rebooting",
                path=[CONF_NETWORK],
            )
    return config


FINAL_VALIDATE_SCHEMA = _final_validate


async def _participant(
    header: str, var_id: ID, *args: object, registers: bool = True
) -> cg.MockObj:
    cg.add_global(cg.RawStatement(f'#include "esphome/components/{DOMAIN}/{header}"'))
    var = cg.new_Pvariable(var_id, *args)
    await cg.register_component(var, {})
    if registers:
        request_participant_slot()
    return var


async def to_code(config: ConfigType) -> None:
    cg.add_define("USE_LIBRETINY_POWER_MANAGEMENT")
    var = cg.new_Pvariable(config[CONF_ID])
    await power_management.register_power_management(var, config)
    cg.add(var.set_wake_after_ms(config[CONF_WAKE_AFTER].total_milliseconds))
    cg.add(var.set_quiet_ms(config[CONF_QUIET_TIME].total_milliseconds))
    cg.add(var.set_min_awake_ms(config[CONF_MIN_AWAKE_TIME].total_milliseconds))
    if (boot_is_good_after := safe_mode.boot_is_good_after()) is not None:
        # Stay awake until safe_mode has seen the boot through, so a crash in the first sleep counts as a failed
        # boot only if it really is one, and OTA stays reachable after every restart.
        cg.add(
            var.set_boot_hold_ms(
                boot_is_good_after.total_milliseconds + BOOT_HOLD_MARGIN_MS
            )
        )
    if (pin := config.get(CONF_WAKEUP_PIN)) is not None:
        cg.add(var.set_wake_pin(pin, config[CONF_WAKEUP_EDGE] == "falling"))
    has_http = any(domain in CORE.config for domain in ("web_server", "captive_portal"))
    absent = [
        blocker
        for blocker, present in (
            ("UART_BUSY", "uart" in CORE.config),
            ("NETWORK_BUSY", "wifi" in CORE.config),
            ("API_BUSY", "api" in CORE.config),
            ("OTA_BUSY", "ota" in CORE.config),
            ("MDNS_BUSY", "mdns" in CORE.config),
            ("HTTP_BUSY", has_http),
            ("MQTT_BUSY", "mqtt" in CORE.config),
        )
        if not present
    ]
    if absent:
        cg.add(
            var.set_absent_services(
                cg.RawExpression(" | ".join(f"{StandbyPolicy}::{b}" for b in absent))
            )
        )
    tuya_low_power = config.get(CONF_TUYA_LOW_POWER)
    # With an MCU driver the MCU decides; without one nothing else asks for standby
    cg.add(var.set_external_sync_required(tuya_low_power is not None))
    cg.add(var.set_self_request(tuya_low_power is None))
    cg.add(var.set_require_uart_participant(tuya_low_power is not None))
    stay_connected = config[CONF_NETWORK] == NETWORK_STAY_CONNECTED
    cg.add(var.set_stay_connected(stay_connected))
    cg.add(
        var.set_sleep_interval(
            config[CONF_SLEEP_INTERVAL], config[CONF_LISTEN_INTERVAL]
        )
    )
    if (loop_interval := config.get(CONF_LOOP_INTERVAL)) is not None:
        cg.add(var.set_standby_loop_interval_ms(loop_interval.total_milliseconds))

    if "wifi" in CORE.config:
        await _participant(
            "standby_wifi.h", config[CONF_WIFI_ID], not stay_connected, stay_connected
        )
    if has_http:
        cg.add_define("USE_LIBRETINY_POWER_MANAGEMENT_HTTP")
        await _participant("standby_http.h", config[CONF_HTTP_ID])
    if "api" in CORE.config:
        api_standby = await _participant("standby_api.h", config[CONF_API_ID])
        if (keepalive := config.get(CONF_HA_WIFI_FW_KEEPALIVE)) is not None:
            cg.add_define("USE_LIBRETINY_POWER_MANAGEMENT_WIFI_KEEPALIVE")
            # LibreTiny builds the changed WLAN firmware and links it into the application
            cg.add_platformio_option("board_build.xr806_wlan_keepalive", "yes")
            if keepalive[CONF_LOAD_AT_BOOT]:
                cg.add_define("USE_LIBRETINY_POWER_MANAGEMENT_WIFI_FW_AT_BOOT")
                cg.add_platformio_option("board_build.xr806_wlan_fw_at_boot", "yes")
            if keepalive[CONF_DIAGNOSE_WLAN_SLEEP]:
                cg.add_define("USE_LIBRETINY_POWER_MANAGEMENT_WLAN_SLEEP_DIAG")
                await _participant(
                    "xr806_wlan_sleep_diag_participant.h",
                    keepalive[CONF_WLAN_SLEEP_DIAG_ID],
                )
            await _participant(
                "xr806_wifi_keepalive.h",
                keepalive[CONF_ID],
                api_standby,
                keepalive[CONF_PING_INTERVAL].total_seconds,
                keepalive[CONF_HOST_SLEEP],
            )
            await _participant(
                "xr806_wlan_fw_swap.h", keepalive[CONF_FIRMWARE_ID], registers=False
            )
    if "mqtt" in CORE.config:
        await _participant("standby_mqtt.h", config[CONF_MQTT_STANDBY_ID])
    if "mdns" in CORE.config:
        await _participant("standby_mdns.h", config[CONF_MDNS_ID])
    if "ota" in CORE.config:
        ota.request_ota_state_listeners()
        await _participant("standby_ota.h", config[CONF_OTA_ID])
    if tuya_low_power is not None:
        cg.add_define("USE_LIBRETINY_POWER_MANAGEMENT_TUYA")
        cg.add_define("USE_LIBRETINY_POWER_MANAGEMENT_UART")
        tuya_var = await cg.get_variable(tuya_low_power[CONF_TUYA_ID])
        uart_var = await cg.get_variable(tuya_low_power[CONF_UART_ID])
        await _participant("tuya_host.h", tuya_low_power[CONF_ID], tuya_var, uart_var)
        await _participant(
            "standby_uart.h",
            tuya_low_power[CONF_UART_STANDBY_ID],
            uart_var,
            registers=False,
        )
