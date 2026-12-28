"""Light sleep with the Wi-Fi link kept up, for LibreTiny chips."""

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
from esphome.components.libretiny.const import (
    FAMILY_BK7236,
    FAMILY_BK7239N,
    FAMILY_XR806,
)
import esphome.config_validation as cv
from esphome.const import CONF_ID, CONF_UART_ID, CONF_WAKEUP_PIN
from esphome.core import CORE, ID
from esphome.types import ConfigType

from . import DOMAIN, request_participant_slot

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
CONF_TUYA_LOW_POWER = "tuya_low_power"
CONF_TUYA_ID = "tuya_id"
CONF_UART_STANDBY_ID = "uart_standby_id"

NETWORK_STAY_CONNECTED = "stay_connected"
NETWORK_SUSPEND = "suspend"

# How a family sleeps: on request (lt_light_sleep_enter) or by itself while idle (lt_light_sleep_allow)
SLEEP_ON_REQUEST = "on_request"
SLEEP_AUTO = "auto"
FAMILY_SLEEP = {
    FAMILY_BK7236: SLEEP_AUTO,
    FAMILY_BK7239N: SLEEP_AUTO,
    FAMILY_XR806: SLEEP_ON_REQUEST,
}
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
        await _participant("standby_api.h", config[CONF_API_ID])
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
