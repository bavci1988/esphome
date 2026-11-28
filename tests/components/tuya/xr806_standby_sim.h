#pragma once

// A simulation of the TRV16's standby cycle on the build machine.
//
// Real code: the Tuya low_power handshake (TuyaUART) and the XR806 standby controller with its policy and state
// (esphome/components/xr806/standby_controller.cpp, compiled against stand-ins for the SDK headers).
// Models, written for this simulation: the bridge between the two, the Native API's standby owner with the
// keepalive hand-over, the other network services, the MCU, the WLAN driver's stay-awake timer, Home Assistant and
// the SDK's standby call. The time is simulated; a standby moves it to the next wake event.

#include <cstdint>
#include <string>
#include <vector>

namespace esphome::tuya::testing {

/// One run of the simulation. A mean of 0 switches that kind of event off.
struct StandbySimConfig {
  uint32_t seed{1};
  uint32_t duration_ms{20 * 60 * 1000};

  // As configured on the device
  uint32_t quiet_ms{250};
  uint32_t min_awake_ms{1000};
  uint32_t wake_after_ms{270000};
  uint32_t boot_hold_ms{0};
  uint8_t ping_interval_s{10};

  // The WLAN driver's stay-awake timer: started by broadcast frames after a DTIM beacon (at random, or in every
  // attempt between the keepalive hand-over's check and the commit), by a wake, and by a roam scan.
  uint32_t broadcast_mean_ms{0};
  bool broadcast_before_commit{false};
  uint32_t stay_awake_after_wake_ms{0};
  uint32_t roam_scan_every_wakes{0};
  uint32_t roam_scan_ms{1500};

  // The MCU: reports of its own, and times in which it does not answer at all
  uint32_t mcu_event_mean_ms{0};
  uint32_t mcu_deaf_mean_ms{0};
  uint32_t mcu_deaf_ms{20000};

  // The network: a browser on the web server, a command from Home Assistant
  uint32_t web_client_mean_ms{0};
  uint32_t web_client_ms{8000};
  uint32_t ha_command_mean_ms{0};

  // Faults at the commit of a standby attempt, in parts per thousand of the attempts: the log UART still sending,
  // and a service that changes its vote while the attempt is prepared.
  uint32_t log_uart_busy_permille{0};
  uint32_t log_uart_busy_ms{30};  // how long the log UART then keeps sending
  uint32_t vote_change_permille{0};

  // Keep the last events for the report of a violation
  bool collect_trace{true};
};

struct StandbySimResult {
  uint32_t standbys{0};                // suspends that the driver accepted
  uint32_t refused_suspends{0};        // suspends that the driver refused: its stay-awake timer ran
  uint32_t cancelled_after_notice{0};  // attempts cancelled after the MCU was told that the module sleeps
  uint32_t lost_awake_notices{0};      // CMD12/00 sent to an MCU that slept and did not listen
  uint32_t last_moment_waits{0};       // attempts that waited in place for the driver's timer
  uint32_t longest_awake_ms{0};        // while the MCU slept and nothing on the network excused it
  uint32_t longest_consent_to_standby_ms{0};
  uint32_t longest_ha_silence_ms{0};
  bool controller_failed{false};
  std::vector<std::string> violations;
  std::vector<std::string> trace;  // the last events, oldest first

  bool ok() const { return this->violations.empty(); }
  std::string describe(bool with_trace = true) const;
};

// Bounds of the invariants
static constexpr uint32_t SIM_AWAKE_BOUND_MS = 20000;       // awake while the MCU sleeps and nothing else is going on
static constexpr uint32_t SIM_CONSENT_BOUND_MS = 6000;      // from the MCU's consent to the standby
static constexpr uint32_t SIM_HA_SILENCE_BOUND_MS = 45000;  // Home Assistant pings after 20 to 40 s by design

StandbySimResult run_standby_sim(const StandbySimConfig &config);

}  // namespace esphome::tuya::testing
