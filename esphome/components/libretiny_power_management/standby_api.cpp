#include "standby_api.h"

#if defined(USE_API) && defined(USE_LIBRETINY_POWER_MANAGEMENT)

#include "esphome/components/api/api_server.h"
#include "standby_policy.h"

namespace esphome::libretiny_power_management {

void StandbyAPI::setup() {
  auto *controller = standby_controller();
  if (controller == nullptr || !controller->register_participant(this)) {
    this->mark_failed(LOG_STR("Cannot register Native API standby participant"));
    return;
  }
  standby_policy().set_api_idle(false);
#ifdef USE_API_OUTGOING_CONNECTION
  // A dial-out connection can start network work at any time
  this->mark_failed(LOG_STR("api outgoing_connection keeps the chip awake"));
#endif
}

void StandbyAPI::on_shutdown() {
  this->shutting_down_ = true;
  standby_policy().set_api_idle(false);
  if (auto *controller = standby_controller(); controller != nullptr) {
    controller->request_standby(false);
    controller->request_preflight(false);
  }
}

bool StandbyAPI::may_quiesce() const {
#ifdef USE_API_OUTGOING_CONNECTION
  // Dial-out can start network work without an inbound connection.
  return false;
#else
  if (this->shutting_down_)
    return false;
  // With the link kept up a connected client stays connected; its next packet wakes the chip.
  auto *controller = standby_controller();
  if (controller != nullptr && controller->stay_connected())
    return true;
  return !api::global_api_server->is_connected();
#endif
}

bool StandbyAPI::clients_idle_() const {
  for (const auto &client : api::global_api_server->active_clients()) {
    if (!client->is_idle())
      return false;
  }
  return true;
}

void StandbyAPI::standby_preflight(bool requested) {
  bool idle = requested && this->may_quiesce() && this->clients_idle_();
  // Holding the vote delays the attempt; refusing in prepare_for_standby() would cancel it, and an MCU would withdraw
  // its sleep request. Only once standby is requested: in an MCU's preflight alone the vote must show the services
  // as they are.
  if (idle && this->offload_ != nullptr && standby_policy().standby_requested() && !this->offload_->ready_for_standby())
    idle = false;
  standby_policy().set_api_idle(idle);
}

bool StandbyAPI::prepare_for_standby() {
  // An offload takes the connection in standby_committing(), once nothing can refuse standby any more
  return this->may_quiesce() && this->clients_idle_();
}

void StandbyAPI::standby_committing() {
  if (this->offload_ != nullptr)
    this->offload_->arm(standby_controller()->sleep_timer_left_ms());
}

void StandbyAPI::standby_cancelled() {
  if (this->offload_ != nullptr)
    this->offload_->disarm(nullptr);
  standby_policy().set_api_idle(false);
}

void StandbyAPI::standby_resumed(const StandbyResume &event) {
  if (this->offload_ != nullptr)
    this->offload_->disarm(&event);
  standby_policy().set_api_idle(false);
}

}  // namespace esphome::libretiny_power_management

#endif  // USE_API && USE_LIBRETINY_POWER_MANAGEMENT
