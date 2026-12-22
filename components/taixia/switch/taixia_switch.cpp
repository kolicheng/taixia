#include "esphome/core/hal.h"
#include "esphome/core/log.h"
#include "esphome/core/application.h"
#include "taixia_switch.h"

namespace esphome {
namespace taixia {

static const char *const TAG = "taixia.switch";
static const uint32_t SWITCH_COMMAND_LOCK_MS = 2000;

  void TaiXiaSwitch::dump_config() {
    LOG_SWITCH("", "TaiXIA Switch", this);
    if (!this->parent_->have_sensors())
      this->parent_->send(6, 0, 0, SERVICE_ID_READ_STATUS, 0xffff);
  }

  void TaiXiaSwitch::write_state(bool state) {
    bool org_state = state;
    if (((this->sa_id_ == SA_ID_CLIMATE) && (this->service_id_ == SERVICE_ID_CLIMATE_BEEPER)) || 
        ((this->sa_id_ == SA_ID_DEHUMIDIFIER) && (this->service_id_ == SERVICE_ID_DEHUMIDTFIER_BEEPER)))
      state = !state;
    this->parent_->switch_command(this->sa_id_, this->service_id_, state);
    this->publish_state(org_state);
    if (!this->parent_->has_pending_status_poll()) {
      uint32_t until = millis() + SWITCH_COMMAND_LOCK_MS;
      this->command_lock_until_ms_ = (until == 0) ? 1 : until;
    } else {
      this->command_lock_until_ms_ = 0;
    }
    ESP_LOGV(
      TAG,
      "Control is %s",
      (this->parent_->get_optimistic() ? "optimistic" : "pessimistic"));
    if (!this->parent_->get_optimistic() && !this->parent_->has_pending_status_poll())
      this->parent_->send(6, 0, SA_ID_ALL, SERVICE_ID_READ_STATUS, 0xFFFF);
  }

  void TaiXiaSwitch::handle_response(std::vector<uint8_t> &response) {
    uint8_t i;
    bool new_state = false;

    if (response.size() < 7 || response[0] > response.size() ||
        response[1] != SA_ID_ALL || response[2] != SERVICE_ID_READ_STATUS) {
      return;
    }

    ESP_LOGV(TAG, " handle_response len=%u %x %x %x %x %x %x",
        (unsigned) response.size(),
        response[0], response[1], response[2], response[3],
        response[4], response[5]);

    for (i = 3; i < response[0] - 3; i+=3) {
      if ((response[i + 1] == 0xFF) && (response[i + 2] == 0xFF)) {
        continue;
      }
      if (this->service_id_ == response[i]) {
        new_state = bool(response[i + 2]);
        if (((this->sa_id_ == SA_ID_CLIMATE) && (this->service_id_ == SERVICE_ID_CLIMATE_BEEPER)) || 
            ((this->sa_id_ == SA_ID_DEHUMIDIFIER) && (this->service_id_ == SERVICE_ID_DEHUMIDTFIER_BEEPER))) {
            new_state = !new_state;
        }
        // On Panasonic, H'1A (BOOST) is multi-valued: 0=normal, 1=boost, 2=quiet.
        // Only value == 1 should turn the super_mode switch ON.
        if ((this->sa_id_ == SA_ID_CLIMATE) && (this->service_id_ == SERVICE_ID_CLIMATE_BOOST)) {
          new_state = (response[i + 2] == 1);
        }
        goto done;
      }
    }
    return;
done:
    if (this->command_lock_until_ms_ != 0 &&
        static_cast<int32_t>(millis() - this->command_lock_until_ms_) < 0) {
      return;
    }
    if (this->state != new_state)
      this->publish_state(new_state);
  }

}  // namespace taixia
}  // namespace esphome
