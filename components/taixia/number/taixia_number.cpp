#include "esphome/core/log.h"
#include "esphome/core/application.h"
#include "taixia_number.h"

namespace esphome {
namespace taixia {

static const char *const TAG = "taixia.number";

  static inline uint16_t get_u16(std::vector<uint8_t> &response, int start) {
    return (response[start] << 8) + response[start + 1];
  }

  void TaiXiaNumber::dump_config() {
    LOG_NUMBER(TAG, " TaiXIA Number", this);

    if (!this->parent_->have_sensors())
      this->parent_->send(6, 0, 0, SERVICE_ID_READ_STATUS, 0xffff);
  }

  void TaiXiaNumber::control(float value) {
    if (this->service_id_ > 0) {
      this->parent_->set_number(this->sa_id_, this->service_id_, value);
      this->publish_state(value);
      ESP_LOGV(
        TAG,
        "Control is %s",
        (this->parent_->get_optimistic() ? "optimistic" : "pessimistic"));
      if (!this->parent_->get_optimistic()) {
        this->parent_->send(6, 0, 0, SERVICE_ID_READ_STATUS, 0xffff);
      }
    }
  }

  void TaiXiaNumber::handle_response(std::vector<uint8_t> &response) {
    uint8_t i;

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
        const float new_state = static_cast<float>(get_u16(response, i + 1));
        if (!this->has_state() || this->state != new_state) {
          this->publish_state(new_state);
        }
        return;
      }
    }
  }

}  // namespace taixia
}  // namespace esphome
