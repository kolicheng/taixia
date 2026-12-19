#include "esphome/core/log.h"
#include "taixia_binary_sensor.h"

namespace esphome {
namespace taixia {

static const char *const TAG = "taixia.binary_sensor";

  void TaiXiaBinarySensor::dump_config() {
    LOG_BINARY_SENSOR("", "TaiXIA Binary Sensor", this);
    if (!this->parent_->have_sensors())
      this->parent_->send(6, 0, 0, SERVICE_ID_READ_STATUS, 0xffff);
  }

  void TaiXiaBinarySensor::handle_response(std::vector<uint8_t> &response) {
    uint8_t i;

    if (response.size() < 7 || response[0] > response.size() ||
        response[1] != SA_ID_ALL || response[2] != SERVICE_ID_READ_STATUS) {
      return;
    }

    if ((this->sa_id_ == SA_ID_CLIMATE) && (this->service_id_ == SERVICE_ID_CLIMATE_MOLD_DRYING)) {
      const bool drying = is_panasonic_mold_drying(response);
      if (!this->has_state() || this->state != drying) {
        this->publish_state(drying);
      }
      return;
    }

    ESP_LOGV(TAG, " handle_response len=%u %x %x %x %x %x %x",
        (unsigned) response.size(),
        response[0], response[1], response[2], response[3],
        response[4], response[5]);

    if (this->service_id_ == 0x00) {
      if (response[3] == 0x00 && !(response[4] == 0xFF && response[5] == 0xFF)) {
        const bool new_state = bool(response[5]);
        if (!this->has_state() || this->state != new_state) {
          this->publish_state(new_state);
        }
      }
      return;
    }

    for (i = 6; i < response[0] - 3; i+=3) {
      if ((response[i + 1] == 0xFF) && (response[i + 2] == 0xFF)) {
        continue;
      }
      switch(this->sa_id_) {
        case SA_ID_CLIMATE:
          switch (response[i]) {
            case SERVICE_ID_CLIMATE_FILTER_NOTIFY:
              if (this->service_id_ == SERVICE_ID_CLIMATE_FILTER_NOTIFY) {
                const bool new_state = bool(response[i + 2]);
                if (!this->has_state() || this->state != new_state) {
                  this->publish_state(new_state);
                }
                return;
              }
            break;

          }
          break;
        case SA_ID_DEHUMIDIFIER:
          switch (response[i]) {
            case SERVICE_ID_DEHUMIDTFIER_WATER_TANK_FULL:
              if (this->service_id_ == SERVICE_ID_DEHUMIDTFIER_WATER_TANK_FULL) {
                const bool new_state = bool(response[i + 2]);
                if (!this->has_state() || this->state != new_state) {
                  this->publish_state(new_state);
                }
                return;
              }
            break;
            case SERVICE_ID_DEHUMIDTFIER_AIR_PURFIFIER:
              if (this->service_id_ == SERVICE_ID_DEHUMIDTFIER_AIR_PURFIFIER) {
                const bool new_state = bool(response[i + 2]);
                if (!this->has_state() || this->state != new_state) {
                  this->publish_state(new_state);
                }
                return;
              }
            break;
            case SERVICE_ID_DEHUMIDTFIER_SIDE_AIR_VENT:
              if (this->service_id_ == SERVICE_ID_DEHUMIDTFIER_SIDE_AIR_VENT) {
                const bool new_state = bool(response[i + 2]);
                if (!this->has_state() || this->state != new_state) {
                  this->publish_state(new_state);
                }
                return;
              }
            break;
            case SERVICE_ID_DEHUMIDTFIER_DEFROST:
              if (this->service_id_ == SERVICE_ID_DEHUMIDTFIER_DEFROST) {
                const bool new_state = bool(response[i + 2]);
                if (!this->has_state() || this->state != new_state) {
                  this->publish_state(new_state);
                }
                return;
              }
            break;
            case SERVICE_ID_DEHUMIDTFIER_FILTER_RESET:
              if (this->service_id_ == SERVICE_ID_DEHUMIDTFIER_FILTER_RESET) {
                const bool new_state = bool(response[i + 2]);
                if (!this->has_state() || this->state != new_state) {
                  this->publish_state(new_state);
                }
                return;
              }
            break;
          }
          break;
        case SA_ID_ERV:
          switch (response[i]) {
            case SERVICE_ID_ERV_RESET_FILTER_NOTIFY:
              if (this->service_id_ == SERVICE_ID_ERV_RESET_FILTER_NOTIFY) {
                const bool new_state = bool(response[i + 2]);
                if (!this->has_state() || this->state != new_state) {
                  this->publish_state(new_state);
                }
                return;
              }
            break;
            case SERVICE_ID_ERV_FRONT_FILTER_NOTIFY:
              if (this->service_id_ == SERVICE_ID_ERV_FRONT_FILTER_NOTIFY) {
                const bool new_state = bool(response[i + 2]);
                if (!this->has_state() || this->state != new_state) {
                  this->publish_state(new_state);
                }
                return;
              }
            break;
            case SERVICE_ID_ERV_PM25_FILTER_NOTIFY:
              if (this->service_id_ == SERVICE_ID_ERV_PM25_FILTER_NOTIFY) {
                const bool new_state = bool(response[i + 2]);
                if (!this->has_state() || this->state != new_state) {
                  this->publish_state(new_state);
                }
                return;
              }
            break;

          }
      }
    }
  }

}  // namespace taixia
}  // namespace esphome
