#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"
#include "taixia_select.h"

namespace esphome {
namespace taixia {

static const char *const TAG = "taixia.select";
static const uint32_t SELECT_COMMAND_LOCK_MS = 2000;

  void AirConditionerSelect::publish_value(uint8_t value) {
    auto it = std::find(this->mappings_.cbegin(), this->mappings_.cend(), value);
    if (it == this->mappings_.cend())
      return;
    size_t idx = std::distance(this->mappings_.cbegin(), it);
    auto label = this->at(idx);
    if (!label.has_value())
      return;
    this->publish_state(label.value());
    uint32_t until = millis() + SELECT_COMMAND_LOCK_MS;
    this->command_lock_until_ms_ = (until == 0) ? 1 : until;
  }

  static inline uint16_t get_u16(std::vector<uint8_t> &response, int start) {
    return (response[start] << 8) + response[start + 1];
  }

  static inline size_t get_mapping_idx(std::vector<uint8_t> &response, int start, std::vector<uint8_t> mappings) {
    if ((response[start + 1] == 0xFF) && (response[start + 2] == 0xFF)) {
      return -1;
    } else {
      uint8_t enum_value = get_u16(response, start + 1);

      auto it = std::find(mappings.cbegin(), mappings.cend(), enum_value);
      if (it == mappings.end()) {
        ESP_LOGW(TAG, "Invalid value %u", enum_value);
        return -1;
      }

      return std::distance(mappings.cbegin(), it);
    }

  }

  void AirConditionerSelect::dump_config() {
    ESP_LOGCONFIG(TAG, "Air Conditioner:");
    if (this->fuzzy_mode_select_ != nullptr)
      LOG_SELECT("  ", "Fuzzy Mode", this->fuzzy_mode_select_);
    if (this->display_mode_select_ != nullptr)
      LOG_SELECT("  ", "Display Mode", this->display_mode_select_);
    if (this->motion_detect_select_ != nullptr)
      LOG_SELECT("  ", "Motion Detect", this->motion_detect_select_);
    if (this->swing_vertical_level_select_ != nullptr)
      LOG_SELECT("  ", "Swing vertical level", this->swing_vertical_level_select_);
    if (this->swing_horizontal_level_select_ != nullptr)
      LOG_SELECT("  ", "Swing horizontal level", this->swing_horizontal_level_select_);
  }

  void AirConditionerSelect::handle_response(std::vector<uint8_t> &response) {
    uint8_t i;
    size_t mapping_idx = -1;

    if (response.size() < 7 || response[0] > response.size() ||
        response[1] != SA_ID_ALL || response[2] != SERVICE_ID_READ_STATUS) {
      return;
    }

    ESP_LOGV(TAG, " handle_response len=%u %x %x %x %x %x %x",
        (unsigned) response.size(),
        response[0], response[1], response[2], response[3],
        response[4], response[5]);

    // Track H'0F / H'11 / H'19 across all AC select instances for motion_detect linkage.
    for (i = 3; i < response[0] - 3; i += 3) {
      if ((response[i + 1] == 0xFF) && (response[i + 2] == 0xFF)) {
        continue;
      }
      if (response[i] == SERVICE_ID_CLIMATE_SWING_VERTICAL_LEVEL) {
        this->current_swing_vert_ = response[i + 2];
      } else if (response[i] == SERVICE_ID_CLIMATE_SWING_HORIZONTAL_LEVEL) {
        this->current_swing_horiz_ = response[i + 2];
      } else if (response[i] == SERVICE_ID_CLIMATE_ACTIVITY) {
        this->current_motion_ = response[i + 2];
      }
    }

    if (this->command_lock_until_ms_ != 0 &&
        static_cast<int32_t>(millis() - this->command_lock_until_ms_) < 0) {
      return;
    }

    for (i = 3; i < response[0] - 3; i+=3) {
      if (this->service_id_ != response[i]) {
        continue;
      }
      switch (response[i]) {
        case SERVICE_ID_CLIMATE_FUZZY_MODE:
        case SERVICE_ID_CLIMATE_DISPLAY_MODE:
        case SERVICE_ID_CLIMATE_ACTIVITY:
        case SERVICE_ID_CLIMATE_SWING_VERTICAL_LEVEL:
        case SERVICE_ID_CLIMATE_SWING_HORIZONTAL_LEVEL:
          mapping_idx = get_mapping_idx(response, i, this->mappings_);
          break;
      }

      if (mapping_idx != static_cast<size_t>(-1)) {
        auto value = this->at(mapping_idx);
        if (value.has_value()) {
          this->publish_state(value.value());
        }
        return;
      }
    }
  }

  void AirConditionerSelect::control(const std::string &value) {
    uint8_t command[6] = {0x06, SA_ID_CLIMATE, 0x00, 0x00, 0x00, 0x00};
    uint8_t buffer[6];
    auto idx = this->index_of(value);

    if (!idx.has_value()) {
      ESP_LOGW(TAG, "Invalid value %s", value.c_str());
      return;
    }

    uint8_t mapping = this->mappings_.at(idx.value());
    ESP_LOGV(TAG, "Setting value to %u:%s", mapping, value.c_str());

    // Refuse manual louver level writes while Panasonic motion_detect (H'19) is active.
    if ((this->service_id_ == SERVICE_ID_CLIMATE_SWING_VERTICAL_LEVEL ||
         this->service_id_ == SERVICE_ID_CLIMATE_SWING_HORIZONTAL_LEVEL) &&
        this->current_motion_ != 0xFF && this->current_motion_ != 0) {
      ESP_LOGW(TAG, "Swing change refused: motion_detect is active (H'19=%u)",
               (unsigned) this->current_motion_);
      uint8_t cur = (this->service_id_ == SERVICE_ID_CLIMATE_SWING_VERTICAL_LEVEL)
                    ? this->current_swing_vert_ : this->current_swing_horiz_;
      auto it = std::find(this->mappings_.cbegin(), this->mappings_.cend(), cur);
      if (it != this->mappings_.cend()) {
        size_t snap_idx = std::distance(this->mappings_.cbegin(), it);
        auto label = this->at(snap_idx);
        if (label.has_value())
          this->publish_state(label.value());
      }
      return;
    }

    if (this->service_id_ == SERVICE_ID_CLIMATE_ACTIVITY) {
      const uint8_t old_mapping = (this->current_motion_ == 0xFF) ? 0 : this->current_motion_;
      const bool entering = (mapping > 0) && (old_mapping == 0);
      const bool leaving = (mapping == 0) && (old_mapping > 0);

      if (entering) {
        if (this->current_swing_vert_ != 0xFF)
          this->saved_swing_vert_ = this->current_swing_vert_;
        if (this->current_swing_horiz_ != 0xFF)
          this->saved_swing_horiz_ = this->current_swing_horiz_;

        command[2] = WRITE | SERVICE_ID_CLIMATE_SWING_VERTICAL_LEVEL;
        command[4] = 0;
        command[5] = this->parent_->checksum(command, 5);
        this->parent_->send_cmd(command, buffer, 6);
        this->current_swing_vert_ = 0;

        command[2] = WRITE | SERVICE_ID_CLIMATE_SWING_HORIZONTAL_LEVEL;
        command[4] = 0;
        command[5] = this->parent_->checksum(command, 5);
        this->parent_->send_cmd(command, buffer, 6);
        this->current_swing_horiz_ = 0;

        if (this->swing_vertical_level_select_ != nullptr) {
          static_cast<AirConditionerSelect *>(this->swing_vertical_level_select_)->publish_value(0);
        }
        if (this->swing_horizontal_level_select_ != nullptr) {
          static_cast<AirConditionerSelect *>(this->swing_horizontal_level_select_)->publish_value(0);
        }
      }

      command[2] = WRITE | this->service_id_;
      command[4] = mapping;
      command[5] = this->parent_->checksum(command, 5);
      this->parent_->send_cmd(command, buffer, 6);
      this->current_motion_ = mapping;

      if (leaving) {
        if (this->saved_swing_vert_ != 0xFF) {
          command[2] = WRITE | SERVICE_ID_CLIMATE_SWING_VERTICAL_LEVEL;
          command[4] = this->saved_swing_vert_;
          command[5] = this->parent_->checksum(command, 5);
          this->parent_->send_cmd(command, buffer, 6);
          this->current_swing_vert_ = this->saved_swing_vert_;
          if (this->swing_vertical_level_select_ != nullptr) {
            static_cast<AirConditionerSelect *>(this->swing_vertical_level_select_)
                ->publish_value(this->saved_swing_vert_);
          }
        }
        if (this->saved_swing_horiz_ != 0xFF) {
          command[2] = WRITE | SERVICE_ID_CLIMATE_SWING_HORIZONTAL_LEVEL;
          command[4] = this->saved_swing_horiz_;
          command[5] = this->parent_->checksum(command, 5);
          this->parent_->send_cmd(command, buffer, 6);
          this->current_swing_horiz_ = this->saved_swing_horiz_;
          if (this->swing_horizontal_level_select_ != nullptr) {
            static_cast<AirConditionerSelect *>(this->swing_horizontal_level_select_)
                ->publish_value(this->saved_swing_horiz_);
          }
        }
      }
    } else {
      command[2] = WRITE | this->service_id_;
      command[4] = mapping;
      command[5] = this->parent_->checksum(command, 5);
      this->parent_->send_cmd(command, buffer, 6);
      if (this->service_id_ == SERVICE_ID_CLIMATE_SWING_VERTICAL_LEVEL) {
        this->current_swing_vert_ = mapping;
      } else if (this->service_id_ == SERVICE_ID_CLIMATE_SWING_HORIZONTAL_LEVEL) {
        this->current_swing_horiz_ = mapping;
      }
    }

    this->publish_state(value);
    uint32_t until = millis() + SELECT_COMMAND_LOCK_MS;
    this->command_lock_until_ms_ = (until == 0) ? 1 : until;
    ESP_LOGV(
      TAG,
      "Control is %s",
      (this->parent_->get_optimistic() ? "optimistic" : "pessimistic"));
    if (!this->parent_->get_optimistic()) {
      if (this->parent_->get_version() < 3.0) {
        this->parent_->read_sa_status();
      } else {
        this->parent_->send(6, 0, 0, SERVICE_ID_READ_STATUS, 0xffff);
      }
    }
  }

  void WashingMachineSelect::dump_config() {
    ESP_LOGCONFIG(TAG, "Washing Machine:");
    if (this->wash_program_select_ != nullptr)
      LOG_SELECT("  ", "Wash Program", this->wash_program_select_);
    if (this->wash_other_function_select_ != nullptr)
      LOG_SELECT("  ", "Wash Other Function", this->wash_other_function_select_);
    if (this->wash_mode_select_ != nullptr)
      LOG_SELECT("  ", "Wash Mode", this->wash_mode_select_);
    if (this->warm_water_program_select_ != nullptr)
      LOG_SELECT("  ", "Warm Water Program", this->warm_water_program_select_);
  }

  void WashingMachineSelect::handle_response(std::vector<uint8_t> &response) {
    uint8_t i;
    size_t mapping_idx = -1;

    if (response.size() < 7 || response[0] > response.size() ||
        response[1] != SA_ID_ALL || response[2] != SERVICE_ID_READ_STATUS) {
      return;
    }

    ESP_LOGV(TAG, " handle_response len=%u %x %x %x %x %x %x",
        (unsigned) response.size(),
        response[0], response[1], response[2], response[3],
        response[4], response[5]);

    for (i = 9; i < response[0] - 3; i+=3) {
      switch (response[i]) {
        case SERVICE_ID_WASHER_WASH_PROGRAM:
          mapping_idx = get_mapping_idx(response, i, this->mappings_);
        break;
        case SERVICE_ID_WASHER_OTHER_FUNCTION:
          mapping_idx = get_mapping_idx(response, i, this->mappings_);
        break;
        case SERVICE_ID_WASHER_WASH_MODE:
          mapping_idx = get_mapping_idx(response, i, this->mappings_);
        break;
        case SERVICE_ID_WASHER_WARM_WATER_PROGRAM:
            mapping_idx = get_mapping_idx(response, i, this->mappings_);
        break;
      }
      if ((mapping_idx != -1) && (this->service_id_ == response[i])) {
        auto value = this->at(mapping_idx);
        this->publish_state(value.value());
        return;
      }
    }
  }

  void WashingMachineSelect::control(const std::string &value) {
    uint8_t command[6] = {0x06, SA_ID_WASHER, 0x00, 0x00, 0x00, 0x00};
    uint8_t buffer[6];
    auto idx = this->index_of(value);

    if (idx.has_value()) {
      uint8_t mapping = this->mappings_.at(idx.value());
      ESP_LOGV(TAG, "Setting value to %u:%s", mapping, value.c_str());
      command[2] = WRITE | this->service_id_;
      command[4] = mapping;
      command[5] = this->parent_->checksum(command, 5);
      this->parent_->send_cmd(command, buffer, 6);
      ESP_LOGV(
        TAG,
        "Control is %s",
        (this->parent_->get_optimistic() ? "optimistic" : "pessimistic"));
      if (!this->parent_->get_optimistic()) {
        if (this->parent_->get_version() < 3.0) {
          this->parent_->read_sa_status();
        } else {
          this->parent_->send(6, 0, 0, SERVICE_ID_READ_STATUS, 0xffff);
        }
      } else {
        this->publish_state(value);
      }
      return;
    }

    ESP_LOGW(TAG, "Invalid value %s", value.c_str());
  }

  void DehumidifierSelect::dump_config() {
    ESP_LOGCONFIG(TAG, "Dehumidifier:");
    if (this->operating_program_select_ != nullptr)
      LOG_SELECT("  ", "Operating Program", this->operating_program_select_);
    if (this->air_purfifier_select_ != nullptr)
      LOG_SELECT("  ", "Air Purfifier", this->air_purfifier_select_);
  }

  void DehumidifierSelect::handle_response(std::vector<uint8_t> &response) {
    uint8_t i;
    size_t mapping_idx = -1;

    if (response.size() < 7 || response[0] > response.size() ||
        response[1] != SA_ID_ALL || response[2] != SERVICE_ID_READ_STATUS) {
      return;
    }

    ESP_LOGV(TAG, " handle_response len=%u %x %x %x %x %x %x",
        (unsigned) response.size(),
        response[0], response[1], response[2], response[3],
        response[4], response[5]);

    for (i = 6; i < response[0] - 3; i+=3) {
      switch (response[i]) {
        case SERVICE_ID_DEHUMIDTFIER_MODE:
            mapping_idx = get_mapping_idx(response, i, this->mappings_);
        break;
        case SERVICE_ID_DEHUMIDTFIER_AIR_PURFIFIER:
            mapping_idx = get_mapping_idx(response, i, this->mappings_);
        break;
      }
      if ((mapping_idx != -1) && (this->service_id_ == response[i])) {
        auto value = this->at(mapping_idx);
        this->publish_state(value.value());
        return;
      }
    }
  }

  void DehumidifierSelect::control(const std::string &value) {
    uint8_t command[6] = {0x06, SA_ID_DEHUMIDIFIER, 0x00, 0x00, 0x00, 0x00};
    uint8_t buffer[6];
    auto idx = this->index_of(value);

    if (idx.has_value()) {
      uint8_t mapping = this->mappings_.at(idx.value());
      ESP_LOGV(TAG, "Setting value to %u:%s", mapping, value.c_str());
      command[2] = WRITE | this->service_id_;
      command[4] = mapping;
      command[5] = this->parent_->checksum(command, 5);
      this->parent_->send_cmd(command, buffer, 6);
      ESP_LOGV(
        TAG,
        "Control is %s",
        (this->parent_->get_optimistic() ? "optimistic" : "pessimistic"));
      if (!this->parent_->get_optimistic()) {
        if (this->parent_->get_version() < 3.0) {
          this->parent_->read_sa_status();
        } else {
          this->parent_->send(6, 0, 0, SERVICE_ID_READ_STATUS, 0xffff);
        }
      } else {
        this->publish_state(value);
      }
      return;
    }

    ESP_LOGW(TAG, "Invalid value %s", value.c_str());
  }

  void AirPurifierSelect::dump_config() {
    ESP_LOGCONFIG(TAG, "TaiXIA Air Purifier Select:");
    if (this->operating_program_select_ != nullptr)
      LOG_SELECT("  ", "   Operating Program", this->operating_program_select_);
  }

  void AirPurifierSelect::handle_response(std::vector<uint8_t> &response) {
    uint8_t i;
    size_t mapping_idx = -1;

    if (response.size() < 7 || response[0] > response.size() ||
        response[1] != SA_ID_ALL || response[2] != SERVICE_ID_READ_STATUS) {
      return;
    }

    ESP_LOGV(TAG, " handle_response len=%u %x %x %x %x %x %x",
        (unsigned) response.size(),
        response[0], response[1], response[2], response[3],
        response[4], response[5]);

    for (i = 6; i < response[0] - 3; i+=3) {
      switch (response[i]) {
        case SERVICE_ID_PURIFIER_MODE:
            mapping_idx = get_mapping_idx(response, i, this->mappings_);
        break;
      }
      if ((mapping_idx != -1) && (this->service_id_ == response[i])) {
        auto value = this->at(mapping_idx);
        this->publish_state(value.value());
        return;
      }
    }
  }

  void AirPurifierSelect::control(const std::string &value) {
    uint8_t command[6] = {0x06, SA_ID_AIR_PURIFIER, 0x00, 0x00, 0x00, 0x00};
    uint8_t buffer[6];
    auto idx = this->index_of(value);

    if (idx.has_value()) {
      uint8_t mapping = this->mappings_.at(idx.value());
      ESP_LOGV(TAG, "Setting value to %u:%s", mapping, value.c_str());
      command[2] = WRITE | this->service_id_;
      command[4] = mapping;
      command[5] = this->parent_->checksum(command, 5);
      this->parent_->send_cmd(command, buffer, 6);
      ESP_LOGV(
        TAG,
        "Control is %s",
        (this->parent_->get_optimistic() ? "optimistic" : "pessimistic"));
      if (!this->parent_->get_optimistic()) {
        if (this->parent_->get_version() < 3.0) {
          this->parent_->read_sa_status();
        } else {
          this->parent_->send(6, 0, 0, SERVICE_ID_READ_STATUS, 0xffff);
        }
      } else {
        this->publish_state(value);
      }
      return;
    }

    ESP_LOGW(TAG, "Invalid value %s", value.c_str());
  }

  void ErvSelect::dump_config() {
    ESP_LOGCONFIG(TAG, "TaiXIA Erv Select:");
    if (this->ventilate_mode_select_ != nullptr)
      LOG_SELECT("  ", "   Ventilate Mode", this->ventilate_mode_select_);
    if (this->pre_heat_cool_select_ != nullptr)
      LOG_SELECT("  ", "   Ventilate Mode", this->pre_heat_cool_select_);
  }

  void ErvSelect::handle_response(std::vector<uint8_t> &response) {
    uint8_t i;
    size_t mapping_idx = -1;

    if (response.size() < 7 || response[0] > response.size() ||
        response[1] != SA_ID_ALL || response[2] != SERVICE_ID_READ_STATUS) {
      return;
    }

    ESP_LOGV(TAG, " handle_response len=%u %x %x %x %x %x %x",
        (unsigned) response.size(),
        response[0], response[1], response[2], response[3],
        response[4], response[5]);

    for (i = 6; i < response[0] - 3; i+=3) {
      switch (response[i]) {
        case SERVICE_ID_ERV_VENTILATE_MODE:
            mapping_idx = get_mapping_idx(response, i, this->mappings_);
        break;
        case SERVICE_ID_ERV_PRE_HEAT_COOL:
            mapping_idx = get_mapping_idx(response, i, this->mappings_);
        break;
      }
      if ((mapping_idx != -1) && (this->service_id_ == response[i])) {
        auto value = this->at(mapping_idx);
        this->publish_state(value.value());
        return;
      }
    }
  }

  void ErvSelect::control(const std::string &value) {
    uint8_t command[6] = {0x06, SA_ID_ERV, 0x00, 0x00, 0x00, 0x00};
    uint8_t buffer[6];
    auto idx = this->index_of(value);

    if (idx.has_value()) {
      uint8_t mapping = this->mappings_.at(idx.value());
      ESP_LOGV(TAG, "Setting value to %u:%s", mapping, value.c_str());
      command[2] = WRITE | this->service_id_;
      command[4] = mapping;
      command[5] = this->parent_->checksum(command, 5);
      this->parent_->send_cmd(command, buffer, 6);
      ESP_LOGV(
        TAG,
        "Control is %s",
        (this->parent_->get_optimistic() ? "optimistic" : "pessimistic"));
      if (!this->parent_->get_optimistic()) {
        if (this->parent_->get_version() < 3.0) {
          this->parent_->read_sa_status();
        } else {
          this->parent_->send(6, 0, 0, SERVICE_ID_READ_STATUS, 0xffff);
        }
      } else {
        this->publish_state(value);
      }
      return;
    }

    ESP_LOGW(TAG, "Invalid value %s", value.c_str());
  }

  void ElectricFanSelect::dump_config() {
    ESP_LOGCONFIG(TAG, "TaiXIA Fan Select:");
    if (this->operating_program_select_ != nullptr)
      LOG_SELECT("  ", "   Operating Program", this->operating_program_select_);
  }

  void ElectricFanSelect::handle_response(std::vector<uint8_t> &response) {
    uint8_t i;
    size_t mapping_idx = -1;

    if (response.size() < 7 || response[0] > response.size() ||
        response[1] != SA_ID_ALL || response[2] != SERVICE_ID_READ_STATUS) {
      return;
    }

    ESP_LOGV(TAG, " handle_response len=%u %x %x %x %x %x %x",
        (unsigned) response.size(),
        response[0], response[1], response[2], response[3],
        response[4], response[5]);

    for (i = 6; i < response[0] - 3; i+=3) {
      switch (response[i]) {
        case SERVICE_ID_FAN_MODE:
            mapping_idx = get_mapping_idx(response, i, this->mappings_);
        break;
      }
      if ((mapping_idx != -1) && (this->service_id_ == response[i])) {
        auto value = this->at(mapping_idx);
        this->publish_state(value.value());
        return;
      }
    }
  }

  void ElectricFanSelect::control(const std::string &value) {
    uint8_t command[6] = {0x06, SA_ID_FAN, 0x00, 0x00, 0x00, 0x00};
    uint8_t buffer[6];
    auto idx = this->index_of(value);

    if (idx.has_value()) {
      uint8_t mapping = this->mappings_.at(idx.value());
      ESP_LOGV(TAG, "Setting value to %u:%s", mapping, value.c_str());
      command[2] = WRITE | this->service_id_;
      command[4] = mapping;
      command[5] = this->parent_->checksum(command, 5);
      this->parent_->send_cmd(command, buffer, 6);
      ESP_LOGV(
        TAG,
        "Control is %s",
        (this->parent_->get_optimistic() ? "optimistic" : "pessimistic"));
      if (!this->parent_->get_optimistic()) {
        if (this->parent_->get_version() < 3.0) {
          this->parent_->read_sa_status();
        } else {
          this->parent_->send(6, 0, 0, SERVICE_ID_READ_STATUS, 0xffff);
        }
      } else {
        this->publish_state(value);
      }

      return;
    }

    ESP_LOGW(TAG, "Invalid value %s", value.c_str());
  }

}  // namespace taixia
}  // namespace esphome
