#include "dietrich.h"
#include <cmath>
#include <cstring>
#include "esphome/core/hal.h"
#include "esphome/core/log.h"

namespace esphome {
namespace dietrich {

static const char *const TAG = "dietrich";

static const uint8_t CMD_SAMPLE_MCR3[10] = {0x02, 0xFE, 0x01, 0x05, 0x08, 0x02, 0x01, 0x69, 0xAB, 0x03};
static const uint8_t CMD_COUNTER1_MCR3[10] = {0x02, 0xFE, 0x00, 0x05, 0x08, 0x10, 0x1C, 0x98, 0xC2, 0x03};
static const uint8_t CMD_COUNTER2_MCR3[10] = {0x02, 0xFE, 0x00, 0x05, 0x08, 0x10, 0x1D, 0x59, 0x02, 0x03};

static const uint8_t CMD_SAMPLE_CALENTA[8] = {0x02, 0x52, 0x05, 0x06, 0x02, 0x00, 0x53, 0x03};
static const uint8_t CMD_COUNTER1_CALENTA[8] = {0x02, 0x52, 0x05, 0x06, 0x10, 0x01, 0x40, 0x03};
static const uint8_t CMD_COUNTER2_CALENTA[8] = {0x02, 0x52, 0x05, 0x06, 0x10, 0x02, 0x43, 0x03};

float Dietrich::signed_float_(float value) {
  if (value > 32768)
    value -= 65536;
  return value;
}

// A disconnected (open) temperature sensor input reads as 0x8000, which would
// scale to 327.68 degC - publish NAN instead so Home Assistant shows "unknown"
float Dietrich::temp_or_nan_(uint16_t raw) {
  if (raw == 0x8000)
    return NAN;
  return signed_float_(raw) * 0.01f;
}

std::string Dietrich::hex_str_(const uint8_t *data, size_t len) {
  std::string s;
  s.reserve(len * 2);
  static const char HEX_CHARS[] = "0123456789ABCDEF";
  for (size_t i = 0; i < len; i++) {
    s += HEX_CHARS[(data[i] >> 4) & 0x0F];
    s += HEX_CHARS[data[i] & 0x0F];
  }
  return s;
}

void Dietrich::publish_(sensor::Sensor *s, float value, uint32_t wait) {
  if (s == nullptr)
    return;
  s->publish_state(value);
  delay(wait > 20 ? 20 : wait);  // short pause keeps WiFi/MQTT fed without blocking for seconds
}

// CRC16 (poly 0xA001, init 0xFFFF) over bytes 1..n-4; the frame ends with CRC (LSB, MSB) and 0x03
bool Dietrich::is_valid_crc_(const uint8_t *response, size_t n) {
  if (n < 3)
    return false;

  uint16_t expected_crc = response[n - 3] | (response[n - 2] << 8);

  uint16_t calculated_crc = 0xFFFF;
  for (size_t i = 1; i < n - 3; i++) {
    calculated_crc ^= response[i];
    for (uint8_t j = 0; j < 8; j++) {
      if ((calculated_crc & 0x0001) != 0) {
        calculated_crc >>= 1;
        calculated_crc ^= 0xA001;
      } else {
        calculated_crc >>= 1;
      }
    }
  }

  return expected_crc == calculated_crc;
}

// mcr3 frames carry a CRC16; calenta_v1_p5 frames use an XOR checksum instead,
// so for that variant we validate the response header (0x02 0x41 0x06)
bool Dietrich::frame_valid_(const uint8_t *response, size_t n) const {
  if (this->variant_ == DIETRICH_VARIANT_CALENTA_V1_P5)
    return n >= 3 && response[0] == 2 && response[1] == 65 && response[2] == 6;
  return is_valid_crc_(response, n);
}

// Discard anything still in the RX buffer (e.g. a late answer to an earlier
// request) so it can never be mistaken for the answer to the next request.
void Dietrich::flush_rx_() {
  uint8_t dummy;
  while (this->available())
    this->read_byte(&dummy);
}

// Read one complete frame: wait until the length given in the header
// (byte 4, frame = len + 2 bytes for mcr3) has arrived, or until timeout.
size_t Dietrich::read_response_(uint8_t *buffer, size_t len, uint32_t timeout_ms) {
  memset(buffer, 0, len);
  size_t n = 0;
  const uint32_t start = millis();
  uint32_t last_byte = start;
  while (millis() - start < timeout_ms && n < len) {
    if (this->available()) {
      this->read_byte(&buffer[n]);
      n++;
      last_byte = millis();
      if (this->variant_ == DIETRICH_VARIANT_MCR3 && n >= 5 && n >= (size_t) buffer[4] + 2)
        break;  // complete mcr3 frame
    } else {
      // calenta_v1_p5 has no length check here: stop after 30 ms of silence
      if (n > 0 && millis() - last_byte > 30)
        break;
      delay(1);
    }
  }
  return n;
}

// mcr3: the answer echoes the two command bytes of the request (bytes 5 and 6),
// e.g. 02 01 for sample data, 10 1C for counter1, 10 1D for counter2.
bool Dietrich::matches_request_(const uint8_t *response, size_t n, const uint8_t *request) const {
  if (this->variant_ != DIETRICH_VARIANT_MCR3)
    return true;
  if (n < 7 || n != (size_t) response[4] + 2)
    return false;
  return response[5] == request[5] && response[6] == request[6];
}

void Dietrich::get_sample_() {
  uint8_t readdata[80];

  this->flush_rx_();
  if (this->variant_ == DIETRICH_VARIANT_CALENTA_V1_P5) {
    this->write_array(CMD_SAMPLE_CALENTA, sizeof(CMD_SAMPLE_CALENTA));
  } else {
    this->write_array(CMD_SAMPLE_MCR3, sizeof(CMD_SAMPLE_MCR3));
  }

  size_t n = this->read_response_(readdata, sizeof(readdata), 500);
  // calenta_v1_p5 sample data (up to sub_state) is shifted one byte towards the frame start
  const int o = this->variant_ == DIETRICH_VARIANT_CALENTA_V1_P5 ? -1 : 0;

  if (this->frame_valid_(readdata, n) && this->matches_request_(readdata, n, CMD_SAMPLE_MCR3)) {
    uint8_t bits = 0;

    this->publish_(this->flow_temp_sensor_, temp_or_nan_((readdata[8 + o] * 256) + readdata[7 + o]));
    this->publish_(this->return_temp_sensor_, temp_or_nan_((readdata[10 + o] * 256) + readdata[9 + o]));
    this->publish_(this->dhw_in_temp_sensor_, temp_or_nan_((readdata[12 + o] * 256) + readdata[11 + o]));
    this->publish_(this->outside_temp_sensor_, temp_or_nan_((readdata[14 + o] * 256) + readdata[13 + o]));
    this->publish_(this->calorifier_temp_sensor_, temp_or_nan_((readdata[16 + o] * 256) + readdata[15 + o]));
    this->publish_(this->boiler_control_temp_sensor_, temp_or_nan_((readdata[20 + o] * 256) + readdata[19 + o]));
    this->publish_(this->room_temp_sensor_, temp_or_nan_((readdata[22 + o] * 256) + readdata[21 + o]));
    this->publish_(this->ch_setpoint_sensor_, signed_float_((readdata[24 + o] * 256) + readdata[23 + o]) * 0.01f);
    this->publish_(this->dhw_setpoint_sensor_, signed_float_((readdata[26 + o] * 256) + readdata[25 + o]) * 0.01f);
    this->publish_(this->room_temp_setpoint_sensor_, signed_float_((readdata[28 + o] * 256) + readdata[27 + o]) * 0.01f);

    if (this->read_all_) {
      this->publish_(this->fan_speed_setpoint_sensor_, signed_float_((readdata[30 + o] * 256) + readdata[29 + o]));
      this->publish_(this->fan_speed_sensor_, signed_float_((readdata[32 + o] * 256) + readdata[31 + o]));
      this->publish_(this->ionisation_current_sensor_, readdata[33 + o] * 0.1f);
      this->publish_(this->internal_setpoint_sensor_, signed_float_((readdata[35 + o] * 256) + readdata[34 + o]) * 0.01f);
      this->publish_(this->available_power_sensor_, readdata[36 + o]);
      this->publish_(this->pump_percentage_sensor_, readdata[37 + o]);
      this->publish_(this->desired_max_power_sensor_, readdata[39 + o]);
      this->publish_(this->actual_power_sensor_, readdata[40 + o]);

      bits = readdata[43 + o];
      this->publish_(this->demand_source_bit0_sensor_, (bits >> 0) & 1);
      this->publish_(this->demand_source_bit1_sensor_, (bits >> 1) & 1);
      this->publish_(this->demand_source_bit2_sensor_, (bits >> 2) & 1);
      this->publish_(this->demand_source_bit3_sensor_, (bits >> 3) & 1);
      this->publish_(this->demand_source_bit4_sensor_, (bits >> 4) & 1);
      this->publish_(this->demand_source_bit5_sensor_, (bits >> 5) & 1);
      this->publish_(this->demand_source_bit6_sensor_, (bits >> 6) & 1);
      this->publish_(this->demand_source_bit7_sensor_, (bits >> 7) & 1);

      bits = readdata[44 + o];
      this->publish_(this->input_bit0_sensor_, (bits >> 0) & 1);
      this->publish_(this->input_bit1_sensor_, (bits >> 1) & 1);
      this->publish_(this->input_bit2_sensor_, (bits >> 2) & 1);
      this->publish_(this->input_bit3_sensor_, (bits >> 3) & 1);
      this->publish_(this->input_bit5_sensor_, (bits >> 5) & 1);
      this->publish_(this->input_bit6_sensor_, (bits >> 6) & 1);
      this->publish_(this->input_bit7_sensor_, (bits >> 7) & 1);

      bits = readdata[45 + o];
      this->publish_(this->valve_bit0_sensor_, (bits >> 0) & 1);
      this->publish_(this->valve_bit2_sensor_, (bits >> 2) & 1);
      this->publish_(this->valve_bit3_sensor_, (bits >> 3) & 1);
      this->publish_(this->valve_bit4_sensor_, (bits >> 4) & 1);
      this->publish_(this->valve_bit6_sensor_, (bits >> 6) & 1);

      bits = readdata[46 + o];
      this->publish_(this->pump_bit0_sensor_, (bits >> 0) & 1);
      this->publish_(this->pump_bit1_sensor_, (bits >> 1) & 1);
      this->publish_(this->pump_bit2_sensor_, (bits >> 2) & 1);
      this->publish_(this->pump_bit4_sensor_, (bits >> 4) & 1);
      this->publish_(this->pump_bit7_sensor_, (bits >> 7) & 1);
    }

    this->publish_(this->state_sensor_, readdata[47 + o], 200);
    this->publish_(this->lockout_sensor_, readdata[48 + o], 200);
    this->publish_(this->blocking_sensor_, readdata[49 + o], 200);
    this->publish_(this->sub_state_sensor_, readdata[50 + o], 200);

    if (this->read_all_) {
      this->publish_(this->hydro_pressure_sensor_, readdata[56] * 0.1f);

      bits = readdata[57];
      this->publish_(this->hru_sensor_, (bits >> 1) & 1);

      this->publish_(this->control_temp_sensor_, temp_or_nan_((readdata[59] * 256) + readdata[58]));
      this->publish_(this->dhw_flowrate_sensor_, signed_float_((readdata[61] * 256) + readdata[60]) * 0.01f);
    }

    this->read_all_ = !this->read_all_;
  } else {
    ESP_LOGW(TAG, "sample: invalid or foreign frame (%u bytes) ignored", (unsigned) n);
  }

  ESP_LOGD(TAG, "sample data: %s", hex_str_(readdata, sizeof(readdata)).c_str());
}

void Dietrich::get_counter_() {
  uint8_t readdata[80];  // was 28: too small to be sure a whole counter frame fits
  const bool calenta = this->variant_ == DIETRICH_VARIANT_CALENTA_V1_P5;

  this->flush_rx_();
  if (calenta) {
    this->write_array(CMD_COUNTER1_CALENTA, sizeof(CMD_COUNTER1_CALENTA));
  } else {
    this->write_array(CMD_COUNTER1_MCR3, sizeof(CMD_COUNTER1_MCR3));
  }

  size_t n = this->read_response_(readdata, sizeof(readdata), 500);

  if (this->frame_valid_(readdata, n) && this->matches_request_(readdata, n, CMD_COUNTER1_MCR3)) {
    if (calenta) {
      this->publish_(this->hours_run_pump_sensor_, ((readdata[12] * 256) + readdata[13]) * 2);
      this->publish_(this->hours_run_3way_sensor_, ((readdata[14] * 256) + readdata[15]) * 2);
      this->publish_(this->hours_run_ch_sensor_, ((readdata[16] * 256) + readdata[17]) * 2);
      this->publish_(this->hours_run_dhw_sensor_, (readdata[18] * 256) + readdata[19]);
      this->publish_(this->power_supply_aval_hours_sensor_, ((readdata[20] * 256) + readdata[21]) * 2);
    } else {
      this->publish_(this->hours_run_pump_sensor_, ((readdata[7] * 256) + readdata[8]) * 2);
      this->publish_(this->hours_run_3way_sensor_, ((readdata[9] * 256) + readdata[10]) * 2);
      this->publish_(this->hours_run_ch_sensor_, ((readdata[11] * 256) + readdata[12]) * 2);
      this->publish_(this->hours_run_dhw_sensor_, (readdata[13] * 256) + readdata[14]);
      this->publish_(this->power_supply_aval_hours_sensor_, ((readdata[15] * 256) + readdata[16]) * 2);
      this->publish_(this->pump_starts_sensor_, ((readdata[17] * 256) + readdata[18]) * 8);
      this->publish_(this->number_of_3way_valve_cycles_sensor_, ((readdata[19] * 256) + readdata[20]) * 8);
      this->publish_(this->burner_start_dhw_sensor_, ((readdata[21] * 256) + readdata[22]) * 8);
    }
  } else {
    ESP_LOGW(TAG, "counter1: invalid or foreign frame (%u bytes) ignored", (unsigned) n);
  }
  ESP_LOGD(TAG, "counter1 data: %s", hex_str_(readdata, sizeof(readdata)).c_str());

  this->flush_rx_();
  if (calenta) {
    this->write_array(CMD_COUNTER2_CALENTA, sizeof(CMD_COUNTER2_CALENTA));
  } else {
    this->write_array(CMD_COUNTER2_MCR3, sizeof(CMD_COUNTER2_MCR3));
  }

  n = this->read_response_(readdata, sizeof(readdata), 500);

  if (this->frame_valid_(readdata, n) && this->matches_request_(readdata, n, CMD_COUNTER2_MCR3)) {
    if (calenta) {
      this->publish_(this->pump_starts_sensor_, ((readdata[6] * 256) + readdata[7]) * 8);
      this->publish_(this->number_of_3way_valve_cycles_sensor_, ((readdata[8] * 256) + readdata[9]) * 8);
      this->publish_(this->burner_start_dhw_sensor_, ((readdata[10] * 256) + readdata[11]) * 8);
      this->publish_(this->total_burner_start_sensor_, ((readdata[12] * 256) + readdata[13]) * 8);
      this->publish_(this->failed_burner_start_sensor_, (readdata[14] * 256) + readdata[15]);
      this->publish_(this->number_flame_loss_sensor_, (readdata[16] * 256) + readdata[17]);
    } else {
      this->publish_(this->total_burner_start_sensor_, ((readdata[7] * 256) + readdata[8]) * 8);
      this->publish_(this->failed_burner_start_sensor_, (readdata[9] * 256) + readdata[10]);
      this->publish_(this->number_flame_loss_sensor_, (readdata[11] * 256) + readdata[12]);
    }
  } else {
    ESP_LOGW(TAG, "counter2: invalid or foreign frame (%u bytes) ignored", (unsigned) n);
  }
  ESP_LOGD(TAG, "counter2 data: %s", hex_str_(readdata, sizeof(readdata)).c_str());
}

void Dietrich::update() {
  if (this->reading_data_)
    return;

  this->reading_data_ = true;

  this->counter_timer_++;

  if (this->counter_timer_ >= 8) {
    this->counter_timer_ = 0;
    this->get_counter_();
  } else {
    this->get_sample_();
  }

  this->reading_data_ = false;
}

void Dietrich::dump_config() {
  ESP_LOGCONFIG(TAG, "Dietrich boiler:");
  ESP_LOGCONFIG(TAG, "  Variant: %s",
                this->variant_ == DIETRICH_VARIANT_CALENTA_V1_P5 ? "calenta_v1_p5" : "mcr3");
  LOG_UPDATE_INTERVAL(this);
  this->check_uart_settings(9600);
}

}  // namespace dietrich
}  // namespace esphome
