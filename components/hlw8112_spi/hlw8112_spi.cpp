#include "hlw8112_spi.h"

#include "esphome/core/log.h"

#include <cmath>

namespace esphome::hlw8112_spi {

static const char *const TAG = "hlw8112_spi";

static constexpr uint32_t ENERGY_MAGIC = 0x484C5731;
static constexpr uint8_t SAVE_EVERY_UPDATES = 30;
static constexpr uint8_t SPI_MODE = 2;

static constexpr uint8_t REG_SYSCON = 0x00;
static constexpr uint8_t REG_EMUCON = 0x01;
static constexpr uint8_t REG_HFCONST = 0x02;
static constexpr uint8_t REG_EMUCON2 = 0x13;
static constexpr uint8_t REG_ANGLE = 0x22;
static constexpr uint8_t REG_UFREQ = 0x23;
static constexpr uint8_t REG_RMSIA = 0x24;
static constexpr uint8_t REG_RMSIB = 0x25;
static constexpr uint8_t REG_RMSU = 0x26;
static constexpr uint8_t REG_POWER_FACTOR = 0x27;
static constexpr uint8_t REG_ENERGY_PA = 0x28;
static constexpr uint8_t REG_ENERGY_PB = 0x29;
static constexpr uint8_t REG_POWER_PA = 0x2C;
static constexpr uint8_t REG_POWER_PB = 0x2D;
static constexpr uint8_t REG_POWER_S = 0x2E;
static constexpr uint8_t REG_RDATA = 0x44;
static constexpr uint8_t REG_COEFF_CHECKSUM = 0x6F;
static constexpr uint8_t REG_RMSIAC = 0x70;
static constexpr uint8_t REG_RMSIBC = 0x71;
static constexpr uint8_t REG_RMSUC = 0x72;
static constexpr uint8_t REG_POWER_PAC = 0x73;
static constexpr uint8_t REG_POWER_PBC = 0x74;
static constexpr uint8_t REG_POWER_SC = 0x75;
static constexpr uint8_t REG_ENERGY_AC = 0x76;
static constexpr uint8_t REG_ENERGY_BC = 0x77;

static constexpr uint8_t CMD_ENABLE_WRITE = 0xE5;
static constexpr uint8_t CMD_DISABLE_WRITE = 0xDC;
static constexpr uint8_t CMD_SELECT_A = 0x5A;
static constexpr uint8_t CMD_SELECT_B = 0xA5;
static constexpr uint8_t CMD_RESET = 0x96;
static constexpr uint8_t CMD_PREFIX = 0xEA;

static constexpr uint8_t MAX_RECOVERY_ATTEMPTS = 3;
static constexpr uint32_t SPI_RESET_IDLE_MS = 15;
static constexpr uint32_t POST_RESET_DELAY_MS = 15;
static constexpr uint32_t RESET_SETTLE_MS = 1000;

static constexpr uint16_t SYSCON_METER = 0x0F04;  // all ADCs on, PGA IA/IB = 16, PGA U = 1
static constexpr uint16_t EMUCON_METER = 0x1003;  // comparator off, both energy accumulators on
static constexpr uint16_t EMUCON2_METER = 0x00E5;  // IB current, PF, waveform, zero-cross, 1.25 V ref

static constexpr double RMS_I_FULL_SCALE = 8388608.0;    // 2^23
static constexpr double RMS_U_FULL_SCALE = 4194304.0;    // 2^22
static constexpr double POWER_FULL_SCALE = 2147483648.0;  // 2^31
static constexpr double ENERGY_FULL_SCALE = 536870912.0;  // 2^29
static constexpr double PF_FULL_SCALE = 8388607.0;        // 2^23 - 1

static int32_t sign_extend_24(uint32_t value) {
  value &= 0x00FFFFFF;
  if ((value & 0x00800000) != 0) {
    return static_cast<int32_t>(value | 0xFF000000);
  }
  return static_cast<int32_t>(value);
}

bool HLW8112SPI::transact_(const uint8_t *tx, uint8_t *rx, size_t length) {
  if (length == 0 || this->parent_ == nullptr || this->cs_pin_ == nullptr) {
    return false;
  }
  // Mode 2: the HLW8112 samples MOSI on the falling edge and drives MISO on the rising edge.
  return this->parent_->transfer(this->cs_pin_, this->spi_frequency_, SPI_MODE, tx, rx, length);
}

bool HLW8112SPI::command_(uint8_t command) {
  const uint8_t tx[2] = {CMD_PREFIX, command};
  return this->transact_(tx, nullptr, sizeof(tx));
}

void HLW8112SPI::record_setup_error_(SetupError error, uint8_t reg, uint16_t expected, uint16_t actual) {
  if (!this->ready_) {
    this->setup_error_ = error;
    this->setup_error_reg_ = reg;
    this->setup_error_expected_ = expected;
    this->setup_error_actual_ = actual;
  }
}

const LogString *HLW8112SPI::setup_error_message_() const {
  switch (this->setup_error_) {
    case SetupError::CS_PIN_UNSET:
      return LOG_STR("CS pin is not set");
    case SetupError::SPI_BUS_NOT_READY:
      return LOG_STR("SPI bus is not ready");
    case SetupError::WRITE_FAILED:
      return LOG_STR("SPI register write failed");
    case SetupError::READBACK_FAILED:
      return LOG_STR("SPI register readback failed");
    case SetupError::READBACK_MISMATCH:
      return LOG_STR("SPI register readback mismatch");
    case SetupError::CHANNEL_SELECT_FAILED:
      return LOG_STR("channel select failed");
    case SetupError::COEFF_READ_FAILED:
      return LOG_STR("calibration coefficient read failed");
    case SetupError::COEFF_ZERO:
      return LOG_STR("calibration coefficients read as zero");
    case SetupError::COEFF_ALL_FF:
      return LOG_STR("calibration coefficients read as 0xFFFF");
    case SetupError::RESET_FAILED:
      return LOG_STR("software reset command failed");
    case SetupError::NONE:
    default:
      return LOG_STR("initialization failed");
  }
}

bool HLW8112SPI::write_register16_(uint8_t address, uint16_t value) {
  const uint8_t tx[7] = {
      CMD_PREFIX,
      CMD_ENABLE_WRITE,
      static_cast<uint8_t>(address | 0x80),
      static_cast<uint8_t>(value >> 8),
      static_cast<uint8_t>(value),
      CMD_PREFIX,
      CMD_DISABLE_WRITE,
  };
  if (!this->transact_(tx, nullptr, sizeof(tx))) {
    ESP_LOGE(TAG, "Write of register 0x%02X failed", address);
    this->record_setup_error_(SetupError::WRITE_FAILED, address, value);
    return false;
  }
  uint32_t readback = 0;
  if (!this->read_register_(address, &readback, 2)) {
    ESP_LOGE(TAG, "Readback of register 0x%02X failed", address);
    this->record_setup_error_(SetupError::READBACK_FAILED, address, value);
    return false;
  }
  if (readback != value) {
    ESP_LOGE(TAG, "Register 0x%02X read back 0x%04X, expected 0x%04X", address, static_cast<unsigned>(readback),
             value);
    this->record_setup_error_(SetupError::READBACK_MISMATCH, address, value, static_cast<uint16_t>(readback));
    return false;
  }
  return true;
}

bool HLW8112SPI::read_register_(uint8_t address, uint32_t *value, uint8_t size) {
  if (size == 0 || size > 4) {
    return false;
  }
  const uint32_t all_ff = size == 4 ? 0xFFFFFFFFu : ((1u << (size * 8)) - 1u);
  uint8_t tx[5] = {static_cast<uint8_t>(address & 0x7F), 0, 0, 0, 0};

  // Per HLW8112 datasheet §11.1.4 (Rev 2.0), when the chip misses an SPI
  // command SDO stays high and returns all 0xFF. Confirm any all-0xFF result
  // against RDATA (0x44, left-aligned with trailing zero bytes) and retry once
  // on mismatch so genuine signed -1 readings pass while SPI glitches do not.
  for (uint8_t attempt = 0; attempt < 2; attempt++) {
    uint8_t rx[5] = {};
    if (!this->transact_(tx, rx, static_cast<size_t>(size) + 1)) {
      return false;
    }
    uint32_t assembled = 0;
    for (uint8_t i = 0; i < size; i++) {
      assembled = (assembled << 8) | rx[i + 1];
    }
    if (assembled != all_ff || address == REG_RDATA) {
      *value = assembled;
      return true;
    }

    uint8_t rdata_tx[5] = {REG_RDATA, 0, 0, 0, 0};
    uint8_t rdata_rx[5] = {};
    if (!this->transact_(rdata_tx, rdata_rx, sizeof(rdata_tx))) {
      return false;
    }
    const uint32_t rdata = (static_cast<uint32_t>(rdata_rx[1]) << 24) | (static_cast<uint32_t>(rdata_rx[2]) << 16) |
                           (static_cast<uint32_t>(rdata_rx[3]) << 8) | static_cast<uint32_t>(rdata_rx[4]);
    const uint32_t expected_rdata = assembled << ((4 - size) * 8);
    if (rdata == expected_rdata) {
      *value = assembled;
      return true;
    }
    ESP_LOGW(TAG, "Register 0x%02X read 0x%X but RDATA=0x%08X (attempt %u/2)", address, static_cast<unsigned>(assembled),
             static_cast<unsigned>(rdata), attempt + 1);
  }
  return false;
}

bool HLW8112SPI::init_chip_() {
  this->record_setup_error_(SetupError::NONE);
  return this->configure_chip_() && this->load_coefficients_();
}

bool HLW8112SPI::reset_chip_() {
  // Hold CS high longer than the 9.15 ms HLW8112 SPI timeout so a desynced
  // SPI interface resets before sending the global software reset (0xEA 0x96).
  this->cs_pin_->digital_write(true);
  delay(SPI_RESET_IDLE_MS);
  if (!this->command_(CMD_RESET)) {
    ESP_LOGW(TAG, "Software reset command failed");
    this->record_setup_error_(SetupError::RESET_FAILED);
    return false;
  }
  // Datasheet §8.1: reset completes after 2 system clocks (~0.56 us); wait
  // briefly before reconfiguring.
  delay(POST_RESET_DELAY_MS);
  this->settling_after_reset_ = true;
  this->reset_at_ms_ = millis();
  return true;
}

bool HLW8112SPI::is_settling_() {
  if (!this->settling_after_reset_) {
    return false;
  }
  if (millis() - this->reset_at_ms_ >= RESET_SETTLE_MS) {
    this->settling_after_reset_ = false;
    return false;
  }
  return true;
}

bool HLW8112SPI::configure_chip_() {
  // Turn off the channel B comparator (EMUCON.comp_off = 1) before enabling
  // ADC2 (SYSCON.ADC2ON = 1). After reset, EMUCON defaults to 0x0000 with the
  // comparator enabled, and triggering it latches until a full power cycle.
  if (!this->write_register16_(REG_EMUCON, EMUCON_METER) || !this->write_register16_(REG_SYSCON, SYSCON_METER) ||
      !this->write_register16_(REG_EMUCON2, EMUCON2_METER)) {
    return false;
  }
  const uint8_t select = this->channel_b_ ? CMD_SELECT_B : CMD_SELECT_A;
  if (!this->command_(select)) {
    ESP_LOGE(TAG, "Channel select failed");
    this->record_setup_error_(SetupError::CHANNEL_SELECT_FAILED, select);
    return false;
  }
  return true;
}

bool HLW8112SPI::load_coefficients_() {
  uint32_t rms_iac = 0;
  uint32_t rms_ibc = 0;
  uint32_t rms_uc = 0;
  uint32_t power_pac = 0;
  uint32_t power_pbc = 0;
  uint32_t power_sc = 0;
  uint32_t energy_ac = 0;
  uint32_t energy_bc = 0;
  uint32_t hfconst = 0;
  uint32_t checksum = 0;
  const struct {
    uint8_t reg;
    uint32_t *out;
  } reads[] = {
      {REG_RMSIAC, &rms_iac},       {REG_RMSIBC, &rms_ibc},     {REG_RMSUC, &rms_uc},
      {REG_POWER_PAC, &power_pac},  {REG_POWER_PBC, &power_pbc}, {REG_POWER_SC, &power_sc},
      {REG_ENERGY_AC, &energy_ac},  {REG_ENERGY_BC, &energy_bc}, {REG_HFCONST, &hfconst},
      {REG_COEFF_CHECKSUM, &checksum},
  };
  for (const auto &item : reads) {
    if (!this->read_register_(item.reg, item.out, 2)) {
      ESP_LOGE(TAG, "Failed to read calibration coefficient 0x%02X", item.reg);
      this->record_setup_error_(SetupError::COEFF_READ_FAILED, item.reg);
      return false;
    }
  }
  if (rms_uc == 0 || rms_iac == 0 || rms_ibc == 0) {
    ESP_LOGE(TAG, "Coefficient registers read as zero");
    this->record_setup_error_(SetupError::COEFF_ZERO);
    return false;
  }
  if (rms_uc == 0xFFFF && rms_iac == 0xFFFF && rms_ibc == 0xFFFF) {
    ESP_LOGE(TAG, "Coefficient registers read as 0xFFFF");
    this->record_setup_error_(SetupError::COEFF_ALL_FF);
    return false;
  }

  const uint16_t sum = static_cast<uint16_t>(0xFFFF + rms_iac + rms_ibc + rms_uc + power_pac + power_pbc + power_sc +
                                              energy_ac + energy_bc);
  const uint16_t expected = static_cast<uint16_t>(~sum);
  if (expected != static_cast<uint16_t>(checksum)) {
    ESP_LOGW(TAG, "Coefficient checksum 0x%04X, chip reports 0x%04X", expected, static_cast<unsigned>(checksum));
  }

  const double k_voltage = this->voltage_ratio_;
  const double k_current_a = this->current_ratio_a_;
  const double k_current_b = this->current_ratio_b_;
  this->power_sc_ = power_sc;
  this->volts_per_count_ = static_cast<double>(rms_uc) / (k_voltage * RMS_U_FULL_SCALE * 100.0);
  this->amps_per_count_a_ = static_cast<double>(rms_iac) / (k_current_a * RMS_I_FULL_SCALE * 1000.0);
  this->amps_per_count_b_ = static_cast<double>(rms_ibc) / (k_current_b * RMS_I_FULL_SCALE * 1000.0);
  this->watts_per_count_a_ = static_cast<double>(power_pac) / (k_current_a * k_voltage * POWER_FULL_SCALE);
  this->watts_per_count_b_ = static_cast<double>(power_pbc) / (k_current_b * k_voltage * POWER_FULL_SCALE);
  this->apply_apparent_scale_();
  this->kwh_per_count_a_ =
      static_cast<double>(energy_ac) * static_cast<double>(hfconst) / (k_current_a * k_voltage * ENERGY_FULL_SCALE * 4096.0);
  this->kwh_per_count_b_ =
      static_cast<double>(energy_bc) * static_cast<double>(hfconst) / (k_current_b * k_voltage * ENERGY_FULL_SCALE * 4096.0);

  ESP_LOGCONFIG(TAG,
                "Coefficients IA/IB/U %u/%u/%u, power A/B/S %u/%u/%u, energy A/B %u/%u, HFConst %u",
                static_cast<unsigned>(rms_iac), static_cast<unsigned>(rms_ibc), static_cast<unsigned>(rms_uc),
                static_cast<unsigned>(power_pac), static_cast<unsigned>(power_pbc), static_cast<unsigned>(power_sc),
                static_cast<unsigned>(energy_ac), static_cast<unsigned>(energy_bc), static_cast<unsigned>(hfconst));
  return true;
}

void HLW8112SPI::apply_apparent_scale_() {
  const double k_current = this->channel_b_ ? this->current_ratio_b_ : this->current_ratio_a_;
  this->va_per_count_ = static_cast<double>(this->power_sc_) /
                        (k_current * static_cast<double>(this->voltage_ratio_) * POWER_FULL_SCALE);
}

bool HLW8112SPI::set_meter_channel(bool channel_b) {
  if (!this->ready_) {
    return false;
  }
  if (this->channel_b_ != channel_b) {
    if (!this->command_(channel_b ? CMD_SELECT_B : CMD_SELECT_A)) {
      ESP_LOGE(TAG, "Channel select failed");
      return false;
    }
    this->channel_b_ = channel_b;
    this->apply_apparent_scale_();
    ESP_LOGI(TAG, "Shared channel: %s", channel_b ? "B" : "A");
    if (!this->is_settling_()) {
      this->update();
    }
  }
  if (this->channel_select_ != nullptr) {
    const size_t index = channel_b ? 1 : 0;
    const auto current = this->channel_select_->active_index();
    if (!current.has_value() || current.value() != index) {
      this->channel_select_->publish_state(index);
    }
  }
  return true;
}

void HLW8112SPI::setup() {
  this->setup_error_ = SetupError::NONE;
  if (this->cs_pin_ == nullptr) {
    ESP_LOGE(TAG, "CS pin is not set");
    this->record_setup_error_(SetupError::CS_PIN_UNSET);
    this->mark_failed(this->setup_error_message_());
    return;
  }
  // Preset CS high before switching to output so LibreTiny enters output mode
  // directly high without a low blip, then hold high briefly so the HLW8112
  // resets its SPI state machine (its internal 80 kOhm pull-down holds SCSN low
  // while the MCU GPIO is high-Z during reset/bootloader).
  this->cs_pin_->digital_write(true);
  this->cs_pin_->setup();
  this->cs_pin_->digital_write(true);
  delayMicroseconds(10);

  this->energy_pref_ = global_preferences->make_preference<EnergyStore>(ENERGY_MAGIC);
  this->energy_pref_ready_ = true;
  EnergyStore stored{};
  if (this->energy_pref_.load(&stored) && stored.magic == ENERGY_MAGIC) {
    this->energy_ = stored;
  } else {
    this->energy_.magic = ENERGY_MAGIC;
  }

  if (this->parent_ == nullptr || !this->parent_->is_ready()) {
    ESP_LOGE(TAG, "SPI bus is not ready");
    this->record_setup_error_(SetupError::SPI_BUS_NOT_READY);
    this->mark_failed(this->setup_error_message_());
    return;
  }
  bool initialized = this->init_chip_();
  for (uint8_t attempt = 1; !initialized && attempt <= MAX_RECOVERY_ATTEMPTS; attempt++) {
    ESP_LOGW(TAG, "Initialization failed, resetting chip (attempt %u/%u)", attempt, MAX_RECOVERY_ATTEMPTS);
    this->recovery_resets_ = attempt;
    if (this->reset_chip_() && this->init_chip_()) {
      initialized = true;
    }
  }
  if (!initialized) {
    this->mark_failed(this->setup_error_message_());
    return;
  }
  this->ready_ = true;
  this->publish_(this->energy_a_sensor_, this->energy_.import_a);
  this->publish_(this->energy_b_sensor_, this->energy_.import_b);
  this->publish_(this->energy_export_a_sensor_, this->energy_.export_a);
  this->publish_(this->energy_export_b_sensor_, this->energy_.export_b);
}

void HLW8112SPI::publish_(sensor::Sensor *sensor, float value) {
  if (sensor != nullptr) {
    sensor->publish_state(value);
  }
}

void HLW8112SPI::accumulate_energy_(double *total, sensor::Sensor *sensor, double kwh) {
  if (kwh <= 0.0) {
    return;
  }
  *total += kwh;
  this->energy_dirty_ = true;
  this->publish_(sensor, static_cast<float>(*total));
}

void HLW8112SPI::save_energy_(bool force) {
  if (!this->energy_pref_ready_ || !this->energy_dirty_) {
    return;
  }
  if (!force && this->updates_since_save_ < SAVE_EVERY_UPDATES) {
    return;
  }
  this->energy_.magic = ENERGY_MAGIC;
  if (this->energy_pref_.save(&this->energy_) && global_preferences->sync()) {
    this->energy_dirty_ = false;
    this->updates_since_save_ = 0;
  }
}

void HLW8112SPI::reset_energy_a() {
  this->energy_.import_a = 0;
  this->energy_.export_a = 0;
  this->energy_dirty_ = true;
  this->save_energy_(true);
  this->publish_(this->energy_a_sensor_, 0);
  this->publish_(this->energy_export_a_sensor_, 0);
}

void HLW8112SPI::reset_energy_b() {
  this->energy_.import_b = 0;
  this->energy_.export_b = 0;
  this->energy_dirty_ = true;
  this->save_energy_(true);
  this->publish_(this->energy_b_sensor_, 0);
  this->publish_(this->energy_export_b_sensor_, 0);
}

void HLW8112SPI::update() {
  if (!this->ready_ || this->is_settling_()) {
    return;
  }

  uint32_t rms_u = 0;
  uint32_t rms_ia = 0;
  uint32_t rms_ib = 0;
  uint32_t power_a = 0;
  uint32_t power_b = 0;
  uint32_t power_s = 0;
  uint32_t energy_a = 0;
  uint32_t energy_b = 0;
  uint32_t ufreq = 0;
  uint32_t power_factor = 0;

  // Energy registers clear when read, so a later failure must not throw away a
  // count that already left the chip.
  const bool rms_ok = this->read_register_(REG_RMSU, &rms_u, 3) && this->read_register_(REG_RMSIA, &rms_ia, 3) &&
                      this->read_register_(REG_RMSIB, &rms_ib, 3);
  const bool power_ok = this->read_register_(REG_POWER_PA, &power_a, 4) &&
                        this->read_register_(REG_POWER_PB, &power_b, 4) &&
                        this->read_register_(REG_POWER_S, &power_s, 4);
  const bool energy_a_ok = this->read_register_(REG_ENERGY_PA, &energy_a, 3);
  const bool energy_b_ok = this->read_register_(REG_ENERGY_PB, &energy_b, 3);
  const bool freq_ok = this->read_register_(REG_UFREQ, &ufreq, 2);
  const bool pf_ok = this->read_register_(REG_POWER_FACTOR, &power_factor, 3);
  const bool ok = rms_ok && power_ok && energy_a_ok && energy_b_ok && freq_ok && pf_ok;
  if (!ok) {
    this->consecutive_failures_++;
    if (this->consecutive_failures_ == 1 || this->consecutive_failures_ == 10) {
      ESP_LOGW(TAG, "SPI read failed");
    }
  } else {
    this->consecutive_failures_ = 0;
  }

  const auto rms_or_zero = [](uint32_t raw) { return (raw & 0x00800000) != 0 ? 0u : raw; };
  float volts = NAN;
  float amps_a = NAN;
  float amps_b = NAN;
  if (rms_ok) {
    volts = static_cast<float>(rms_or_zero(rms_u) * this->volts_per_count_);
    amps_a = static_cast<float>(rms_or_zero(rms_ia) * this->amps_per_count_a_);
    amps_b = static_cast<float>(rms_or_zero(rms_ib) * this->amps_per_count_b_);
  }
  this->publish_(this->voltage_sensor_, volts);
  this->publish_(this->current_a_sensor_, amps_a);
  this->publish_(this->current_b_sensor_, amps_b);

  float watts_a = NAN;
  float watts_b = NAN;
  float va = NAN;
  if (power_ok) {
    watts_a = static_cast<float>(static_cast<int32_t>(power_a) * this->watts_per_count_a_);
    watts_b = static_cast<float>(static_cast<int32_t>(power_b) * this->watts_per_count_b_);
    va = static_cast<float>(std::fabs(static_cast<double>(static_cast<int32_t>(power_s)) * this->va_per_count_));
  }
  this->publish_(this->power_a_sensor_, watts_a);
  this->publish_(this->power_b_sensor_, watts_b);
  this->publish_(this->apparent_power_sensor_, va);

  float hertz = NAN;
  if (freq_ok) {
    hertz = ufreq == 0 ? 0.0f : static_cast<float>((static_cast<double>(this->chip_clock_) / 8.0) / ufreq);
  }
  this->publish_(this->frequency_sensor_, hertz);
  this->publish_(this->power_factor_sensor_,
                 pf_ok ? static_cast<float>(sign_extend_24(power_factor) / PF_FULL_SCALE) : NAN);

  if (this->phase_angle_sensor_ != nullptr) {
    uint32_t angle = 0;
    if (freq_ok && this->read_register_(REG_ANGLE, &angle, 2)) {
      const float degrees_per_count = hertz >= 55.0f ? 0.0965f : 0.0805f;
      this->publish_(this->phase_angle_sensor_, static_cast<float>(angle) * degrees_per_count);
    } else {
      this->publish_(this->phase_angle_sensor_, NAN);
    }
  }

  if (energy_a_ok) {
    const double kwh_a = static_cast<double>(energy_a) * this->kwh_per_count_a_;
    if (!power_ok || watts_a >= 0.0f) {
      this->accumulate_energy_(&this->energy_.import_a, this->energy_a_sensor_, kwh_a);
    } else {
      this->accumulate_energy_(&this->energy_.export_a, this->energy_export_a_sensor_, kwh_a);
    }
  }
  if (energy_b_ok) {
    const double kwh_b = static_cast<double>(energy_b) * this->kwh_per_count_b_;
    if (!power_ok || watts_b >= 0.0f) {
      this->accumulate_energy_(&this->energy_.import_b, this->energy_b_sensor_, kwh_b);
    } else {
      this->accumulate_energy_(&this->energy_.export_b, this->energy_export_b_sensor_, kwh_b);
    }
  }
  this->updates_since_save_++;
  this->save_energy_(false);

  if (ok) {
    ESP_LOGD(TAG, "V=%.1f V  Ia=%.3f A  Ib=%.3f A  Pa=%.1f W  Pb=%.1f W  f=%.2f Hz", volts, amps_a, amps_b, watts_a,
             watts_b, hertz);
  }
}

void HLW8112SPI::on_shutdown() { this->save_energy_(true); }

void HLW8112SPI::dump_config() {
  ESP_LOGCONFIG(TAG, "HLW8112 SPI:");
  LOG_PIN("  CS Pin: ", this->cs_pin_);
  ESP_LOGCONFIG(TAG, "  Shared channel: %s", this->channel_b_ ? "B" : "A");
  ESP_LOGCONFIG(TAG, "  Current ratio A/B: %.4f / %.4f", this->current_ratio_a_, this->current_ratio_b_);
  ESP_LOGCONFIG(TAG, "  Voltage ratio: %.4f", this->voltage_ratio_);
  ESP_LOGCONFIG(TAG, "  Chip clock: %" PRIu32 " Hz", this->chip_clock_);
  if (!this->ready_) {
    ESP_LOGCONFIG(TAG, "  Status: FAILED");
    switch (this->setup_error_) {
      case SetupError::WRITE_FAILED:
        ESP_LOGCONFIG(TAG, "  Error: SPI write failed on reg 0x%02X (value 0x%04X)", this->setup_error_reg_,
                      this->setup_error_expected_);
        break;
      case SetupError::READBACK_FAILED:
        ESP_LOGCONFIG(TAG, "  Error: SPI readback failed on reg 0x%02X", this->setup_error_reg_);
        break;
      case SetupError::READBACK_MISMATCH:
        ESP_LOGCONFIG(TAG, "  Error: reg 0x%02X read back 0x%04X, expected 0x%04X", this->setup_error_reg_,
                      this->setup_error_actual_, this->setup_error_expected_);
        break;
      case SetupError::CHANNEL_SELECT_FAILED:
        ESP_LOGCONFIG(TAG, "  Error: channel select command 0x%02X failed", this->setup_error_reg_);
        break;
      case SetupError::COEFF_READ_FAILED:
        ESP_LOGCONFIG(TAG, "  Error: calibration coefficient read failed on reg 0x%02X", this->setup_error_reg_);
        break;
      case SetupError::COEFF_ZERO:
        ESP_LOGCONFIG(TAG, "  Error: calibration coefficients read as zero");
        break;
      case SetupError::COEFF_ALL_FF:
        ESP_LOGCONFIG(TAG, "  Error: calibration coefficients read as 0xFFFF");
        break;
      case SetupError::CS_PIN_UNSET:
      case SetupError::SPI_BUS_NOT_READY:
      case SetupError::RESET_FAILED:
        ESP_LOGCONFIG(TAG, "  Error: %s", LOG_STR_ARG(this->setup_error_message_()));
        break;
      case SetupError::NONE:
        break;
    }
  }
  if (this->recovery_resets_ > 0) {
    ESP_LOGCONFIG(TAG, "  Recovery resets: %u", this->recovery_resets_);
  }
  LOG_SENSOR("  ", "Voltage", this->voltage_sensor_);
  LOG_SENSOR("  ", "Frequency", this->frequency_sensor_);
  LOG_SENSOR("  ", "Current A", this->current_a_sensor_);
  LOG_SENSOR("  ", "Current B", this->current_b_sensor_);
  LOG_SENSOR("  ", "Power A", this->power_a_sensor_);
  LOG_SENSOR("  ", "Power B", this->power_b_sensor_);
  LOG_SENSOR("  ", "Apparent Power", this->apparent_power_sensor_);
  LOG_SENSOR("  ", "Power Factor", this->power_factor_sensor_);
  LOG_SENSOR("  ", "Phase Angle", this->phase_angle_sensor_);
  LOG_SENSOR("  ", "Energy A", this->energy_a_sensor_);
  LOG_SENSOR("  ", "Energy B", this->energy_b_sensor_);
  LOG_SENSOR("  ", "Energy Export A", this->energy_export_a_sensor_);
  LOG_SENSOR("  ", "Energy Export B", this->energy_export_b_sensor_);
  LOG_SELECT("  ", "Meter Channel", this->channel_select_);
}

static constexpr uint32_t CHANNEL_PREF_VERSION = 0x484C5701;

void MeterChannelSelect::setup() {
  if (this->parent_ == nullptr) {
    ESP_LOGE(TAG, "Meter channel select has no meter");
    this->mark_failed();
    return;
  }
  this->pref_ = this->make_entity_preference<uint8_t>(CHANNEL_PREF_VERSION);
  uint8_t stored = 0;
  bool channel_b = this->parent_->is_channel_b();
  if (this->pref_.load(&stored) && stored <= 1) {
    channel_b = stored == 1;
  }
  if (!this->parent_->set_meter_channel(channel_b)) {
    ESP_LOGW(TAG, "Could not restore meter channel");
    const size_t index = this->parent_->is_channel_b() ? 1 : 0;
    this->publish_state(index);
  }
}

void MeterChannelSelect::control(size_t index) {
  if (index > 1 || this->parent_ == nullptr) {
    return;
  }
  if (!this->parent_->set_meter_channel(index == 1)) {
    ESP_LOGW(TAG, "Could not set meter channel");
    return;
  }
  const uint8_t stored = index == 1 ? 1 : 0;
  if (!this->pref_.save(&stored) || !global_preferences->sync()) {
    ESP_LOGW(TAG, "Could not store meter channel");
  }
}

}  // namespace esphome::hlw8112_spi
