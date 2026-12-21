#pragma once

#include <MeshCore.h>
#include <Arduino.h>
#include <helpers/NRF52Board.h>

#ifndef WIO_L1_1W_TX_GUARD
  #define WIO_L1_1W_TX_GUARD 0
#endif

class WioTrackerL1Board : public NRF52BoardDCDC {
public:
  // UI / prefs request conducted module output in dBm (Seeed default 30 dBm).
  static constexpr int8_t MIN_REQUESTED_DBM = -9;
  static constexpr int8_t MAX_REQUESTED_DBM = 30;
  // Raw SX1262 SetTxParams drive. RadioLib accepts -9..22, but the
  // Wio-SX1262-1W datasheet says drive > 15 has an extremely high damage risk.
  // Drive 15 is the datasheet 30 dBm point (Figure 3 / Figure 7). Drive 14 is
  // skipped: Seeed warns that SX1262 setting 14 can collapse the PA supply.
  static constexpr int8_t MIN_DRIVE = -9;
  static constexpr int8_t MAX_DRIVE = 15;

  struct TxAttempt {
    const char* result = "not attempted";
    uint16_t mv = 0;
    int8_t requested = INT8_MIN;  // conducted dBm requested by UI/prefs
    int8_t drive = INT8_MIN;      // raw SX1262 setting applied to the PA
    bool sampled = false;
  };

private:
  TxAttempt _lastTx;
  float _requestedMHz = 0;
  float _tunedMHz = 0;
  const char* _configError = "blocked: params";

  void describeLastTx(char* reply) const;

protected:
  uint8_t btn_prev_state;
  KeyValueStore* _prefs = NULL;

public:
  WioTrackerL1Board() : NRF52Board("WioTrackerL1_OTA") {}
  void begin();
  void attachDynamicPrefs(KeyValueStore* prefs);
  bool handleCommand(const char* command, uint32_t sender_timestamp, char* reply) override;

  void recordTune(float mhz) { _tunedMHz = mhz; }
  void beginRadioConfig(float requestedMHz) {
    _requestedMHz = requestedMHz;
    _configError = "blocked: params";
  }
  void setRadioConfigError(const char* error) { _configError = error; }
  const char* radioConfigError() const;
  TxAttempt& beginTxAttempt() {
    _lastTx = TxAttempt{};
    return _lastTx;
  }

#if defined(P_LORA_TX_LED)
  void onBeforeTransmit() override {
    digitalWrite(P_LORA_TX_LED, HIGH);   // turn TX LED on
  }
  void onAfterTransmit() override {
    digitalWrite(P_LORA_TX_LED, LOW);   // turn TX LED off
  }
#endif

  uint16_t getBattMilliVolts() override {
    int adcvalue = 0;
    analogReadResolution(12);
    analogReference(AR_INTERNAL);
    delay(10);
    adcvalue = analogRead(PIN_VBAT_READ);
    return (adcvalue * ADC_MULTIPLIER * AREF_VOLTAGE) / 4.096;
  }

  const char* getManufacturerName() const override {
    return "Seeed Wio Tracker L1";
  }

  void shutdownPeripherals() override {
    NRF52Board::shutdownPeripherals();  // finish radio SPI operations before removing power
    digitalWrite(SX126X_POWER_EN, LOW);
  }
};
