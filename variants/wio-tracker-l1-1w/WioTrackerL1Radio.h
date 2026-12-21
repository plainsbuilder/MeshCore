#pragma once

#include <helpers/radiolib/CustomSX1262Wrapper.h>
#include "WioTrackerL1Board.h"

// Requested values are conducted Wio-SX1262-1W output in dBm, not raw SX1262
// drive. RadioLib's SX1262 path only accepts -9..22, and this module's
// datasheet further limits drive to 15. Mapping (Seeed datasheet v1.2 Figure 6
// / Figure 7, 3.3 V; bench-verify conducted power):
//
//   SX1262 drive | conducted dBm
//           -2   | 16.5
//           -1   | 17.4
//            0   | 18.3
//            1   | 19.3
//            2   | 20.5
//            3   | 21.2
//            4   | 22.5
//            5   | 23.3
//            6   | 24.3
//            7   | 25.4
//            8   | 26.2
//            9   | 27.0
//           10   | 27.6
//           11   | 28.2
//           12   | 28.8   datasheet recommended maximum
//           13   | 29.3
//           14   | 29.8   skipped (Seeed: do not program SX1262 to 14)
//           15   | 30.2   datasheet 30 dBm / 1 W point
//
// Drive > 15 is never programmed. A 30 dBm request uses drive 15.
class WioTrackerL1Radio : public CustomSX1262 {
  int8_t _requested = LORA_TX_POWER;
  bool _standbyOk = false;
  WioTrackerL1Board& _board;

  // Match the board's setCurrentLimit() setting (2.5 mA per step). Never
  // restore an unchecked register value after a partial SPI transaction.
  static constexpr uint8_t OCP = static_cast<uint8_t>(SX126X_CURRENT_LIMIT / 2.5f);
  static_assert(SX126X_CURRENT_LIMIT > 0 && SX126X_CURRENT_LIMIT <= 140, "Invalid SX1262 current limit");

  // RadioLib 7.8.1's register burst helpers discard the transfer status.
  // Use its checked stream calls for the same SX126x register transactions.
  bool readOcp(uint8_t& value) {
    const uint16_t reg = RADIOLIB_SX126X_REG_OCP_CONFIGURATION;
    const uint8_t cmd[] = {RADIOLIB_SX126X_CMD_READ_REGISTER, uint8_t(reg >> 8), uint8_t(reg)};
    return mod->SPIreadStream(cmd, sizeof(cmd), &value, 1) == RADIOLIB_ERR_NONE;
  }

  bool restoreOcp() {
    const uint16_t reg = RADIOLIB_SX126X_REG_OCP_CONFIGURATION;
    const uint8_t cmd[] = {RADIOLIB_SX126X_CMD_WRITE_REGISTER, uint8_t(reg >> 8), uint8_t(reg)};
    const uint8_t value = OCP;
    uint8_t actual = 0;
    return mod->SPIwriteStream(cmd, sizeof(cmd), &value, 1) == RADIOLIB_ERR_NONE
        && readOcp(actual) && actual == OCP;
  }

public:
  WioTrackerL1Radio(Module* mod, WioTrackerL1Board& board) : CustomSX1262(mod), _board(board) {}

  WioTrackerL1Board& board() { return _board; }

  // nRF52 builds use -Ofast, which can optimize away floating-point NaN checks.
  static bool finiteValue(float value) {
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    return (bits & 0x7f800000U) != 0x7f800000U;
  }

  // Map a conducted-dBm request onto raw SX1262 drive in MIN_DRIVE..MAX_DRIVE.
  static int8_t driveForConducted(int8_t requestedDbm) {
    if (requestedDbm >= WioTrackerL1Board::MAX_REQUESTED_DBM) {
      return WioTrackerL1Board::MAX_DRIVE;
    }
    // Conducted output in tenths of a dBm for SX1262 drive -2..15.
    static constexpr int8_t TABLE_DRIVE0 = -2;
    static constexpr uint8_t TABLE_LEN = 18;
    static constexpr uint16_t CONDUCTED_TENTHS[TABLE_LEN] = {
      165, 174, 183, 193, 205, 212, 225, 233, 243,
      254, 262, 270, 276, 282, 288, 293, 298, 302
    };

    if (requestedDbm < 16) {
      // Below the Figure 7 table, keep ~18.5 dB low-end gain and clamp.
      int drive = requestedDbm - 18;
      if (drive < WioTrackerL1Board::MIN_DRIVE) drive = WioTrackerL1Board::MIN_DRIVE;
      if (drive > TABLE_DRIVE0) drive = TABLE_DRIVE0;
      return (int8_t)drive;
    }

    const int target = requestedDbm * 10;
    uint8_t best = 0;
    int bestErr = 10000;
    for (uint8_t i = 0; i < TABLE_LEN; i++) {
      int err = (int)CONDUCTED_TENTHS[i] - target;
      if (err < 0) err = -err;
      if (err < bestErr) {
        bestErr = err;
        best = i;
      }
    }
    int8_t drive = (int8_t)(TABLE_DRIVE0 + best);
    // Seeed wiki: do not configure the SX1262 to 14 dBm on this module.
    if (drive == 14) drive = 13;
    if (drive > WioTrackerL1Board::MAX_DRIVE) drive = WioTrackerL1Board::MAX_DRIVE;
    if (drive < WioTrackerL1Board::MIN_DRIVE) drive = WioTrackerL1Board::MIN_DRIVE;
    return drive;
  }

  int16_t setFrequency(float mhz) override {
    // Let RadioLib validate the frequency. A failed retune invalidates the old channel.
    int16_t err = finiteValue(mhz) ? SX1262::setFrequency(mhz) : RADIOLIB_ERR_INVALID_FREQUENCY;
    _board.recordTune(err == RADIOLIB_ERR_NONE ? mhz : 0);
    return err;
  }

  int16_t setOutputPower(int8_t dbm) override {
    // dbm is conducted module output. Do not pass 23..30 to RadioLib's
    // SX1262 checker; applyDrive() programs the mapped -9..15 chip setting.
    if (dbm < WioTrackerL1Board::MIN_REQUESTED_DBM || dbm > WioTrackerL1Board::MAX_REQUESTED_DBM) {
      return RADIOLIB_ERR_INVALID_OUTPUT_POWER;
    }
    _requested = dbm;
    return RADIOLIB_ERR_NONE;
  }

  // RadioLibWrapper::idle() resets RX state but discards the return value.
  using SX1262::standby;
  int16_t standby() override {
    int16_t err = SX1262::standby();
    _standbyOk = err == RADIOLIB_ERR_NONE;
    return err;
  }

  bool standbyOk() const { return _standbyOk; }
  int8_t requested() const { return _requested; }

  bool applyDrive(int8_t drive) {
    if (drive < WioTrackerL1Board::MIN_DRIVE || drive > WioTrackerL1Board::MAX_DRIVE) return false;
    uint8_t before = 0;
    if (!readOcp(before)) return false;
    if (before != OCP) {
      // Repair the known board setting, but reject this attempt even if repaired.
      restoreOcp();
      return false;
    }

    // Same fixed PA and ramp as SX1262::setOutputPower(drive, false).
    // SetPaConfig can change OCP even if a subsequent command fails.
    // uint8_t cast preserves two's-complement encoding for negative drive.
    bool configured = setPaConfig(0x04, RADIOLIB_SX126X_PA_CONFIG_SX1262, 0x07) == RADIOLIB_ERR_NONE
                   && setTxParams(uint8_t(drive), RADIOLIB_SX126X_PA_RAMP_200U) == RADIOLIB_ERR_NONE;
    bool restored = restoreOcp();
    return configured && restored;
  }
};

class WioTrackerL1RadioWrapper : public CustomSX1262Wrapper {
  WioTrackerL1Radio& _lora;
  bool _low = true;  // Optional VBAT guard hysteresis; does not cap drive.

  static bool validBandwidth(float bw) {
    if (!WioTrackerL1Radio::finiteValue(bw)) return false;
    // RadioLib groups values into 2 kHz buckets. Accept the rounded and
    // fractional narrow-channel names, without accepting an adjacent value.
    const float narrow[] = {7.8f, 10.4f, 15.6f, 20.8f, 41.7f};
    for (float nominal : narrow) {
      if (fabsf(bw - nominal) < 0.05f) return true;
    }
    return bw == 31.25f || bw == 62.5f || bw == 125.0f || bw == 250.0f || bw == 500.0f;
  }

public:
  explicit WioTrackerL1RadioWrapper(WioTrackerL1Radio& radio)
    : CustomSX1262Wrapper(radio, radio.board()), _lora(radio) {}

  void begin() override {
    CustomSX1262Wrapper::begin();
    // KISS can send before the host provides its first configuration.
#ifdef LORA_CR
    setParams(LORA_FREQ, LORA_BW, LORA_SF, LORA_CR);
#else
    setParams(LORA_FREQ, LORA_BW, LORA_SF, 5);
#endif
  }

  void setParams(float freq, float bw, uint8_t sf, uint8_t cr) override {
    // Invalidate the previous channel before attempting any part of the new one.
    auto& board = _lora.board();
    board.beginRadioConfig(WioTrackerL1Radio::finiteValue(freq) ? freq : 0);
    if (sf < 5 || sf > 12 || cr < 5 || cr > 8 || !validBandwidth(bw)) return;

    idle();
    if (!_lora.standbyOk()) {
      board.setRadioConfigError("blocked: standby");
      return;
    }
    if (_lora.setFrequency(freq) != RADIOLIB_ERR_NONE) {
      board.setRadioConfigError("blocked: tune");
      return;
    }
    const uint16_t preamble = preambleLengthForSF(sf);
    if (_lora.setSpreadingFactor(sf) != RADIOLIB_ERR_NONE ||
        _lora.setBandwidth(bw) != RADIOLIB_ERR_NONE ||
        _lora.setCodingRate(cr) != RADIOLIB_ERR_NONE ||
        _lora.setPreambleLength(preamble) != RADIOLIB_ERR_NONE) return;

    _preamble_sf = sf;
    PacketMillis pm = calcMaxPacketMillis(sf, bw, cr, preamble);
    _lora.setPreambleMillis(pm.preambleMillis);
    _lora.setMaxPayloadMillis(pm.payloadMillis);
    board.setRadioConfigError(nullptr);
  }

  bool startSendRaw(const uint8_t* bytes, int len) override {
    auto& board = _lora.board();
    auto& tx = board.beginTxAttempt();
    if (const char* error = board.radioConfigError()) {
      tx.result = error;
      return false;
    }

    idle();  // recvRaw() restarts RX even on a rejected transmission
    if (!_lora.standbyOk()) {
      tx.result = "blocked: standby";
      return false;
    }
#if WIO_L1_1W_TX_GUARD
    tx.mv = board.getBattMilliVolts();
    tx.sampled = true;
    if (tx.mv < 3300 || tx.mv > 4300) {
      _low = true;
      tx.result = "blocked: VBAT";
      return false;
    }
    if (tx.mv <= 3530) _low = true;
    if (tx.mv >= 3630) _low = false;
#else
    _low = false;
#endif

    const int8_t requested = _lora.requested();
    tx.requested = requested;
    if (requested < WioTrackerL1Board::MIN_REQUESTED_DBM ||
        requested > WioTrackerL1Board::MAX_REQUESTED_DBM) {
      tx.result = "blocked: power";
      return false;
    }
    tx.drive = WioTrackerL1Radio::driveForConducted(requested);
    if (!_lora.applyDrive(tx.drive)) {
      tx.result = "blocked: drive/OCP";
      return false;
    }

    bool started = CustomSX1262Wrapper::startSendRaw(bytes, len);
    if (!started) tx.result = "start failed";
    else if (_low) tx.result = "started: low";
    else tx.result = "started";
    return started;
  }
};
