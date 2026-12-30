// Copyright (C) 2024, Mark Qvist
// Copyright (C) 2026, RNode Firmware CE Contributors

// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.

// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
// GNU General Public License for more details.

// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <https://www.gnu.org/licenses/>.

#ifndef MESHPOCKET_V2_POWER_H
#define MESHPOCKET_V2_POWER_H

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_TinyUSB.h>
#include <nrf_gpio.h>
#include <stdlib.h>
#include <string.h>

// CW2217 fuel gauge definitions (I2C)
#define MPV2_CW2217_ADDR           0x64
#define MPV2_CW2217_REG_CHIP_ID    0x00
#define MPV2_CW2217_REG_VCELL_H    0x02
#define MPV2_CW2217_REG_SOC_H      0x04
#define MPV2_CW2217_REG_MODE_CFG   0x08
#define MPV2_CW2217_CHIP_ID_VAL    0xA0
#define MPV2_CW2217_MODE_ACTIVE    0x00
#define MPV2_CW2217_READ_LEN       16

// HLT331 ("9006") power-bank telemetry UART definitions
#define MPV2_HLT331_HDR0           0xA5
#define MPV2_HLT331_HDR1           0x5A
#define MPV2_HLT331_DATA_LEN       0x0D
#define MPV2_HLT331_FRESH_MS       3000UL

// Battery sanity bounds and cross-check thresholds
#define MPV2_BAT_MIN_MV            2500
#define MPV2_BAT_MAX_MV            4700
#define MPV2_BAT_DIVERGENCE_MV     400

// USB-C port C2 VBUS switch timing
#define MPV2_BOOT_HOLD_MS          15000UL
#define MPV2_VBUS_DEBOUNCE_MS      3000UL

enum Mpv2HltParseState : uint8_t {
  MPV2_HLT_WAIT_HEADER_0 = 0,
  MPV2_HLT_WAIT_HEADER_1,
  MPV2_HLT_WAIT_LENGTH,
  MPV2_HLT_READ_DATA,
  MPV2_HLT_READ_CRC,
};

struct Mpv2Hlt331State {
  bool charging;
  uint8_t batteryPercent;
  uint8_t c1State; // 0=NOT_CONNECTED, 1=PORT_CHARGING, 2=PORT_DISCHARGING
  uint8_t c2State; // 0=NOT_CONNECTED, 1=PORT_CHARGING, 2=PORT_DISCHARGING
  uint16_t batteryMv;

  bool inputPresent() const {
    return charging || c1State == 1 || c2State == 1;
  }
};

static Mpv2HltParseState mpv2_hlt_state = MPV2_HLT_WAIT_HEADER_0;
static uint8_t mpv2_hlt_buf[MPV2_HLT331_DATA_LEN];
static uint8_t mpv2_hlt_len = 0;
static uint8_t mpv2_hlt_idx = 0;
static uint8_t mpv2_hlt_crc = 0;
static Mpv2Hlt331State mpv2_hlt = { false, 0, 0, 0, 0 };
static bool mpv2_hlt_have_frame = false;
static uint32_t mpv2_hlt_last_frame_ms = 0;

static uint32_t mpv2_boot_ms = 0;
static bool mpv2_boot_hold_done = false;
static bool mpv2_unwanted_active = false;
static uint32_t mpv2_unwanted_since_ms = 0;
static bool mpv2_vbus_en = true;

// CRC-8/MAXIM (init 0x00, reflected polynomial 0x8C)
static uint8_t mpv2_crc8_maxim_update(uint8_t crc, uint8_t byte) {
  crc ^= byte;
  for (uint8_t i = 0; i < 8; i++) {
    if (crc & 0x01) {
      crc = (uint8_t)((crc >> 1) ^ 0x8C);
    } else {
      crc = (uint8_t)(crc >> 1);
    }
  }
  return crc;
}

static bool mpv2_cw2217_read_regs(uint8_t regs[MPV2_CW2217_READ_LEN]) {
  Wire.beginTransmission((uint8_t)MPV2_CW2217_ADDR);
  Wire.write((uint8_t)0x00);
  // MUST pass true (STOP): Heltec_nRF52@1.7.0 Wire_nRF52.cpp:247 can hang
  // forever in while(!_p_twim->EVENTS_SUSPENDED) without checking EVENTS_ERROR
  // on repeated-start when a target NACKs.
  if (Wire.endTransmission(true) != 0) {
    return false;
  }

  if (Wire.requestFrom((uint8_t)MPV2_CW2217_ADDR, (uint8_t)MPV2_CW2217_READ_LEN) != MPV2_CW2217_READ_LEN) {
    while (Wire.available()) {
      (void)Wire.read();
    }
    return false;
  }

  for (uint8_t i = 0; i < MPV2_CW2217_READ_LEN; i++) {
    regs[i] = (uint8_t)Wire.read();
  }
  return true;
}

static bool mpv2_cw2217_read(uint16_t &out_mv, uint8_t &out_pct) {
  uint8_t r1[MPV2_CW2217_READ_LEN];
  uint8_t r2[MPV2_CW2217_READ_LEN];
  bool matched = false;

  // Double-read tear protection across VCELL (0x02..0x03) and SOC (0x04..0x05)
  for (uint8_t attempt = 0; attempt < 3; attempt++) {
    if (!mpv2_cw2217_read_regs(r1)) {
      return false;
    }
    if (!mpv2_cw2217_read_regs(r2)) {
      return false;
    }
    if (memcmp(&r1[MPV2_CW2217_REG_VCELL_H], &r2[MPV2_CW2217_REG_VCELL_H], 4) == 0) {
      matched = true;
      break;
    }
  }

  if (!matched) {
    return false;
  }

  if (r2[MPV2_CW2217_REG_CHIP_ID] != MPV2_CW2217_CHIP_ID_VAL) {
    return false;
  }
  if (r2[MPV2_CW2217_REG_MODE_CFG] != MPV2_CW2217_MODE_ACTIVE) {
    return false;
  }

  const uint32_t mv = ((((uint32_t)(r2[MPV2_CW2217_REG_VCELL_H] & 0x3F)) << 8) | r2[MPV2_CW2217_REG_VCELL_H + 1]) * 5UL / 16UL;
  if (mv < MPV2_BAT_MIN_MV || mv > MPV2_BAT_MAX_MV) {
    return false;
  }

  const uint32_t soc = ((uint32_t)r2[MPV2_CW2217_REG_SOC_H] << 8) | r2[MPV2_CW2217_REG_SOC_H + 1];
  uint32_t pct32 = (soc + 128UL) >> 8;
  if (pct32 > 100UL) {
    pct32 = 100UL;
  }

  out_mv = (uint16_t)mv;
  out_pct = (uint8_t)pct32;
  return true;
}

static void mpv2_hlt331_feed(uint8_t b) {
  switch (mpv2_hlt_state) {
    case MPV2_HLT_WAIT_HEADER_0:
      if (b == MPV2_HLT331_HDR0) {
        mpv2_hlt_state = MPV2_HLT_WAIT_HEADER_1;
      }
      break;

    case MPV2_HLT_WAIT_HEADER_1:
      if (b == MPV2_HLT331_HDR1) {
        mpv2_hlt_state = MPV2_HLT_WAIT_LENGTH;
      } else if (b == MPV2_HLT331_HDR0) {
        // Stay in WAIT_HEADER_1 for A5 A5 5A resync
        mpv2_hlt_state = MPV2_HLT_WAIT_HEADER_1;
      } else {
        mpv2_hlt_state = MPV2_HLT_WAIT_HEADER_0;
      }
      break;

    case MPV2_HLT_WAIT_LENGTH:
      if (b == MPV2_HLT331_DATA_LEN) {
        mpv2_hlt_len = b;
        mpv2_hlt_idx = 0;
        mpv2_hlt_crc = mpv2_crc8_maxim_update(0, b);
        mpv2_hlt_state = MPV2_HLT_READ_DATA;
      } else if (b == MPV2_HLT331_HDR0) {
        // Resync on stray 0xA5 (e.g. A5 5A A5 5A 0D)
        mpv2_hlt_state = MPV2_HLT_WAIT_HEADER_1;
      } else {
        mpv2_hlt_state = MPV2_HLT_WAIT_HEADER_0;
      }
      break;

    case MPV2_HLT_READ_DATA:
      mpv2_hlt_buf[mpv2_hlt_idx++] = b;
      mpv2_hlt_crc = mpv2_crc8_maxim_update(mpv2_hlt_crc, b);
      if (mpv2_hlt_idx >= mpv2_hlt_len) {
        mpv2_hlt_state = MPV2_HLT_READ_CRC;
      }
      break;

    case MPV2_HLT_READ_CRC:
      if (b == mpv2_hlt_crc) {
        const uint8_t *d = mpv2_hlt_buf;
        mpv2_hlt.charging = (d[0] & 0x01) != 0;
        uint8_t pct = (uint8_t)(d[0] >> 1);
        mpv2_hlt.batteryPercent = (pct > 100) ? 100 : pct;
        mpv2_hlt.c1State = d[1] & 0x03;
        mpv2_hlt.c2State = (d[1] >> 2) & 0x03;
        mpv2_hlt.batteryMv = (uint16_t)(d[4] | ((uint16_t)d[5] << 8));
        mpv2_hlt_have_frame = true;
        mpv2_hlt_last_frame_ms = millis();
        mpv2_hlt_state = MPV2_HLT_WAIT_HEADER_0;
      } else {
        mpv2_hlt_state = (b == MPV2_HLT331_HDR0) ? MPV2_HLT_WAIT_HEADER_1 : MPV2_HLT_WAIT_HEADER_0;
      }
      break;
  }
}

static bool mpv2_hlt_is_fresh(uint32_t now) {
  return mpv2_hlt_have_frame && ((uint32_t)(now - mpv2_hlt_last_frame_ms) <= MPV2_HLT331_FRESH_MS);
}

static bool mpv2_hlt_is_asleep() {
  return digitalRead(PIN_HLT331_IO2) == LOW;
}

static bool mpv2_hlt_is_usable(bool hlt_fresh) {
  return mpv2_hlt_have_frame && (hlt_fresh || mpv2_hlt_is_asleep());
}

static void mpv2_vbus_update() {
  const uint32_t now = millis();
  if (!mpv2_boot_hold_done && (uint32_t)(now - mpv2_boot_ms) >= MPV2_BOOT_HOLD_MS) {
    mpv2_boot_hold_done = true;
  }

  const bool hlt_fresh = mpv2_hlt_is_fresh(now);
  // DRP-safe policy: when HLT331 telemetry is fresh, c2State == 1 is authoritative
  // even at 100% battery. Fall back to TinyUSB state only when !hlt_fresh to avoid
  // latching HIGH on DRP phones or PD PR_Swap back-feed.
  const bool usb_host_active = TinyUSBDevice.mounted() && !TinyUSBDevice.suspended();
  const bool wants_vbus = !mpv2_boot_hold_done || (hlt_fresh ? (mpv2_hlt.c2State == 1) : usb_host_active);

  if (wants_vbus) {
    mpv2_unwanted_active = false;
    if (!mpv2_vbus_en) {
      digitalWrite(PIN_USB_VBUS_EN, HIGH);
      mpv2_vbus_en = true;
    }
  } else {
    if (!mpv2_unwanted_active) {
      mpv2_unwanted_active = true;
      mpv2_unwanted_since_ms = now;
    }
    if (mpv2_boot_hold_done && (uint32_t)(now - mpv2_unwanted_since_ms) >= MPV2_VBUS_DEBOUNCE_MS) {
      if (mpv2_vbus_en) {
        digitalWrite(PIN_USB_VBUS_EN, LOW);
        mpv2_vbus_en = false;
      }
    }
  }
}

bool mpv2_power_init() {
  // Strict pin-before-begin order: default HT-n5262 Wire pins (26, 27) clobber
  // HLT331 RX pin 26 if Wire.begin() runs first.
  Wire.setPins(PIN_CW2217_SDA, PIN_CW2217_SCL);
  Wire.begin();

  // Strict pin-before-begin order: default HT-n5262 Serial2 pins (37, 39) clobber
  // TFT MOSI pin 39 if Serial2.begin() runs first.
  Serial2.setPins(PIN_HLT331_RX, PIN_HLT331_TX);
  Serial2.begin(115200);

  pinMode(PIN_HLT331_IO1, INPUT_PULLDOWN);
  pinMode(PIN_HLT331_IO2, INPUT_PULLDOWN);

  digitalWrite(PIN_USB_VBUS_EN, HIGH);
  pinMode(PIN_USB_VBUS_EN, OUTPUT);

  mpv2_boot_ms = millis();
  mpv2_boot_hold_done = false;
  mpv2_unwanted_active = false;
  mpv2_unwanted_since_ms = 0;
  mpv2_vbus_en = true;

  mpv2_hlt_state = MPV2_HLT_WAIT_HEADER_0;
  mpv2_hlt_have_frame = false;
  mpv2_hlt_last_frame_ms = 0;

  uint16_t init_mv = 0;
  uint8_t init_pct = 0;
  (void)mpv2_cw2217_read(init_mv, init_pct);

  // Always return true so pmu_ready stays true and update_pmu() always runs.
  return true;
}

void mpv2_power_poll() {
  while (Serial2.available()) {
    mpv2_hlt331_feed((uint8_t)Serial2.read());
  }
  mpv2_vbus_update();
}

bool mpv2_power_read(uint16_t &out_mv, uint8_t &out_pct, bool &out_charging, bool &out_ext_pwr) {
  uint16_t cw_mv = 0;
  uint8_t cw_pct = 0;
  const bool cw_ok = mpv2_cw2217_read(cw_mv, cw_pct);

  const uint32_t now = millis();
  const bool hlt_fresh = mpv2_hlt_is_fresh(now);
  const bool hlt_usable = mpv2_hlt_is_usable(hlt_fresh);
  const bool hlt_volt_ok = hlt_usable && (mpv2_hlt.batteryMv >= MPV2_BAT_MIN_MV) && (mpv2_hlt.batteryMv <= MPV2_BAT_MAX_MV);

  out_charging = hlt_fresh && mpv2_hlt.charging;
  out_ext_pwr = hlt_fresh && mpv2_hlt.inputPresent();

  const bool cw_divergent = cw_ok && hlt_fresh && hlt_volt_ok &&
                            (abs((int)cw_mv - (int)mpv2_hlt.batteryMv) > MPV2_BAT_DIVERGENCE_MV);

  if (cw_ok && !cw_divergent) {
    out_mv = cw_mv;
    out_pct = cw_pct;
    if (out_pct == 99 && hlt_usable && mpv2_hlt.batteryPercent == 100) {
      out_pct = 100;
    }
    return true;
  }

  if (hlt_volt_ok) {
    out_mv = mpv2_hlt.batteryMv;
    out_pct = mpv2_hlt.batteryPercent;
    return true;
  }

  return false;
}

void mpv2_power_sleep() {
  // Safely stop NRF_UARTE1 without racing UARTE1_IRQHandler (which re-triggers
  // TASKS_STARTRX=1 on EVENTS_ENDRX).
  NVIC_DisableIRQ(UARTE1_IRQn);
  NRF_UARTE1->INTENCLR = 0xFFFFFFFFUL;
  NRF_UARTE1->EVENTS_RXTO = 0;
  NRF_UARTE1->EVENTS_TXSTOPPED = 0;
  NRF_UARTE1->TASKS_STOPRX = 1;
  NRF_UARTE1->TASKS_STOPTX = 1;
  uint32_t t0 = millis();
  while ((!NRF_UARTE1->EVENTS_RXTO || !NRF_UARTE1->EVENTS_TXSTOPPED) && ((uint32_t)(millis() - t0) < 20UL)) {}
  NRF_UARTE1->ENABLE = 0;
  NRF_UARTE1->PSEL.RXD = 0xFFFFFFFFUL;
  NRF_UARTE1->PSEL.TXD = 0xFFFFFFFFUL;
  NRF_UARTE1->PSEL.CTS = 0xFFFFFFFFUL;
  NRF_UARTE1->PSEL.RTS = 0xFFFFFFFFUL;

  Wire.end();
  NRF_TWIM0->PSEL.SCL = 0xFFFFFFFFUL;
  NRF_TWIM0->PSEL.SDA = 0xFFFFFFFFUL;

  digitalWrite(PIN_USB_VBUS_EN, LOW);
  mpv2_vbus_en = false;

  const uint8_t sleep_pins[] = {
    PIN_CW2217_SDA,
    PIN_CW2217_SCL,
    PIN_HLT331_RX,
    PIN_HLT331_TX,
    PIN_HLT331_IO1,
    PIN_HLT331_IO2,
  };
  for (uint8_t i = 0; i < sizeof(sleep_pins) / sizeof(sleep_pins[0]); i++) {
    const uint32_t nrf_pin = g_ADigitalPinMap[sleep_pins[i]];
    if (nrf_pin != 0xff) {
      nrf_gpio_cfg_default(nrf_pin);
    }
  }
}

#endif // MESHPOCKET_V2_POWER_H
