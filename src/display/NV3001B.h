/**
 * The MIT License (MIT)
 *
 * Copyright (c) 2018 by ThingPulse, Daniel Eichhorn
 * Copyright (c) 2018 by Fabrice Weinberg
 * Copyright (c) 2024 by Heltec AutoMation
 * Copyright (c) 2026 by RNode Firmware CE contributors
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

#ifndef NV3001B_H
#define NV3001B_H

#include <Arduino.h>
#include <SPI.h>
#include <stdint.h>
#include <string.h>
#include "OLEDDisplay.h"

#define NV3001B_SWRESET 0x01
#define NV3001B_SLPIN   0x10
#define NV3001B_SLPOUT  0x11
#define NV3001B_INVOFF  0x20
#define NV3001B_DISPOFF 0x28
#define NV3001B_DISPON  0x29
#define NV3001B_CASET   0x2A
#define NV3001B_RASET   0x2B
#define NV3001B_RAMWR   0x2C
#define NV3001B_MADCTL  0x36
#define NV3001B_COLMOD  0x3A

#define NV3001B_MADCTL_MY  0x80
#define NV3001B_MADCTL_MX  0x40
#define NV3001B_MADCTL_MV  0x20
#define NV3001B_MADCTL_RGB 0x00

#define NV3001B_PANEL_W 220
#define NV3001B_PANEL_H 128
// Fixed framebuffer allocation covering both landscape (220 * 16 = 3520)
// and portrait (128 * ceil(220 / 8) = 128 * 28 = 3584) without heap overflow.
#define NV3001B_BUF_SIZE 3584

class NV3001BSpi : public OLEDDisplay {
  private:
    SPIClass   *_spi;
    int8_t      _rst;
    int8_t      _dc;
    int8_t      _cs;
    SPISettings _spiSettings;
    uint16_t    _RGB;
    uint8_t     _buffheight;
    // Fixed RAM-backed scanline buffer for nRF52 EasyDMA transfers.
    uint16_t    _linebuf[NV3001B_PANEL_W];

    inline void set_CS(uint8_t level) {
      if (_cs >= 0) {
        digitalWrite(_cs, level);
      }
    }

    void sendCommandData1(uint8_t cmd, uint8_t d0) {
      uint8_t c = cmd;
      uint8_t d[1] = { d0 };
      _spi->beginTransaction(_spiSettings);
      set_CS(LOW);
      digitalWrite(_dc, LOW);
      _spi->transfer(&c, nullptr, 1);
      digitalWrite(_dc, HIGH);
      _spi->transfer(d, nullptr, 1);
      set_CS(HIGH);
      _spi->endTransaction();
    }

    void sendCommandData2(uint8_t cmd, uint8_t d0, uint8_t d1) {
      uint8_t c = cmd;
      uint8_t d[2] = { d0, d1 };
      _spi->beginTransaction(_spiSettings);
      set_CS(LOW);
      digitalWrite(_dc, LOW);
      _spi->transfer(&c, nullptr, 1);
      digitalWrite(_dc, HIGH);
      _spi->transfer(d, nullptr, 2);
      set_CS(HIGH);
      _spi->endTransaction();
    }

    void setAddrWindowInTx(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1) {
      uint8_t cmd;
      uint8_t data[4];

      cmd = NV3001B_CASET;
      digitalWrite(_dc, LOW);
      _spi->transfer(&cmd, nullptr, 1);
      data[0] = (uint8_t)(x0 >> 8);
      data[1] = (uint8_t)(x0 & 0xFF);
      data[2] = (uint8_t)(x1 >> 8);
      data[3] = (uint8_t)(x1 & 0xFF);
      digitalWrite(_dc, HIGH);
      _spi->transfer(data, nullptr, 4);

      cmd = NV3001B_RASET;
      digitalWrite(_dc, LOW);
      _spi->transfer(&cmd, nullptr, 1);
      data[0] = (uint8_t)(y0 >> 8);
      data[1] = (uint8_t)(y0 & 0xFF);
      data[2] = (uint8_t)(y1 >> 8);
      data[3] = (uint8_t)(y1 & 0xFF);
      digitalWrite(_dc, HIGH);
      _spi->transfer(data, nullptr, 4);

      cmd = NV3001B_RAMWR;
      digitalWrite(_dc, LOW);
      _spi->transfer(&cmd, nullptr, 1);
      digitalWrite(_dc, HIGH);
    }

    void fillGramBlack(uint16_t w, uint16_t h) {
      if (w == 0 || h == 0 || w > NV3001B_PANEL_W) return;
      memset(_linebuf, 0, sizeof(uint16_t) * w);
      _spi->beginTransaction(_spiSettings);
      set_CS(LOW);
      setAddrWindowInTx(0, 0, w - 1, h - 1);
      for (uint16_t y = 0; y < h; y++) {
        _spi->transfer(reinterpret_cast<uint8_t *>(_linebuf), nullptr, 2 * w);
      }
      set_CS(HIGH);
      _spi->endTransaction();
    }

    int getBufferOffset(void) {
      return 0;
    }

  protected:
    inline void sendCommand(uint8_t cmd) {
      uint8_t c = cmd;
      _spi->beginTransaction(_spiSettings);
      set_CS(LOW);
      digitalWrite(_dc, LOW);
      _spi->transfer(&c, nullptr, 1);
      digitalWrite(_dc, HIGH);
      set_CS(HIGH);
      _spi->endTransaction();
    }

    virtual void sendInitCommands() {
      struct InitCmd {
        uint8_t cmd;
        uint8_t len;
        uint8_t d0;
        uint8_t d1;
      };

      sendCommand(NV3001B_SWRESET);
      delay(120);

      static const InitCmd init_cmds[] = {
        { 0xFF, 1, 0xA5, 0x00 },
        { 0x41, 1, 0x00, 0x00 },
        { 0x50, 1, 0x02, 0x00 },
        { 0x52, 1, 0x6E, 0x00 },
        { 0x57, 1, 0x02, 0x00 },
        { 0x46, 1, 0x11, 0x00 },
        { 0x47, 2, 0x00, 0x01 },
        { 0x8F, 2, 0x22, 0x03 },
        { 0x9A, 1, 0x78, 0x00 },
        { 0x9B, 1, 0x78, 0x00 },
        { 0x9C, 1, 0xA0, 0x00 },
        { 0x9D, 1, 0x17, 0x00 },
        { 0x9E, 1, 0xC1, 0x00 },
        { 0x83, 1, 0x5A, 0x00 },
        { 0x84, 1, 0xB6, 0x00 },
        { 0xFF, 1, 0xA5, 0x00 },
        { 0x85, 1, 0x5F, 0x00 },
        { 0x6E, 1, 0x0F, 0x00 },
        { 0x7E, 1, 0x0F, 0x00 },
        { 0x60, 1, 0x00, 0x00 },
        { 0x70, 1, 0x00, 0x00 },
        { 0x6D, 1, 0x33, 0x00 },
        { 0x7D, 1, 0x37, 0x00 },
        { 0x61, 1, 0x09, 0x00 },
        { 0x71, 1, 0x0A, 0x00 },
        { 0x6C, 1, 0x2A, 0x00 },
        { 0x7C, 1, 0x36, 0x00 },
        { 0x62, 1, 0x11, 0x00 },
        { 0x72, 1, 0x10, 0x00 },
        { 0x68, 1, 0x4E, 0x00 },
        { 0x78, 1, 0x4E, 0x00 },
        { 0x66, 1, 0x36, 0x00 },
        { 0x76, 1, 0x3C, 0x00 },
        { 0x1A, 1, 0x1C, 0x00 },
        { 0x7B, 1, 0x14, 0x00 },
        { 0x63, 1, 0x0D, 0x00 },
        { 0x73, 1, 0x0A, 0x00 },
        { 0x6A, 1, 0x16, 0x00 },
        { 0x7A, 1, 0x12, 0x00 },
        { 0x64, 1, 0x0B, 0x00 },
        { 0x74, 1, 0x0A, 0x00 },
        { 0x69, 1, 0x08, 0x00 },
        { 0x79, 1, 0x0A, 0x00 },
        { 0x65, 1, 0x06, 0x00 },
        { 0x75, 1, 0x07, 0x00 },
        { 0x67, 1, 0x23, 0x00 },
        { 0x77, 1, 0x44, 0x00 },
        { 0xE0, 1, 0x00, 0x00 },
        { 0xE9, 1, 0x30, 0x00 },
        { 0xEB, 1, 0xB7, 0x00 },
        { 0xEC, 1, 0x00, 0x00 },
        { 0xED, 1, 0x11, 0x00 },
        { 0xF0, 1, 0xB7, 0x00 },
        { 0x53, 1, 0x04, 0x00 },
        { 0x54, 1, 0x04, 0x00 },
        { 0x55, 1, 0x40, 0x00 },
        { 0x56, 1, 0x40, 0x00 },
        { 0xA0, 2, 0x60, 0x01 },
        { 0xA1, 1, 0x84, 0x00 },
        { 0xA2, 1, 0x85, 0x00 },
        { 0xAB, 2, 0x00, 0x02 },
        { 0xAC, 2, 0x00, 0x06 },
        { 0xAD, 2, 0x00, 0x03 },
        { 0xAE, 2, 0x00, 0x07 },
        { 0xC7, 1, 0x01, 0x00 },
        { 0xB9, 1, 0x82, 0x00 },
        { 0xBA, 1, 0x83, 0x00 },
        { 0xBB, 1, 0x00, 0x00 },
        { 0xBC, 1, 0x81, 0x00 },
        { 0xBD, 1, 0x02, 0x00 },
        { 0xBE, 1, 0x01, 0x00 },
        { 0xBF, 1, 0x04, 0x00 },
        { 0xC0, 1, 0x03, 0x00 },
        { 0xC8, 1, 0x55, 0x00 },
        { 0xC9, 1, 0xC9, 0x00 },
        { 0xCA, 1, 0xC8, 0x00 },
        { 0xCB, 1, 0xCB, 0x00 },
        { 0xCC, 1, 0xCA, 0x00 },
        { 0xCD, 1, 0x55, 0x00 },
        { 0xCE, 1, 0xCE, 0x00 },
        { 0xCF, 1, 0xCD, 0x00 },
        { 0xD0, 1, 0xD0, 0x00 },
        { 0xD1, 1, 0xCF, 0x00 },
        { 0xF2, 1, 0x46, 0x00 },
        { 0xA8, 1, 0x04, 0x00 },
        { 0xA9, 1, 0xB0, 0x00 },
        { 0xAA, 1, 0xA3, 0x00 },
        { 0xB6, 1, 0x00, 0x00 },
        { 0xB7, 1, 0xB0, 0x00 },
        { 0xB8, 1, 0xA3, 0x00 },
        { 0xC4, 1, 0x03, 0x00 },
        { 0xC5, 1, 0xB0, 0x00 },
        { 0xC6, 1, 0xA3, 0x00 },
        { 0x80, 1, 0x10, 0x00 },
        { 0xFF, 1, 0x00, 0x00 },
        { 0x35, 1, 0x00, 0x00 },
      };

      for (size_t i = 0; i < sizeof(init_cmds) / sizeof(init_cmds[0]); i++) {
        if (init_cmds[i].len == 2) {
          sendCommandData2(init_cmds[i].cmd, init_cmds[i].d0, init_cmds[i].d1);
        } else {
          sendCommandData1(init_cmds[i].cmd, init_cmds[i].d0);
        }
      }

      sendCommand(NV3001B_SLPOUT);
      delay(120);

      // COLMOD: 16-bit RGB565
      sendCommandData1(NV3001B_COLMOD, 0x05);

      // INVOFF: normal polarity on this NV3001B IPS panel (do NOT send 0x21 INVON)
      sendCommand(NV3001B_INVOFF);

      // MADCTL: upright 220x128 landscape (MX | MV | RGB) so OLEDDisplay::init()'s
      // automatic resetDisplay() -> display() flush has a valid orientation.
      sendCommandData1(NV3001B_MADCTL, NV3001B_MADCTL_MX | NV3001B_MADCTL_MV | NV3001B_MADCTL_RGB);

      sendCommand(NV3001B_DISPON);
      delay(20);

      fillGramBlack(NV3001B_PANEL_W, NV3001B_PANEL_H);
    }

  public:
    NV3001BSpi(SPIClass *spiClass, int8_t rst, int8_t dc, int8_t cs) {
      this->_spi = spiClass;
      this->_rst = rst;
      this->_dc  = dc;
      this->_cs  = cs;
      this->_spiSettings = SPISettings(8000000, MSBFIRST, SPI_MODE0);
      this->_RGB = __builtin_bswap16(0xFFFF);

      // Set geometry fields directly instead of calling OLEDDisplay::setGeometry(),
      // which would compute 220*128/8 = 3520 and overflow by 64 bytes in portrait.
      this->geometry = GEOMETRY_RAWMODE;
      this->displayWidth = NV3001B_PANEL_W;
      this->displayHeight = NV3001B_PANEL_H;
      this->_buffheight = 16;
      this->displayBufferSize = NV3001B_BUF_SIZE;
    }

    bool connect() {
      if (_cs >= 0) {
        pinMode(_cs, OUTPUT);
        digitalWrite(_cs, HIGH);
      }
      if (_dc >= 0) {
        pinMode(_dc, OUTPUT);
        digitalWrite(_dc, HIGH);
      }

      _spi->begin();

      if (_rst >= 0) {
        pinMode(_rst, OUTPUT);
        digitalWrite(_rst, HIGH);
        delay(10);
        digitalWrite(_rst, LOW);
        delay(20);
        digitalWrite(_rst, HIGH);
        delay(120); // mandatory post-reset delay for NV3001B OTP reload
      }

      return true;
    }

    void display(void) {
      if (!buffer) return;

      #ifdef OLEDDISPLAY_DOUBLE_BUFFER
        if (!buffer_back) return;

        uint16_t minBoundY = UINT16_MAX;
        uint16_t maxBoundY = 0;
        uint16_t minBoundX = UINT16_MAX;
        uint16_t maxBoundX = 0;

        for (uint16_t y = 0; y < _buffheight; y++) {
          for (uint16_t x = 0; x < displayWidth; x++) {
            uint16_t pos = x + y * displayWidth;
            if (buffer[pos] != buffer_back[pos]) {
              if (y < minBoundY) minBoundY = y;
              if (y > maxBoundY) maxBoundY = y;
              if (x < minBoundX) minBoundX = x;
              if (x > maxBoundX) maxBoundX = x;
            }
            buffer_back[pos] = buffer[pos];
          }
          yield();
        }

        if (minBoundY == UINT16_MAX) return;

        _spi->beginTransaction(_spiSettings);
        set_CS(LOW);

        uint16_t count = maxBoundX - minBoundX + 1;
        for (uint16_t y = minBoundY; y <= maxBoundY; y++) {
          for (int temp = 0; temp < 8; temp++) {
            uint16_t row = y * 8 + temp;
            if (row >= displayHeight) break;
            setAddrWindowInTx(minBoundX, row, maxBoundX, row);
            for (uint16_t x = minBoundX; x <= maxBoundX; x++) {
              _linebuf[x - minBoundX] = ((buffer[x + y * displayWidth] >> temp) & 0x01) ? _RGB : 0;
            }
            _spi->transfer(reinterpret_cast<uint8_t *>(_linebuf), nullptr, 2 * count);
          }
        }

        set_CS(HIGH);
        _spi->endTransaction();
      #else
        _spi->beginTransaction(_spiSettings);
        set_CS(LOW);

        for (uint16_t y = 0; y < _buffheight; y++) {
          for (int temp = 0; temp < 8; temp++) {
            uint16_t row = y * 8 + temp;
            if (row >= displayHeight) break;
            setAddrWindowInTx(0, row, displayWidth - 1, row);
            for (uint16_t x = 0; x < displayWidth; x++) {
              _linebuf[x] = ((buffer[x + y * displayWidth] >> temp) & 0x01) ? _RGB : 0;
            }
            _spi->transfer(reinterpret_cast<uint8_t *>(_linebuf), nullptr, 2 * displayWidth);
          }
          yield();
        }

        set_CS(HIGH);
        _spi->endTransaction();
      #endif
    }

    virtual void setRotation(uint8_t r) {
      uint8_t madctl;
      switch (r & 0x03) {
        case 0:
          madctl = NV3001B_MADCTL_MX | NV3001B_MADCTL_MV | NV3001B_MADCTL_RGB; // 0x60
          this->displayWidth = 220;
          this->displayHeight = 128;
          this->_buffheight = 16;
          break;
        case 1:
          madctl = NV3001B_MADCTL_MY | NV3001B_MADCTL_MX | NV3001B_MADCTL_RGB; // 0xC0
          this->displayWidth = 128;
          this->displayHeight = 220;
          this->_buffheight = 28;
          break;
        case 2:
          madctl = NV3001B_MADCTL_MY | NV3001B_MADCTL_MV | NV3001B_MADCTL_RGB; // 0xA0
          this->displayWidth = 220;
          this->displayHeight = 128;
          this->_buffheight = 16;
          break;
        case 3:
        default:
          madctl = NV3001B_MADCTL_RGB; // 0x00
          this->displayWidth = 128;
          this->displayHeight = 220;
          this->_buffheight = 28;
          break;
      }

      sendCommandData1(NV3001B_MADCTL, madctl);
      fillGramBlack(this->displayWidth, this->displayHeight);
      if (buffer) clear();
      #ifdef OLEDDISPLAY_DOUBLE_BUFFER
        if (buffer_back) {
          memset(buffer_back, 0xFF, displayBufferSize);
        }
      #endif
    }

    virtual void resetOrientation() {
      setRotation(0);
    }

    virtual void flipScreenVertically() {
      setRotation(2);
    }

    virtual void mirrorScreen() {
      sendCommandData1(NV3001B_MADCTL, NV3001B_MADCTL_MY | NV3001B_MADCTL_MX | NV3001B_MADCTL_MV | NV3001B_MADCTL_RGB);
    }

    void setRGB(uint16_t c) {
      this->_RGB = __builtin_bswap16(c);
    }

    void drawBitmap(int16_t startX, int16_t startY, const uint8_t *bitmap, int16_t w, int16_t h, uint16_t fg, uint16_t bg) {
      if (!buffer || !bitmap || w <= 0 || h <= 0) return;

      const OLEDDISPLAY_COLOR fgCol = (fg != 0) ? WHITE : BLACK;
      const OLEDDISPLAY_COLOR bgCol = (bg != 0) ? WHITE : BLACK;
      int16_t byteWidth = (w + 7) / 8;

      for (int16_t j = 0; j < h; j++) {
        int16_t py = startY + j;
        if (py < 0 || py >= (int16_t)displayHeight) continue;
        for (int16_t i = 0; i < w; i++) {
          int16_t px = startX + i;
          if (px < 0 || px >= (int16_t)displayWidth) continue;
          uint8_t byte = pgm_read_byte(bitmap + j * byteWidth + (i >> 3));
          bool bit = (byte & (0x80 >> (i & 7))) != 0;
          setPixelColor(px, py, bit ? fgCol : bgCol);
        }
      }
    }

    void displayOn(void) {
      sendCommand(NV3001B_DISPON);
    }

    void displayOff(void) {
      sendCommand(NV3001B_DISPOFF);
    }
};

#endif
