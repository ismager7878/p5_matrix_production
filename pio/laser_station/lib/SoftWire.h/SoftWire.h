// SoftWire - bit-banged I2C master that can be passed anywhere a TwoWire* is
// expected (e.g. the STM32duino VL53LX driver).
//
// Several SoftWire buses may share one SCL pin as long as each has its own SDA
// pin: an idle bus keeps SDA high, so its devices never see a START condition
// while another bus is clocking SCL. All buses must be used from one task.
#pragma once

#include <Arduino.h>
#include <Wire.h>
#include "driver/gpio.h"

class SoftWire : public TwoWire {
public:
   SoftWire(int sdaPin, int sclPin, uint32_t halfPeriodUs = 2)
      : TwoWire(0), _sda((gpio_num_t)sdaPin), _scl((gpio_num_t)sclPin), _half(halfPeriodUs) {}

   // Configures both pins as open-drain (with the weak internal pull-up as a
   // fallback; the breakout boards' pull-ups do the real work) and releases
   // the bus.
   bool beginBus()
   {
      pinMode(_sda, OUTPUT_OPEN_DRAIN | PULLUP);
      pinMode(_scl, OUTPUT_OPEN_DRAIN | PULLUP);
      gpio_set_level(_sda, 1);
      gpio_set_level(_scl, 1);
      return true;
   }

   bool end() override { return true; }
   bool setClock(uint32_t freq) override
   {
      // Rough: each bit is two half periods plus GPIO overhead.
      _half = freq >= 250000 ? 1 : (500000 / freq);
      return true;
   }

   // ---- master write ----
   void beginTransmission(uint8_t address) override
   {
      _txAddr = address;
      _txLen = 0;
   }

   size_t write(uint8_t b) override
   {
      if (_txLen >= sizeof(_txBuf)) return 0;
      _txBuf[_txLen++] = b;
      return 1;
   }

   size_t write(const uint8_t *data, size_t n) override
   {
      size_t i = 0;
      while (i < n && write(data[i])) i++;
      return i;
   }

   // Returns 0 = OK, 2 = address NACK, 3 = data NACK, 5 = SCL stuck low.
   uint8_t endTransmission(bool sendStop) override
   {
      if (!start()) return 5;
      if (!writeByte(_txAddr << 1)) { stop(); return 2; }
      for (size_t i = 0; i < _txLen; i++) {
         if (!writeByte(_txBuf[i])) { stop(); return 3; }
      }
      if (sendStop) stop();   // otherwise the next start() is a repeated START
      return 0;
   }
   uint8_t endTransmission() override { return endTransmission(true); }

   // ---- master read ----
   size_t requestFrom(uint8_t address, size_t len, bool sendStop) override
   {
      _rxLen = _rxIdx = 0;
      if (len > sizeof(_rxBuf)) len = sizeof(_rxBuf);
      if (!start()) return 0;
      if (!writeByte((address << 1) | 1)) { stop(); return 0; }
      for (size_t i = 0; i < len; i++) {
         _rxBuf[i] = readByte(i + 1 < len);   // ACK all but the last byte
      }
      _rxLen = len;
      if (sendStop) stop();
      return len;
   }
   size_t requestFrom(uint8_t address, size_t len) override { return requestFrom(address, len, true); }

   int available() override { return (int)(_rxLen - _rxIdx); }
   int read() override { return _rxIdx < _rxLen ? _rxBuf[_rxIdx++] : -1; }
   int peek() override { return _rxIdx < _rxLen ? _rxBuf[_rxIdx] : -1; }
   void flush() override {}

private:
   gpio_num_t _sda, _scl;
   uint32_t _half;

   // VL53LX does transfers of up to 256 data bytes + 2 register-index bytes.
   uint8_t _txBuf[264];
   size_t  _txLen = 0;
   uint8_t _txAddr = 0;
   uint8_t _rxBuf[264];
   size_t  _rxLen = 0, _rxIdx = 0;

   inline void wait() { delayMicroseconds(_half); }
   inline void sdaLow()  { gpio_set_level(_sda, 0); }
   inline void sdaHigh() { gpio_set_level(_sda, 1); }
   inline void sclLow()  { gpio_set_level(_scl, 0); }

   // Releases SCL and waits for it to actually go high (clock stretching).
   inline bool sclHigh()
   {
      gpio_set_level(_scl, 1);
      uint32_t t0 = micros();
      while (!gpio_get_level(_scl)) {
         if (micros() - t0 > 1000) return false;
      }
      return true;
   }

   // START (also used as repeated START): SDA falls while SCL is high.
   bool start()
   {
      sdaHigh();
      if (!sclHigh()) return false;
      wait();
      sdaLow();
      wait();
      sclLow();
      wait();
      return true;
   }

   // STOP: SDA rises while SCL is high.
   void stop()
   {
      sdaLow();
      wait();
      sclHigh();
      wait();
      sdaHigh();
      wait();
   }

   // Returns true if the device ACKed.
   bool writeByte(uint8_t b)
   {
      for (int bit = 7; bit >= 0; bit--) {
         if (b & (1 << bit)) sdaHigh(); else sdaLow();
         wait();
         sclHigh();
         wait();
         sclLow();
      }
      sdaHigh();              // release SDA for the ACK bit
      wait();
      sclHigh();
      wait();
      bool ack = gpio_get_level(_sda) == 0;
      sclLow();
      wait();
      return ack;
   }

   uint8_t readByte(bool ack)
   {
      uint8_t b = 0;
      sdaHigh();              // release SDA so the device can drive it
      for (int bit = 7; bit >= 0; bit--) {
         wait();
         sclHigh();
         wait();
         if (gpio_get_level(_sda)) b |= (1 << bit);
         sclLow();
      }
      if (ack) sdaLow(); else sdaHigh();
      wait();
      sclHigh();
      wait();
      sclLow();
      sdaHigh();
      wait();
      return b;
   }
};
