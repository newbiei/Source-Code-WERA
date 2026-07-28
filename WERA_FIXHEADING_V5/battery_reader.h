#ifndef BATTERY_READER_H
#define BATTERY_READER_H

#include <Arduino.h>
#include <cmath>

// ============================================================
// BatteryReader — non-blocking ADC sampling + kalibrasi linear
//
// Hasil kalibrasi (27 Juli 2026, 10 titik, R²=0.9999):
//   Vbat = (raw_ADC * 0.004084) + 0.68420 + 0.40 offset
//
// EMA filter alpha=0.2, output dibulatkan 2 desimal.
// ============================================================

class BatteryReader {
public:
  BatteryReader(uint8_t pin, float alpha = 0.2f)
    : _pin(pin)
    , _alpha(alpha)
    , _lastVbat(0.0f)
    , _sum(0)
    , _count(0)
  {}

  // Set jumlah sampel rata-rata dan mulai dari awal
  void begin(uint8_t oversample = 25) {
    _target = oversample;
    _sum = 0;
    _count = 0;
    _lastVbat = 0.0f;
    pinMode(_pin, INPUT);
    analogSetPinAttenuation(_pin, ADC_11db);
  }

  // Panggil tiap loop() — ambil 1 sampel tanpa blocking.
  // Kembalikan true saat rata-rata selesai & tegangan terbaru tersedia.
  bool tick() {
    _sum += analogRead(_pin);
    _count++;

    if (_count >= _target) {
      float raw = (float)_sum / _target;
      _sum = 0;
      _count = 0;

      float vbat = (raw * 0.004084f) + 0.68420f;

      // EMA filter
      if (_lastVbat < 0.1f) {
        _lastVbat = vbat;
      } else {
        _lastVbat = (1.0f - _alpha) * _lastVbat + _alpha * vbat;
      }

      _voltage = roundf((_lastVbat + 0.40f) * 100.0f) / 100.0f;
      return true;
    }
    return false;
  }

  // Panggil tiap loop() — blocking, tunggu semua sampel.
  // Cocok untuk setup() atau saat delay ~10ms tidak masalah.
  float readBlocking() {
    uint32_t sum = 0;
    for (int i = 0; i < _target; i++) {
      sum += analogRead(_pin);
      delayMicroseconds(400);
    }
    float raw = (float)sum / _target;
    float vbat = (raw * 0.004084f) + 0.68420f;

    if (_lastVbat < 0.1f) {
      _lastVbat = vbat;
    } else {
      _lastVbat = (1.0f - _alpha) * _lastVbat + _alpha * vbat;
    }

    _voltage = roundf((_lastVbat + 0.21f) * 100.0f) / 100.0f;
    return _voltage;
  }

  // ---- akses hasil ----

  float voltage()      const { return _voltage; }

  int percent(float vmin = 6.0f, float vmax = 8.6f) const {
    if (vmax <= vmin) return 0;
    float v = _voltage;
    if (v <= vmin) return 0;
    if (v >= vmax) return 100;
    return (int)((v - vmin) * 100.0f / (vmax - vmin));
  }

  bool isLow(float threshold = 6.0f) const {
    return _voltage > 0.5f && _voltage < threshold;
  }

private:
  uint8_t  _pin;
  float    _alpha;
  uint8_t  _target = 25;
  uint32_t _sum    = 0;
  uint8_t  _count  = 0;
  float    _voltage   = 0.0f;
  float    _lastVbat  = 0.0f;
};

#endif // BATTERY_READER_H
