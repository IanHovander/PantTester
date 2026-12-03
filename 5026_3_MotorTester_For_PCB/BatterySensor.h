#ifndef BATTERY_SENSOR_H
#define BATTERY_SENSOR_H

#include <Arduino.h>
#include <math.h>
#include "uiState.h"
#include "JoystickCal.h"

// Battery voltage lookup + hysteresis
namespace {
  const double VOLTAGE_DISPLAY_HYSTERESIS = 0.85;

  // voltOutputs[i] = ADC reading at (i+1) volts, for the original board's
  // divider + ADC curve. Per-board gain error is corrected by cal.voltScale.
  const double voltOutputs[] PROGMEM = {
    63.8323343323343, 265.535136692216, 543.680850001171, 824.55967456976,
    1110.93789773868, 1395.46219003027, 1678.14737395047, 1964.09337213455,
    2245.24722389297, 2526.76324810938, 2814.72412788838, 3122.14942951109,
    3486.78646015036, 3937.9359639143
  };
}

class BatterySensor {
public:
  BatterySensor(UiState &state, JoystickCal &cal, int batteryPin)
    : _s(state),
      _cal(cal),
      _batteryPin(batteryPin),
      _voltIndex(0)
  {
    for (int i = 0; i < NUM_VOLT_SAMPLES; ++i) {
      _voltages[i] = 0.0;
    }
  }

  void begin() {
    pinMode(_batteryPin, INPUT);
    analogReadResolution(12);
  }

  void step() {
    updateBattery();
  }

  // ---- Calibration helpers ----
  // Raw (uncalibrated) interpreted voltage, averaged over n reads. Used by the
  // 12V calibration to compute the scale factor (12.0 / this).
  double avgVoltRaw(int n) {
    double s = 0.0;
    for (int i = 0; i < n; i++) {
      s += adcToVoltRaw(analogRead(_batteryPin));
      delay(3);
    }
    return (n > 0) ? s / n : 0.0;
  }

private:
  static constexpr int NUM_VOLT_SAMPLES = 5;

  UiState     &_s;
  JoystickCal &_cal;
  int          _batteryPin;

  double _voltages[NUM_VOLT_SAMPLES];
  int    _voltIndex;

  // Continuous ADC -> volts via the lookup curve (before voltScale is applied).
  static double adcToVoltRaw(int adc) {
    if (adc <= voltOutputs[0]) {
      return (voltOutputs[0] > 0) ? (double)adc / voltOutputs[0] : 0.0;  // 0..1V
    }
    for (int i = 1; i < 14; i++) {
      if (adc <= voltOutputs[i]) {
        double lo = voltOutputs[i - 1], hi = voltOutputs[i];
        return (double)i + (double)(adc - lo) / (hi - lo);               // i..i+1 V
      }
    }
    // Above the 14V point: extrapolate from the last segment.
    double lo = voltOutputs[12], hi = voltOutputs[13];
    return 14.0 + (double)(adc - hi) / (hi - lo);
  }

  void updateBattery() {
    int adc = analogRead(_batteryPin);
    _s.batteryRaw = adc;

    double v = adcToVoltRaw(adc) * _cal.voltScale;   // calibrated volts

    _voltages[_voltIndex % NUM_VOLT_SAMPLES] = v;
    _voltIndex++;

    double avg = 0.0;
    for (int i = 0; i < NUM_VOLT_SAMPLES; ++i) {
      avg += _voltages[i];
    }
    avg /= NUM_VOLT_SAMPLES;

    if (fabs(avg - _s.batteryVolts) > VOLTAGE_DISPLAY_HYSTERESIS) {
      _s.batteryVolts = (int)round(avg);
    }
  }
};

#endif
