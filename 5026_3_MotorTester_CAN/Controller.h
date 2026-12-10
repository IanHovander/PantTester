#ifndef CONTROLLER_H
#define CONTROLLER_H

#include <Arduino.h>
#include "uiState.h"
#include "Joystick.h"
#include "BatterySensor.h"
#include "MotorController.h"

class Controller {
public:
  Controller(UiState &state,
             Joystick &joystick,
             BatterySensor &battery,
             MotorController &motor1,
             MotorController &motor2,
             MotorController &motor3)
    : _s(state),
      _joystick(joystick),
      _battery(battery),
      _m1(motor1),
      _m2(motor2),
      _m3(motor3)
  {}

  void begin() {
    _joystick.begin();
    _battery.begin();
    _m1.begin();
    _m2.begin();
    _m3.begin();
  }

  void step() {
    _joystick.step();
    _battery.step();

    // Apply outputs for all motors
    applyMotor(0, _m1);
    applyMotor(1, _m2);
    applyMotor(2, _m3);
  }

private:
  UiState &_s;
  Joystick &_joystick;
  BatterySensor &_battery;
  MotorController &_m1;
  MotorController &_m2;
  MotorController &_m3;

  void applyMotor(size_t i, MotorController &m) {
    const MotorMode mode = _s.modes[i];
    const bool brakeOn = (mode == MODE_BRAKE);

    if (_s.motorActive) {
      // Run held: command percent unless OFF
      if (mode == MODE_OFF) {
        m.apply(0.0, 1, false); // neutral
      } else {
        m.apply(_s.percents[i], _s.directions[i], brakeOn);
      }
    } else {
      // Not running: always neutral center, but honor coast/brake feel
      m.apply(0.0, 1, brakeOn);
    }
  }
};

#endif
