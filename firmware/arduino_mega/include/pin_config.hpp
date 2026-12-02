#ifndef MINI_FARMBOT_PIN_CONFIG_HPP
#define MINI_FARMBOT_PIN_CONFIG_HPP

#include <Arduino.h>

// Verdrahtung Arduino UNO -> DM542 (je ein Treiber pro Motor).
// PUL+ = STEP, DIR+ = DIR; PUL- und DIR- aller Treiber an GND des Arduino. ENA ist nicht beschaltet
// (Treiber dauerhaft aktiv). Endschalter sind keine vorhanden.
// D0/D1 sind die USB-Verbindung zu ROS und duerfen nicht belegt werden.
namespace mini_farmbot_pins
{

// X-Achse: zwei Motoren, die sich wie eine Achse bewegen
constexpr uint8_t X1_STEP = 2;
constexpr uint8_t X1_DIRECTION = 3;
constexpr uint8_t X2_STEP = 4;
constexpr uint8_t X2_DIRECTION = 5;

constexpr uint8_t Y_STEP = 6;
constexpr uint8_t Y_DIRECTION = 7;

constexpr uint8_t Z_STEP = 8;
constexpr uint8_t Z_DIRECTION = 9;

// X2 ist spiegelverkehrt zu X1 montiert und muss fuer dieselbe Fahrtrichtung andersherum drehen.
// Fahren X1 und X2 beim ersten Test gegeneinander, diesen Wert umschalten.
constexpr bool X2_DIRECTION_INVERTED = true;

// Laenge des STEP-Pulses. Der DM542 verlangt laut Handbuch mindestens ca. 2 us; 5 us gibt Reserve.
constexpr unsigned int STEP_PULSE_WIDTH_US = 5;

}  // namespace mini_farmbot_pins

#endif
