#ifndef MINI_FARMBOT_PIN_CONFIG_HPP
#define MINI_FARMBOT_PIN_CONFIG_HPP

#include <Arduino.h>

// Verdrahtung Arduino UNO -> DM542 (je ein Treiber pro Motor).
// PUL+ = STEP, DIR+ = DIR; PUL- und DIR- aller Treiber an GND des Arduino. ENA ist nicht beschaltet
// (Treiber dauerhaft aktiv). D0/D1 sind die USB-Verbindung zu ROS und duerfen nicht belegt werden.
namespace mini_farmbot_pins
{

// X-Achse: zwei Motoren, die sich wie eine Achse bewegen (kein Endschalter, Raeder)
constexpr uint8_t X1_STEP = 6;
constexpr uint8_t X1_DIRECTION = 7;
constexpr uint8_t X2_STEP = 2;
constexpr uint8_t X2_DIRECTION = 3;

constexpr uint8_t Y_STEP = 8;
constexpr uint8_t Y_DIRECTION = 9;

constexpr uint8_t Z_STEP = 4;
constexpr uint8_t Z_DIRECTION = 5;

// Endschalter (Oeffner / NC) mit externen Widerstaenden; die Pins sind reine Eingaenge (INPUT),
// der interne Pull-up ist aus. LIMIT_ACTIVE_HIGH legt fest, welcher Pegel "ausgeloest" bedeutet:
//   externer Pull-up nach 5 V, COM -> GND:   Ruhe LOW, betaetigt/Kabelbruch HIGH -> true
//   externer Pull-down nach GND, COM -> 5 V: Ruhe HIGH, betaetigt/Kabelbruch LOW -> false
// In beiden Faellen gilt ein Kabelbruch als ausgeloest (fehlersicher).
// Alle vier liegen auf Analog-Pins, die hier als Digitaleingaenge dienen.
// A4 ist beim UNO zugleich I2C-SDA; solange kein I2C-Geraet angeschlossen ist, ist das unkritisch.
constexpr uint8_t Y_LEFT_LIMIT = A0;    // Referenz: Nullpunkt Y (Kalibrierung faehrt nach links)
constexpr uint8_t Y_RIGHT_LIMIT = A3;   // Sicherheit: Gegenseite Y
// Z: Am Geraet ermittelt (21.12.2026): Der physisch obere Schalter haengt an A1, der untere an A4.
constexpr uint8_t Z_TOP_LIMIT = A1;     // Referenz: Nullpunkt Z (Kalibrierung endet oben)
constexpr uint8_t Z_BOTTOM_LIMIT = A4;  // Sicherheit: Gegenseite Z
constexpr bool LIMIT_ACTIVE_HIGH = true;

// Drehrichtung: Positive Schritte muessen der positiven Achse im Robotermodell (URDF) entsprechen,
// damit Simulation und Hardware gleich fahren. Y: positiv = nach rechts, Z: positiv = nach oben.
// Faehrt eine Achse beim ersten Test falsch herum, hier umschalten.
constexpr bool X2_DIRECTION_INVERTED = true;  // X2 ist spiegelverkehrt zu X1 montiert
constexpr bool Y_DIRECTION_INVERTED = false;
constexpr bool Z_DIRECTION_INVERTED = true;   // am Geraet: positive Schritte fuhren nach unten

// Laenge des STEP-Pulses. Der DM542 verlangt laut Handbuch mindestens ca. 2 us; 5 us gibt Reserve.
constexpr unsigned int STEP_PULSE_WIDTH_US = 5;

}  // namespace mini_farmbot_pins

#endif
