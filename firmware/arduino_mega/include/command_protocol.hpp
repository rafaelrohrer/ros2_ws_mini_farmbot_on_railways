#ifndef MINI_FARMBOT_COMMAND_PROTOCOL_HPP
#define MINI_FARMBOT_COMMAND_PROTOCOL_HPP

#ifndef MINI_FARMBOT_PROTOCOL_VERSION
#define MINI_FARMBOT_PROTOCOL_VERSION 2
#endif

namespace mini_farmbot_protocol
{

constexpr long SERIAL_BAUD_RATE = 115200;
constexpr unsigned int MAX_LINE_LENGTH = 128;
// Abstand der Positionsmeldungen waehrend einer Bewegung (10 Hz). Eine STATE-Zeile hat ca. 25 Byte;
// bei 115200 Baud ist das weit unter der Kapazitaet und blockiert den Sendepuffer nicht.
constexpr unsigned long STATUS_INTERVAL_MS = 100;
// Bewusst hoch: Das weiche S-Kurven-Profil (Rampen) berechnet ROS. Die Firmware soll den
// Zwischenzielen nur folgen und das Profil nicht mit einer eigenen, langsamen Rampe verschleifen.
// Die Spitzenbeschleunigung des ROS-Profils betraegt ca. 1000 / 0.3 * 1.875 = 6250 Schritte/s^2.
constexpr float DEFAULT_ACCELERATION_STEPS_PER_SECOND_SQUARED = 20000.0F;
// Obergrenze fuer die Geschwindigkeit aus dem MOVE-Befehl. Der UNO muss jeden Schritt aller vier
// Motoren selbst erzeugen; hoehere Werte erreicht er nicht zuverlaessig. Bei 1600 Mikroschritten (X, Y)
// entsprechen 1500 Schritte/s knapp einer Motorumdrehung pro Sekunde, bei 400 (Z) knapp vier.
// Am Geraet pruefen.
constexpr float MAX_SPEED_STEPS_PER_SECOND = 1500.0F;

// ---------------------------------------------------------------- Endschalter / Kalibrierung
// Erwarteter Fahrweg zwischen den beiden Schaltern einer Achse, in Schritten
// (Schritte = Meter x steps_per_meter aus ros2_control.xacro).
//   Y: 0.27 m x 20371.8  = 5500
//   Z: 0.20 m x 50000    = 10000  (Z-Treiber auf 400 Schritte/Umdrehung)
// Den tatsaechlichen Fahrweg misst die Kalibrierung selbst (Meldung "SPAN <Achse> <Schritte>") und
// verwendet ihn als Grenze. Der Wert hier begrenzt nur die Suchfahrt (+ HOMING_SEARCH_MARGIN_PERCENT)
// und dient als Plausibilitaetspruefung (mindestens HOMING_MIN_SPAN_PERCENT davon).
constexpr long Y_SWITCH_DISTANCE_STEPS = 5500L;
constexpr long Z_SWITCH_DISTANCE_STEPS = 10000L;
// Fahrziele duerfen so weit (in Prozent des Schalterabstands) ueber einen Schalter hinaus zeigen,
// damit der Schalter auch bei leicht falschem Abstand sicher erreicht und erkannt wird.
constexpr long SWITCH_OVERTRAVEL_PERCENT = 10L;

// Kalibrierung: ganze Strecke mit konstanter Geschwindigkeit (ohne Rampe), zuerst zum Gegenschalter,
// dann zum Referenzschalter, dann langsames Freifahren. Nullpunkt = Stelle, an der der
// Referenzschalter gerade wieder freigibt.
// Dauer im unguenstigsten Fall (Start am Referenzschalter, 2 x ganze Strecke):
//   Z: 2 x 10000 / 250 = ca. 80 s, Y: 2 x 5500 / 600 = ca. 18 s -> ca. 100 s.
//   Deshalb startup_timeout_s = 240 in ros2_control.xacro.
constexpr float HOMING_SPEED_Y = 600.0F;          // ca. 3 cm/s
constexpr float HOMING_SPEED_Z = 250.0F;          // ca. 5 mm/s (bei 400 Schritten/Umdrehung)
constexpr float HOMING_RELEASE_SPEED = 200.0F;
constexpr long HOMING_SEARCH_MARGIN_PERCENT = 20L;  // max. Suchweg je Richtung = Schalterabstand + 20 %
constexpr long HOMING_MIN_SPAN_PERCENT = 50L;       // gemessener Fahrweg < 50 % -> Fehler
constexpr long HOMING_MAX_RELEASE_STEPS = 2000L;    // laenger "betaetigt" = Schalter klemmt/Kabelbruch

// Ein Schalterzustand gilt erst als geaendert, wenn er so lange stabil ist (Prellen, Stoerungen).
constexpr unsigned long LIMIT_DEBOUNCE_MS = 5;

}  // namespace mini_farmbot_protocol

#endif
