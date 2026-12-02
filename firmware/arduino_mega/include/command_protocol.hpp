#ifndef MINI_FARMBOT_COMMAND_PROTOCOL_HPP
#define MINI_FARMBOT_COMMAND_PROTOCOL_HPP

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
// Motoren selbst erzeugen; hoehere Werte erreicht er nicht zuverlaessig. Bei 1600 Mikroschritten
// entsprechen 1500 Schritte/s knapp einer Motorumdrehung pro Sekunde. Am Geraet pruefen.
constexpr float MAX_SPEED_STEPS_PER_SECOND = 1500.0F;

}  // namespace mini_farmbot_protocol

#endif
