// Firmware des Mini Farmbot fuer den Arduino UNO (Rev3 / Rev3 SMD)
// mit vier DM542-Schrittmotortreibern (X1, X2, Y, Z) und vier Endschaltern.
//
// Hochladen mit der Arduino IDE:
//   1. Diese Datei (arduino_uno.ino) in der Arduino IDE oeffnen. Die uebrigen Dateien
//      des Ordners erscheinen als Tabs.
//   2. Bibliothek installieren: Sketch -> Include Library -> Manage Libraries ...
//      -> "AccelStepper" (von Mike McCauley), Version 1.64 oder neuer.
//   3. Tools -> Board -> Arduino AVR Boards -> Arduino Uno
//      Tools -> Port -> Port des UNO waehlen (Windows z. B. COM9, Linux /dev/ttyACM0).
//   4. Upload (Pfeil nach rechts).
//   Vorher: Netzteil der Treiber aus, UNO nicht gleichzeitig am Raspberry Pi.
//   Nach dem Hochladen startet der UNO neu und beginnt sofort mit der Referenzfahrt.
//
// Serieller Monitor (Test ohne ROS): 115200 Baud, Zeilenende "Neue Zeile" (Newline),
// dann z. B. PING, STATUS oder LIMITS senden.
//
// Aufbau des Codes:
//   main.cpp              setup() und loop(): Protokoll, Referenzfahrt, Endschalter, Schritte
//   pin_config.hpp        Pinbelegung, Drehrichtungen, Endschalter-Logik
//   command_protocol.hpp  Konstanten fuer Protokoll, Geschwindigkeiten und Referenzfahrt
//
// Diese Datei bleibt absichtlich leer: Der Code steht in main.cpp, damit die Arduino IDE
// keine Funktionsprototypen erzeugen muss (main.cpp verwendet Namespaces und Strukturen).
