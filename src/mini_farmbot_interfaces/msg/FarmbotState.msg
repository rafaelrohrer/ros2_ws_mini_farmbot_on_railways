# Zustand des Mini Farmbot fuer Bedienoberflaechen (z.B. die Webseite).

# joint_trajectory_controller ist aktiv, d.h. Fahrbefehle werden angenommen.
# Hinweis: Die Motoren bleiben auch bei false bestromt (ENA der DM542 ist nicht beschaltet).
bool enabled
# Es laeuft gerade ein move_to-Auftrag.
bool busy
# Aktuelle Position ab Startposition [m]
float64 x
float64 y
float64 z
# Letzte Statusmeldung
string message
