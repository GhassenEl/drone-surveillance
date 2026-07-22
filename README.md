# Drone intelligent — Surveillance (C)

Simulation en **langage C** d’un drone de surveillance avec IA embarquée, capteurs, mission de patrouille (Tunis) et **dashboard web**.

## Ouvrir l’application

```bash
cd drone-surveillance
gcc -Iinclude -O2 -std=c11 src/server.c src/drone.c src/sensors.c src/surveillance.c src/mission.c src/sim.c -o drone_web.exe -lm -lws2_32
drone_web.exe
```

Puis ouvre : **http://localhost:5055**

API JSON : `http://localhost:5055/api/status`

## Modules

| Fichier | Rôle |
|---------|------|
| `server.c` | Serveur HTTP localhost:8080 |
| `sim.c` | Boucle de simulation partagée |
| `drone.c` | Physique / modes de vol |
| `sensors.c` | GPS, IMU, batterie, caméra |
| `surveillance.c` | IA détection |
| `mission.c` | Waypoints patrouille |
| `main.c` | Version console (HUD terminal) |
| `www/index.html` | Interface web |

## Modes de vol

`IDLE` → `TAKEOFF` → `PATROL` → `TRACKING` → `RETURN` → `LANDING`

## Console seule

```bash
gcc -Iinclude -O2 -std=c11 src/main.c src/drone.c src/sensors.c src/surveillance.c src/mission.c src/sim.c -o drone_surveillance.exe -lm
drone_surveillance.exe
```
