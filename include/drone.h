#ifndef DRONE_H
#define DRONE_H

typedef enum {
  DRONE_IDLE = 0,
  DRONE_TAKEOFF,
  DRONE_PATROL,
  DRONE_TRACKING,
  DRONE_RETURN,
  DRONE_LANDING,
  DRONE_LANDED,
  DRONE_EMERGENCY
} DroneMode;

typedef struct {
  double lat;
  double lon;
  double alt_m;
  double speed_mps;
  double heading_deg;
  double battery_pct;
  DroneMode mode;
  int armed;
} Drone;

void drone_init(Drone *d);
void drone_arm(Drone *d);
void drone_disarm(Drone *d);
void drone_set_mode(Drone *d, DroneMode mode);
const char *drone_mode_name(DroneMode mode);
void drone_update_physics(Drone *d, double dt_s, double target_lat, double target_lon, double target_alt);

#endif
