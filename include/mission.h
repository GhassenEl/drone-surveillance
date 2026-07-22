#ifndef MISSION_H
#define MISSION_H

#include "drone.h"
#include "surveillance.h"

#define MISSION_MAX_WP 8

typedef struct {
  double lat;
  double lon;
  double alt_m;
  char name[32];
} Waypoint;

typedef struct {
  Waypoint waypoints[MISSION_MAX_WP];
  int count;
  int current;
  int loop;
  int active;
} Mission;

void mission_init_patrol_tunis(Mission *m);
void mission_start(Mission *m);
void mission_stop(Mission *m);
int mission_current_target(const Mission *m, double *lat, double *lon, double *alt);
void mission_advance_if_reached(Mission *m, const Drone *d, double radius_m);
void mission_on_alert(Mission *m, Drone *d, const Detection *det);

#endif
