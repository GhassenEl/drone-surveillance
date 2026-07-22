#ifndef SIM_H
#define SIM_H

#include "drone.h"
#include "sensors.h"
#include "surveillance.h"
#include "mission.h"

typedef struct {
  Drone drone;
  SensorSuite sensors;
  SurveillanceAI ai;
  Mission mission;
  unsigned tick;
  double home_lat;
  double home_lon;
  double t_lat, t_lon, t_alt;
  int running;
} SimState;

void sim_init(SimState *s);
void sim_step(SimState *s, double dt);
int sim_to_json(const SimState *s, char *buf, int buflen);

#endif
