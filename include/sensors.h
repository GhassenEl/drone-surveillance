#ifndef SENSORS_H
#define SENSORS_H

#include "drone.h"

typedef struct {
  double gps_lat;
  double gps_lon;
  double gps_alt;
  double gps_hdop;
  double imu_pitch;
  double imu_roll;
  double imu_yaw;
  double battery_v;
  double battery_pct;
  int camera_ok;
  int gps_fix;
} SensorSuite;

void sensors_init(SensorSuite *s);
void sensors_sample(SensorSuite *s, const Drone *d, unsigned tick);

#endif
