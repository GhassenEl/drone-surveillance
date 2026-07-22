#include "sensors.h"
#include <math.h>
#include <stdlib.h>

void sensors_init(SensorSuite *s) {
  s->gps_lat = 0;
  s->gps_lon = 0;
  s->gps_alt = 0;
  s->gps_hdop = 1.0;
  s->imu_pitch = 0;
  s->imu_roll = 0;
  s->imu_yaw = 0;
  s->battery_v = 16.8;
  s->battery_pct = 100;
  s->camera_ok = 1;
  s->gps_fix = 12;
}

void sensors_sample(SensorSuite *s, const Drone *d, unsigned tick) {
  /* Bruit GPS léger */
  double nlat = ((tick * 37u) % 7) * 0.000001 - 0.000003;
  double nlon = ((tick * 53u) % 7) * 0.000001 - 0.000003;
  s->gps_lat = d->lat + nlat;
  s->gps_lon = d->lon + nlon;
  s->gps_alt = d->alt_m + (((tick * 11u) % 5) * 0.05);
  s->gps_hdop = 0.8 + ((tick % 10) * 0.02);
  s->gps_fix = 10 + (int)(tick % 4);

  s->imu_yaw = d->heading_deg;
  s->imu_pitch = sin(tick * 0.07) * 2.5;
  s->imu_roll = cos(tick * 0.05) * 2.0;

  s->battery_pct = d->battery_pct;
  s->battery_v = 12.0 + (d->battery_pct / 100.0) * 4.8;
  s->camera_ok = (d->battery_pct > 5.0) ? 1 : 0;
}
