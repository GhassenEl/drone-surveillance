#include "drone.h"
#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static double deg2rad(double d) { return d * M_PI / 180.0; }
static double rad2deg(double r) { return r * 180.0 / M_PI; }

void drone_init(Drone *d) {
  memset(d, 0, sizeof(*d));
  d->lat = 36.8065; /* Tunis */
  d->lon = 10.1815;
  d->alt_m = 0.0;
  d->speed_mps = 0.0;
  d->heading_deg = 0.0;
  d->battery_pct = 100.0;
  d->mode = DRONE_IDLE;
  d->armed = 0;
}

void drone_arm(Drone *d) {
  if (d->battery_pct > 15.0) d->armed = 1;
}

void drone_disarm(Drone *d) {
  d->armed = 0;
  if (d->alt_m < 0.5) d->mode = DRONE_LANDED;
}

void drone_set_mode(Drone *d, DroneMode mode) {
  if (!d->armed && mode != DRONE_IDLE && mode != DRONE_LANDED) return;
  d->mode = mode;
}

const char *drone_mode_name(DroneMode mode) {
  switch (mode) {
    case DRONE_IDLE: return "IDLE";
    case DRONE_TAKEOFF: return "TAKEOFF";
    case DRONE_PATROL: return "PATROL";
    case DRONE_TRACKING: return "TRACKING";
    case DRONE_RETURN: return "RETURN";
    case DRONE_LANDING: return "LANDING";
    case DRONE_LANDED: return "LANDED";
    case DRONE_EMERGENCY: return "EMERGENCY";
    default: return "?";
  }
}

/* Déplacement simplifié vers une cible GPS */
void drone_update_physics(Drone *d, double dt_s, double target_lat, double target_lon, double target_alt) {
  double dlat = target_lat - d->lat;
  double dlon = target_lon - d->lon;
  double dist_m = sqrt(dlat * dlat + dlon * dlon) * 111320.0; /* approx */

  if (d->mode == DRONE_EMERGENCY) {
    target_alt = 0.0;
  }

  double max_speed = (d->mode == DRONE_TRACKING) ? 12.0 : 8.0;
  if (d->battery_pct < 20.0) max_speed *= 0.6;

  if (dist_m > 1.0) {
    d->heading_deg = rad2deg(atan2(dlon, dlat));
    if (d->heading_deg < 0) d->heading_deg += 360.0;
    d->speed_mps = max_speed;
    double step = (d->speed_mps * dt_s) / 111320.0;
    double len = sqrt(dlat * dlat + dlon * dlon);
    if (len > 1e-12) {
      d->lat += (dlat / len) * step;
      d->lon += (dlon / len) * step;
    }
  } else {
    d->speed_mps = 0.0;
  }

  double alt_err = target_alt - d->alt_m;
  double climb = fmin(3.0, fmax(-3.0, alt_err));
  d->alt_m += climb * dt_s;
  if (d->alt_m < 0) d->alt_m = 0;

  /* Consommation batterie */
  double drain = 0.015 * dt_s;
  drain += 0.004 * fabs(d->speed_mps) * dt_s;
  drain += 0.006 * fabs(climb) * dt_s;
  d->battery_pct -= drain;
  if (d->battery_pct < 0) d->battery_pct = 0;
  if (d->battery_pct < 10.0 && d->mode != DRONE_LANDING && d->mode != DRONE_LANDED) {
    d->mode = DRONE_EMERGENCY;
  }
}
