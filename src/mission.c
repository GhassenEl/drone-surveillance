#include "mission.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static double dist_m(double lat1, double lon1, double lat2, double lon2) {
  double dlat = lat2 - lat1;
  double dlon = lon2 - lon1;
  return sqrt(dlat * dlat + dlon * dlon) * 111320.0;
}

void mission_init_patrol_tunis(Mission *m) {
  memset(m, 0, sizeof(*m));
  m->loop = 1;
  m->count = 4;

  m->waypoints[0] = (Waypoint){36.8065, 10.1815, 40.0, "Base Lac"};
  m->waypoints[1] = (Waypoint){36.8100, 10.1850, 45.0, "Nord périmètre"};
  m->waypoints[2] = (Waypoint){36.8080, 10.1900, 50.0, "Est entrepôt"};
  m->waypoints[3] = (Waypoint){36.8040, 10.1860, 45.0, "Sud clôture"};
}

void mission_start(Mission *m) {
  m->active = 1;
  m->current = 0;
}

void mission_stop(Mission *m) {
  m->active = 0;
}

int mission_current_target(const Mission *m, double *lat, double *lon, double *alt) {
  if (!m->active || m->count <= 0) return 0;
  const Waypoint *w = &m->waypoints[m->current];
  *lat = w->lat;
  *lon = w->lon;
  *alt = w->alt_m;
  return 1;
}

void mission_advance_if_reached(Mission *m, const Drone *d, double radius_m) {
  if (!m->active) return;
  const Waypoint *w = &m->waypoints[m->current];
  if (dist_m(d->lat, d->lon, w->lat, w->lon) < radius_m && fabs(d->alt_m - w->alt_m) < 3.0) {
    m->current++;
    if (m->current >= m->count) {
      if (m->loop) m->current = 0;
      else m->active = 0;
    }
  }
}

void mission_on_alert(Mission *m, Drone *d, const Detection *det) {
  (void)m;
  if (!det || det->type == ALERT_NONE) return;
  if (det->type == ALERT_INTRUSION || det->type == ALERT_PERSON) {
    drone_set_mode(d, DRONE_TRACKING);
  }
}
