#include "sim.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

void sim_init(SimState *s) {
  memset(s, 0, sizeof(*s));
  drone_init(&s->drone);
  sensors_init(&s->sensors);
  surveillance_init(&s->ai);
  mission_init_patrol_tunis(&s->mission);
  s->home_lat = 36.8065;
  s->home_lon = 10.1815;
  s->t_lat = s->home_lat;
  s->t_lon = s->home_lon;
  s->t_alt = 40.0;
  s->running = 1;
  drone_arm(&s->drone);
  drone_set_mode(&s->drone, DRONE_TAKEOFF);
  mission_start(&s->mission);
}

void sim_step(SimState *s, double dt) {
  if (!s->running) return;
  s->tick++;

  Drone *drone = &s->drone;
  if (drone->mode == DRONE_TAKEOFF) {
    s->t_lat = s->home_lat;
    s->t_lon = s->home_lon;
    s->t_alt = 40.0;
    if (drone->alt_m >= 38.0) drone_set_mode(drone, DRONE_PATROL);
  } else if (drone->mode == DRONE_PATROL || drone->mode == DRONE_TRACKING) {
    if (!mission_current_target(&s->mission, &s->t_lat, &s->t_lon, &s->t_alt)) {
      drone_set_mode(drone, DRONE_RETURN);
    }
    if (drone->mode == DRONE_TRACKING) s->t_alt = 35.0;
  } else if (drone->mode == DRONE_RETURN || drone->mode == DRONE_EMERGENCY) {
    s->t_lat = s->home_lat;
    s->t_lon = s->home_lon;
    s->t_alt = (drone->mode == DRONE_EMERGENCY) ? 0.0 : 25.0;
    if (fabs(drone->lat - s->home_lat) < 0.00005 && fabs(drone->lon - s->home_lon) < 0.00005) {
      drone_set_mode(drone, DRONE_LANDING);
    }
  } else if (drone->mode == DRONE_LANDING) {
    s->t_lat = s->home_lat;
    s->t_lon = s->home_lon;
    s->t_alt = 0.0;
    if (drone->alt_m < 0.3) {
      drone_set_mode(drone, DRONE_LANDED);
      drone_disarm(drone);
      mission_stop(&s->mission);
      s->running = 0;
    }
  }

  drone_update_physics(drone, dt, s->t_lat, s->t_lon, s->t_alt);
  sensors_sample(&s->sensors, drone, s->tick);
  surveillance_analyze(&s->ai, s->tick, drone->heading_deg);

  if (s->ai.detections_count > 0) {
    mission_on_alert(&s->mission, drone, &s->ai.last);
  } else if (drone->mode == DRONE_TRACKING && (s->tick % 40 == 0)) {
    drone_set_mode(drone, DRONE_PATROL);
  }

  if (drone->mode == DRONE_PATROL || drone->mode == DRONE_TRACKING) {
    mission_advance_if_reached(&s->mission, drone, 25.0);
  }
  if (drone->battery_pct < 25.0 && drone->mode == DRONE_PATROL) {
    drone_set_mode(drone, DRONE_RETURN);
  }
}

int sim_to_json(const SimState *s, char *buf, int buflen) {
  const Drone *d = &s->drone;
  const SensorSuite *sens = &s->sensors;
  const SurveillanceAI *ai = &s->ai;
  const Mission *m = &s->mission;
  const char *wp = (m->active && m->current < m->count) ? m->waypoints[m->current].name : "-";

  return snprintf(buf, buflen,
    "{"
    "\"tick\":%u,"
    "\"running\":%s,"
    "\"mode\":\"%s\","
    "\"armed\":%s,"
    "\"lat\":%.6f,"
    "\"lon\":%.6f,"
    "\"alt\":%.2f,"
    "\"heading\":%.1f,"
    "\"speed\":%.2f,"
    "\"battery\":%.1f,"
    "\"batteryV\":%.2f,"
    "\"gpsSats\":%d,"
    "\"cameraOk\":%s,"
    "\"waypoint\":\"%s\","
    "\"wpIndex\":%d,"
    "\"wpCount\":%d,"
    "\"frame\":%d,"
    "\"totalAlerts\":%llu,"
    "\"alert\":{"
      "\"active\":%s,"
      "\"type\":\"%s\","
      "\"confidence\":%.2f,"
      "\"label\":\"%s\","
      "\"bearing\":%.1f,"
      "\"distance\":%.1f"
    "}"
    "}",
    s->tick,
    s->running ? "true" : "false",
    drone_mode_name(d->mode),
    d->armed ? "true" : "false",
    d->lat, d->lon, d->alt_m,
    d->heading_deg, d->speed_mps,
    sens->battery_pct, sens->battery_v,
    sens->gps_fix,
    sens->camera_ok ? "true" : "false",
    wp,
    m->active ? m->current + 1 : 0,
    m->count,
    ai->frame_id,
    (unsigned long long)ai->total_alerts,
    ai->detections_count > 0 ? "true" : "false",
    alert_name(ai->last.type),
    ai->last.confidence,
    ai->detections_count > 0 ? ai->last.label : "",
    ai->last.bearing_deg,
    ai->last.distance_m
  );
}
