#include "drone.h"
#include "sensors.h"
#include "surveillance.h"
#include "mission.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#ifdef _WIN32
#include <windows.h>
static void sleep_ms(unsigned ms) { Sleep(ms); }
#else
#include <unistd.h>
static void sleep_ms(unsigned ms) { usleep(ms * 1000); }
#endif

static void clear_screen(void) {
#ifdef _WIN32
  system("cls");
#else
  printf("\033[2J\033[H");
#endif
}

static void print_hud(const Drone *d, const SensorSuite *s, const SurveillanceAI *ai,
                      const Mission *m, unsigned tick) {
  clear_screen();
  printf("╔══════════════════════════════════════════════════════╗\n");
  printf("║   DRONE INTELLIGENT — SURVEILLANCE (C)               ║\n");
  printf("╚══════════════════════════════════════════════════════╝\n\n");

  printf("Mode      : %-12s   Armé : %s\n", drone_mode_name(d->mode), d->armed ? "OUI" : "NON");
  printf("Position  : %.5f, %.5f   Alt : %.1f m\n", d->lat, d->lon, d->alt_m);
  printf("Cap/Vitesse: %.0f° / %.1f m/s\n", d->heading_deg, d->speed_mps);
  printf("Batterie  : %.1f%% (%.1f V)\n", s->battery_pct, s->battery_v);
  printf("GPS       : %d sats  HDOP %.2f  caméra %s\n",
         s->gps_fix, s->gps_hdop, s->camera_ok ? "OK" : "HS");

  if (m->active && m->current < m->count) {
    printf("Mission   : WP %d/%d — %s\n", m->current + 1, m->count,
           m->waypoints[m->current].name);
  } else {
    printf("Mission   : inactive\n");
  }

  printf("\n── IA Surveillance ─────────────────────────\n");
  printf("Frame #%d | Alertes totales : %llu\n", ai->frame_id,
         (unsigned long long)ai->total_alerts);

  if (ai->detections_count > 0) {
    printf("⚠  ALERTE [%s] confiance %.0f%%\n",
           alert_name(ai->last.type), ai->last.confidence * 100.0);
    printf("   %s | azimut %.0f° | distance %.0f m\n",
           ai->last.label, ai->last.bearing_deg, ai->last.distance_m);
  } else {
    printf("Zone calme — aucune menace au-dessus du seuil.\n");
  }

  printf("\nTick %u | [Q] quit  (auto-simulation)\n", tick);
}

int main(void) {
  Drone drone;
  SensorSuite sensors;
  SurveillanceAI ai;
  Mission mission;

  drone_init(&drone);
  sensors_init(&sensors);
  surveillance_init(&ai);
  mission_init_patrol_tunis(&mission);

  printf("Démarrage mission de surveillance intelligente...\n");
  sleep_ms(800);

  drone_arm(&drone);
  drone_set_mode(&drone, DRONE_TAKEOFF);
  mission_start(&mission);

  const double home_lat = 36.8065;
  const double home_lon = 10.1815;
  const double dt = 0.5;
  unsigned tick = 0;
  const unsigned max_ticks = 180; /* ~90 s de sim */

  double t_lat = home_lat, t_lon = home_lon, t_alt = 40.0;

  while (tick < max_ticks) {
    tick++;

    if (drone.mode == DRONE_TAKEOFF) {
      t_lat = home_lat;
      t_lon = home_lon;
      t_alt = 40.0;
      if (drone.alt_m >= 38.0) drone_set_mode(&drone, DRONE_PATROL);
    } else if (drone.mode == DRONE_PATROL || drone.mode == DRONE_TRACKING) {
      if (!mission_current_target(&mission, &t_lat, &t_lon, &t_alt)) {
        drone_set_mode(&drone, DRONE_RETURN);
      }
      if (drone.mode == DRONE_TRACKING) {
        /* léger offset vers la détection */
        t_alt = 35.0;
      }
    } else if (drone.mode == DRONE_RETURN || drone.mode == DRONE_EMERGENCY) {
      t_lat = home_lat;
      t_lon = home_lon;
      t_alt = (drone.mode == DRONE_EMERGENCY) ? 0.0 : 25.0;
      if (fabs(drone.lat - home_lat) < 0.00005 && fabs(drone.lon - home_lon) < 0.00005) {
        drone_set_mode(&drone, DRONE_LANDING);
      }
    } else if (drone.mode == DRONE_LANDING) {
      t_lat = home_lat;
      t_lon = home_lon;
      t_alt = 0.0;
      if (drone.alt_m < 0.3) {
        drone_set_mode(&drone, DRONE_LANDED);
        drone_disarm(&drone);
        mission_stop(&mission);
      }
    }

    drone_update_physics(&drone, dt, t_lat, t_lon, t_alt);
    sensors_sample(&sensors, &drone, tick);
    surveillance_analyze(&ai, tick, drone.heading_deg);

    if (ai.detections_count > 0) {
      mission_on_alert(&mission, &drone, &ai.last);
    } else if (drone.mode == DRONE_TRACKING && (tick % 40 == 0)) {
      drone_set_mode(&drone, DRONE_PATROL);
    }

    if (drone.mode == DRONE_PATROL || drone.mode == DRONE_TRACKING) {
      mission_advance_if_reached(&mission, &drone, 25.0);
    }

    /* Retour auto si batterie faible */
    if (drone.battery_pct < 25.0 && drone.mode == DRONE_PATROL) {
      drone_set_mode(&drone, DRONE_RETURN);
    }

    print_hud(&drone, &sensors, &ai, &mission, tick);
    sleep_ms(200);

    if (drone.mode == DRONE_LANDED && tick > 50) break;
  }

  printf("\nMission terminée. Alertes IA : %llu\n",
         (unsigned long long)ai.total_alerts);
  return 0;
}
