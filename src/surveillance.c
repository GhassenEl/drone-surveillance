#include "surveillance.h"
#include <stdio.h>
#include <string.h>
#include <math.h>

void surveillance_init(SurveillanceAI *ai) {
  memset(ai, 0, sizeof(*ai));
}

const char *alert_name(AlertType t) {
  switch (t) {
    case ALERT_NONE: return "aucun";
    case ALERT_MOTION: return "mouvement";
    case ALERT_INTRUSION: return "intrusion";
    case ALERT_VEHICLE: return "véhicule";
    case ALERT_PERSON: return "personne";
    default: return "?";
  }
}

/*
 * Moteur « intelligent » simulé :
 * - analyse périodique des frames
 * - score de confiance pseudo-IA
 * - classification heuristique selon le tick / cap
 */
void surveillance_analyze(SurveillanceAI *ai, unsigned tick, double heading_deg) {
  ai->frame_id++;
  ai->detections_count = 0;
  ai->last.type = ALERT_NONE;
  ai->last.confidence = 0;

  /* Une détection toutes les ~25 frames, avec variation */
  if (tick % 25 != 0 || tick < 40) return;

  unsigned pattern = (tick / 25) % 5;
  Detection d;
  memset(&d, 0, sizeof(d));
  d.bearing_deg = fmod(heading_deg + ((int)pattern - 2) * 15.0 + 360.0, 360.0);
  d.distance_m = 20.0 + (pattern * 12.0);
  d.confidence = 0.55 + (pattern * 0.08);

  switch (pattern) {
    case 0:
      d.type = ALERT_MOTION;
      snprintf(d.label, sizeof(d.label), "Mouvement zone sud");
      break;
    case 1:
      d.type = ALERT_PERSON;
      d.confidence = 0.82;
      snprintf(d.label, sizeof(d.label), "Personne détectée");
      break;
    case 2:
      d.type = ALERT_VEHICLE;
      d.confidence = 0.76;
      snprintf(d.label, sizeof(d.label), "Véhicule en approche");
      break;
    case 3:
      d.type = ALERT_INTRUSION;
      d.confidence = 0.91;
      snprintf(d.label, sizeof(d.label), "Intrusion périmètre");
      break;
    default:
      d.type = ALERT_MOTION;
      snprintf(d.label, sizeof(d.label), "Activité faible");
      break;
  }

  /* Seuil de confiance : l’IA ne remonte que si > 0.70 */
  if (d.confidence < 0.70) {
    ai->last.type = ALERT_NONE;
    return;
  }

  ai->last = d;
  ai->detections_count = 1;
  ai->total_alerts++;
}
