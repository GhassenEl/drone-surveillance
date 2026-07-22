#ifndef SURVEILLANCE_H
#define SURVEILLANCE_H

typedef enum {
  ALERT_NONE = 0,
  ALERT_MOTION,
  ALERT_INTRUSION,
  ALERT_VEHICLE,
  ALERT_PERSON
} AlertType;

typedef struct {
  AlertType type;
  double confidence; /* 0..1 */
  double bearing_deg;
  double distance_m;
  char label[48];
} Detection;

typedef struct {
  int frame_id;
  int detections_count;
  Detection last;
  unsigned long long total_alerts;
} SurveillanceAI;

void surveillance_init(SurveillanceAI *ai);
/* Analyse « intelligente » simulée à partir des capteurs / tick */
void surveillance_analyze(SurveillanceAI *ai, unsigned tick, double heading_deg);
const char *alert_name(AlertType t);

#endif
