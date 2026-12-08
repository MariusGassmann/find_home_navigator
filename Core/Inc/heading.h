#ifndef HEADING_H
#define HEADING_H
#include "imu.h"

typedef enum { HEADING_WAITING, HEADING_CALIBRATING, HEADING_TRACKING, HEADING_INVALID } heading_state_t;
typedef struct {
  heading_state_t state;
  uint32_t tick,start,count,squares[3];
  int32_t sum[3];
  float bias_raw[3],q[4],yaw_deg;
  bool timed,direction_valid,bias_valid;
} heading_t;

/* Clear orientation/timing while retaining the once-per-boot gyro bias. */
void heading_reference(heading_t *h);
void heading_update(heading_t *h, const imu_sample_t *s, uint32_t tick, const float accel_g[3]);
#endif
