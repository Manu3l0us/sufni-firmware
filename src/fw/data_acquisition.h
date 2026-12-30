#ifndef DATA_ACQUISITION_H
#define DATA_ACQUISITION_H

#include <stdint.h>

#include "hardware_config.h"
#include "ssd1306.h"
#include "sst.h"
#include "state_views.h"

#if HAS_GPS
#include "../sensor/gps/gps_sensor.h"
#endif

#if HAS_GPS
void recording_on_gps_fix(const struct gps_telemetry *telemetry);
void recording_start_gps_timer(ssd1306_t *disp);
void recording_stop_gps_timer(void);
#endif

// Sensors that answered the last check. Doesn't access them, so it is safe while recording.
void recording_get_sensor_view(struct sensor_view_model *view);
void recording_reset_buffers(void);
void recording_start(ssd1306_t *disp);
// Call from the main loop while recording. Ends the recording if the card or the buffers failed.
void recording_service(void);
void recording_stop(void);

#endif // DATA_ACQUISITION_H
