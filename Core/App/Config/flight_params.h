#ifndef APP_CONFIG_FLIGHT_PARAMS_H_
#define APP_CONFIG_FLIGHT_PARAMS_H_

#include "flight_types.h"

/* ============================================================
 *               Cat canh / ground state / tilt
 * ============================================================ */
#define PID_ENABLE_THRUST_RATIO     0.3f
#define LANDED_THRUST_RATIO         0.85f
#define AIRBORNE_CONFIRM_MS         300U
#define GROUND_RETURN_THRUST_RATIO  0.5f
#define TILT_COMP_MAX               1.22f
#define MAX_TILT_ANGLE_DEG          25.0f

typedef struct {
    float    pid_enable_ratio;
    float    landed_ratio;
    float    ground_return_ratio;
    uint16_t airborne_confirm_ms;
    float    tilt_comp_max;
    float    max_tilt_rad;
} FlightTuning_t;

const FlightTuning_t *Scheduler_GetFlightTuning(void);
uint8_t Scheduler_SetFlightTuning(const FlightTuning_t *tuning);
uint8_t Scheduler_FlightTuningReceived(void);

float FlightParams_HoverThrust(const ControlSystem_t *sys);

#endif
