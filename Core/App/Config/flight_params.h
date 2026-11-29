#ifndef APP_CONFIG_FLIGHT_PARAMS_H_
#define APP_CONFIG_FLIGHT_PARAMS_H_

/* Tham so cat canh / tiep dat / bu nghieng chinh online tu PC. */
#include "flight_types.h"

/* ---------------- Cat canh / ground state / tilt ----------------
 * Gia tri MAC DINH luc khoi dong. Chinh online tu PC (realtime_data.py, goi
 * RX_RESET_SENSORS_ID + RX_FLIGHT_TUNING_MAGIC) -> FlightTuning_t. */
/* Bat PID khi thrust_sp >= ratio * m * g. Thap hon de vong goc giu drone
 * thang ngay tu luc motor moi quay (truoc la 0.5). */
#define PID_ENABLE_THRUST_RATIO     0.3f
/* Duoi nguong nay coi nhu drone con cham dat -> khoa thanh phan I
 * (chan ti dat chan chuyen dong -> I tich luy sai, nhac len bi giat). */
#define LANDED_THRUST_RATIO         0.85f
/* Phai vuot LANDED_THRUST_RATIO lien tuc bay lau moi coi la da cat canh */
#define AIRBORNE_CONFIRM_MS         300U
/* Da bay: chi coi la cham dat lai khi thrust < nguong nay (tre/hysteresis),
 * de ha do cao (thrust < hover) khong xoa I giua khong trung */
#define GROUND_RETURN_THRUST_RATIO  0.5f
/* Bu luc day khi nghieng: T = thrust_sp / (cos(roll) cos(pitch)), toi da
 * TILT_COMP_MAX lan (1/cos(35 deg) ~ 1.22) de khong vot khi drone lat */
#define TILT_COMP_MAX               1.22f
/* Goc nghieng toi da khi gat het can roll/pitch (truoc la 45 deg) */
#define MAX_TILT_ANGLE_DEG          25.0f

/* Tham so cat canh / bu nghieng, chinh online tu PC. Giu qua reset sensor,
 * ve gia tri mac dinh (FLIGHT defaults o tren) khi tat nguon. */
typedef struct {
    float    pid_enable_ratio;      /* * m*g */
    float    landed_ratio;          /* * m*g */
    float    ground_return_ratio;   /* * m*g */
    uint16_t airborne_confirm_ms;
    float    tilt_comp_max;         /* >= 1, 1 = tat bu nghieng */
    float    max_tilt_rad;          /* goc nghieng khi gat het can */
} FlightTuning_t;

const FlightTuning_t *Scheduler_GetFlightTuning(void);
/* Kep vao khoang an toan roi ap dung. Tra ve 1 neu hop le. */
uint8_t Scheduler_SetFlightTuning(const FlightTuning_t *tuning);
/* 1 = da nhan tham so tu PC tu luc khoi dong */
uint8_t Scheduler_FlightTuningReceived(void);

/* Luc day hover = m * g_est [N] (g do luc boot, mac dinh GRAVITY) */
float FlightParams_HoverThrust(const ControlSystem_t *sys);

#endif /* APP_CONFIG_FLIGHT_PARAMS_H_ */
