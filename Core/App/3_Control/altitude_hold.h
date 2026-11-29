#ifndef APP_3_CONTROL_ALTITUDE_HOLD_H_
#define APP_3_CONTROL_ALTITUDE_HOLD_H_

/* Giu do cao: do cao -> van toc -> gia toc -> luc day. */
#include "flight_types.h"
#include "Lib/pid.h"

/* ---- Vong giu do cao (chi trong SYSTEM_MODE_FLIGHT, khi da bay) ---- */
#define ALT_POS_KP               1.0f    /* [1/s]     sai so do cao -> vz_sp */
#define ALT_VEL_KP               3.0f    /* [1/s]     sai so vz -> gia toc */
#define ALT_VEL_KI               1.0f    /* [1/s^2]   bu sai lech luc day hover */
#define ALT_VEL_KD               0.0f
#define ALT_VZ_MAX               0.6f    /* [m/s]     gioi han toc do len/xuong */
#define ALT_ACC_MAX              3.0f    /* [m/s^2]   gioi han gia toc lenh */
#define ALT_CLIMB_RATE_MAX       0.5f    /* [m/s]     can ga het len */
#define ALT_DESCEND_RATE_MAX     0.4f    /* [m/s]     can ga het xuong */
#define ALT_STICK_CENTER         0.5f    /* (mac dinh) can ga giua = giu do cao */
/* Luc vao giu do cao, vi tri can ga hien tai duoc chot lam "giua" (kep trong
 * khoang nay) -> can de yen o muc hover ga tay thi giu, +-DEADBAND quanh do */
#define ALT_STICK_CENTER_MIN     0.35f
#define ALT_STICK_CENTER_MAX     0.65f
#define ALT_STICK_DEADBAND       0.1f    /* +-0.1 quanh giua = giu do cao */
#define ALT_STICK_CUT            0.08f   /* keo ga sat day -> thoat giu do cao */
#define ALT_SP_LEASH_M           0.5f    /* setpoint khong cach h qua 0.5 m */
#define ALT_THRUST_MIN_RATIO     0.6f    /* * m*g (> GROUND_RETURN_THRUST_RATIO) */
#define ALT_THRUST_MAX_RATIO     1.6f    /* * m*g */
/* Chi BAT giu do cao khi h >= nguong nay: o FLIGHT co the cat canh bang ga tay,
 * qua nguong thi tu giu (khong giu sat dat trong vung ground effect) */
#define ALT_ENGAGE_MIN_H_M       0.35f
/* Luc vao giu do cao: chuyen muot tu luc day ga tay sang luc day vong do cao */
#define ALT_ENGAGE_BLEND_S       0.5f
/* Luc vao giu do cao drone van dang len/xuong: dat setpoint truoc mat theo van toc
 * (h + v * LEAD, kep +-LEAD_MAX) de ham lai thay vi vot lo roi keo nguoc */
#define ALT_ENGAGE_LEAD_S        0.5f
#define ALT_ENGAGE_LEAD_MAX_M    0.3f
/* Thoat giu do cao khi dang bay (gat ve IDLE, mat uoc luong do cao): chuyen muot
 * ve ga tay trong ALT_RELEASE_S thay vi nhay ngay (can ga 0.6 = 1.5 m*g -> vot len).
 * Keo ga sat day (< ALT_STICK_CUT) van cat ngay. */
#define ALT_RELEASE_S            1.0f

/* PID theo truc (hien chi dung truc z cho giu do cao) */
typedef struct {
    PID_t vx;
    PID_t vy;
    PID_t vz;
} VelocityController_t;

typedef struct {
    PID_t x;
    PID_t y;
    PID_t z;
} PositionController_t;

typedef struct {
    uint8_t engaged;
    float   hover_thrust;    /* [N] luc day hover = m*g (KF da hieu chinh) */
    float   thrust_engage;   /* [N] luc day ga tay luc vao giu do cao */
    float   blend;           /* 0..1: tron thrust_engage -> lenh vong do cao */
    uint8_t releasing;       /* 1 = dang chuyen muot ve ga tay */
    float   release_t;       /* [s] da chuyen duoc bao lau */
    float   thrust_release;  /* [N] luc day luc bat dau thoat */
    float   stick_center;    /* can ga "giua" chot luc vao giu do cao */
} AltHold_t;

/* allow = 1: duoc phep giu do cao (FLIGHT, da bay, PID bat). Khi dang giu,
 * ghi de signals.thrust_sp; khi thoat tra thrust_sp ve thrust_manual. */
/* allow   : duoc phep giu do cao (FLIGHT, da bay, PID chay)
 * airborne: dang bay o IDLE/FLIGHT voi PID chay -> thoat giu do cao thi chuyen muot */
void AltHold_Update(ControlSystem_t *sys, uint8_t allow, uint8_t airborne);

#endif /* APP_3_CONTROL_ALTITUDE_HOLD_H_ */
