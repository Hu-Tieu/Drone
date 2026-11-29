#ifndef APP_1_ESTIMATION_ALTITUDE_ESTIMATOR_H_
#define APP_1_ESTIMATION_ALTITUDE_ESTIMATOR_H_

/* Uoc luong do cao h, van toc dung v: accel + ToF (chinh) + baro (du phong). */
#include "flight_types.h"

/* ============================================================
 *                  ALTITUDE ESTIMATOR / HOLD
 *   Truc z HUONG LEN (accel_world.z = gia toc len, da tru g).
 *   h = do cao so voi mat dat ben duoi (TOF), baro dung du phong.
 * ============================================================ */

/* ---- Uoc luong (complementary bac 3: h, v, bias accel) ---- */
/* Hang so thoi gian khi sua bang TOF. 2 s: v chu yeu tu accel (da dung trong 2 lan
 * TOF sai 23/11), TOF chi sua troi cham. 1 s cu -> TOF sai keo ca h lan v theo. */
#define ALT_EST_TAU_TOF_S        2.0f
#define ALT_EST_TAU_BARO_S       2.5f    /* sua bang baro (nhieu hon -> cham hon) */
#define ALT_EST_ACCEL_LIMIT      15.0f   /* [m/s^2] kep accel_world.z (va dap) */
#define ALT_EST_BIAS_MAX         1.0f    /* [m/s^2] kep bias accel z hoc duoc */

#define ALT_TOF_MIN_MM           20L     /* duoi nguong nay TOF khong tin duoc */
#define ALT_TOF_MAX_MM           3000L   /* VL53L3CX long range ~3 m (tuy mat san) */
#define ALT_TOF_MIN_COS          0.906f  /* chi dung TOF khi nghieng < ~25 deg */
#define ALT_TOF_TIMEOUT_MS       500U    /* khong co mau TOF tot -> chuyen baro */
/* Cong loc TOF: mau lech khoi h uoc luong qua (GATE + GROW * thoi gian tu mau tot
 * cuoi) bi loai (gai, do nham tuong/vat khac, TOF "dung" sai trong khi drone dang ha) */
#define ALT_TOF_GATE_M           0.15f
#define ALT_TOF_GATE_GROW_M_S    0.5f
/* Chap nhan muc TOF moi (doi dia hinh / estimator troi) chi khi cac mau bi loai lien
 * tiep di chuyen DUNG theo van toc uoc luong tu accel: |doc TOF - v| < TOL */
#define ALT_TOF_SLOPE_TOL_M_S    0.3f
#define ALT_TOF_JUMP_CONFIRM     3U      /* so cap mau nhat quan de chap nhan muc moi */
/* TOF bi loai lien tuc lau hon nguong nay ma cac mau van lien mach voi nhau
 * (buoc nhay giua 2 mau <= ALT_TOF_STEP_MAX_M) -> coi estimator da troi (vd accel
 * lech do rung) va neo lai theo TOF, v = 0. Tranh khoa TOF vinh vien (loi h = -32 m). */
#define ALT_TOF_REANCHOR_MS      600U
#define ALT_TOF_STEP_MAX_M       0.15f
/* Kiem tra hop ly: h duoi mat dat hoac |v| qua lon -> estimator hong, neo lai */
#define ALT_EST_H_MIN_M          (-0.5f)
#define ALT_EST_V_MAX_M_S        4.0f

#define ALT_BARO_READY_TICKS     200U    /* ~2 s o 100 Hz cho LPF baro on dinh */
#define ALT_BARO_OFFSET_ALPHA    0.01f   /* bam offset baro theo TOF (~1 s) */

typedef enum {
    ALT_SRC_NONE = 0U,
    ALT_SRC_TOF  = 1U,
    ALT_SRC_BARO = 2U,
} AltSource_t;

typedef struct {
    float h;                 /* [m]   do cao uoc luong */
    float v;                 /* [m/s] van toc dung (len +) */
    float accel_bias;        /* [m/s^2] bias accel_world.z */
    uint8_t initialized;
    uint8_t valid;           /* 1 = dung duoc cho vong giu do cao */
    uint8_t source;          /* AltSource_t dang sua estimator */

    uint16_t tof_last_seq;
    uint32_t tof_last_ms;    /* lan cuoi mau TOF duoc chap nhan */
    uint8_t  tof_reject_count;
    uint8_t  tof_rejected;   /* 1 = mau TOF cuoi bi loai (ngoai cong) */
    float    tof_rej_h;      /* [m] mau TOF bi loai truoc do */
    uint32_t tof_rej_ms;
    uint32_t tof_rej_start_ms; /* bat dau chuoi mau bi loai lien tiep */
    uint32_t tof_height_ms;  /* thoi diem mau TOF hop le cuoi (ke ca bi loai) */
    uint8_t  reanchor_count; /* so lan neo lai do estimator troi (mod 256) */
    float    tof_height;     /* [m] mau TOF cuoi (da bu nghieng) */
    /* Phan sua tu mau TOF duoc rai deu den mau sau (khong sua 1 cuc -> thrust
     * khong bi giat theo nhip TOF) */
    float    corr_err;       /* [m] sai so mau TOF cuoi */
    float    corr_left_s;    /* [s] thoi gian sua con lai */

    float    baro_height;    /* [m] do cao khi ap (so voi muc nuoc bien) */
    float    baro_offset;    /* h = baro_height + baro_offset */
    uint8_t  baro_offset_valid;
    uint16_t baro_ready_ticks;

    float reset_delta;       /* [m] buoc nhay dia hinh chua bao cho vong giu */
} AltitudeEstimator_t;

/* --- Altitude (goi o VELOCITY_LOOP_HZ, sau Convert_BodyToWorld) --- */
void AltEst_Reset(AltitudeEstimator_t *e);
void AltEst_Update(ControlSystem_t *sys);

#endif /* APP_1_ESTIMATION_ALTITUDE_ESTIMATOR_H_ */
