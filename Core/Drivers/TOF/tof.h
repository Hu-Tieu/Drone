#ifndef DRIVERS_SENSOR_TOF_H_
#define DRIVERS_SENSOR_TOF_H_

#include <stdint.h>
/* 50 ms = 20 Hz. 200 ms cu chi 5 Hz va moi mau la trung binh 200 ms -> estimator
 * do cao bi giat 5 Hz (thrust rang cua) va TOF cham khi drone len / xuong. */
#define TIMING_BUDGET           (50U)

extern long tof_last_distance_mm;
/* Bits 0-13 count ranging events; bit 14 marks ToF reinitialization; bit 15 is validity. */
extern volatile uint16_t tof_sample_sequence;
extern volatile uint8_t tof_enabled;

/* Khong co khung do nao ket thuc trong khoang nay -> coi nhu ToF treo
 * (DMA khong callback, mat ngat GPIO, ClearInterrupt loi...). = 6 khung. */
#define TOF_STALL_TIMEOUT_MS    (TIMING_BUDGET * 6U)
/* So lan watchdog phai khoi dong lai ToF (de xem qua debugger / telemetry). */
extern volatile uint16_t tof_recover_count;

int32_t TOF_Init(void);
int32_t TOF_Reinitialize(void);
/* Goi dinh ky (10 Hz) tu main loop. allow_full_reinit = 1 chi khi khong bay:
 * cho phep reset day du (chan CPU hang chuc ms) neu khoi dong lai nhe that bai.
 * Tra ve 1 neu vua khoi dong lai thanh cong. */
uint8_t TOF_Watchdog(uint32_t now_ms, uint8_t allow_full_reinit);
/* TOF_distance() tra ve: 1 = mau hop le, 0 = mau khong hop le / loi,
 * TOF_PENDING = DMA histogram vua khoi dong (pha 1), chua co mau moi. */
#define TOF_PENDING             (2U)
uint8_t TOF_distance(long *distance);

#endif /* DRIVERS_SENSOR_TOF_H_ */
