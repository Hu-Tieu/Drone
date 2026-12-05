# 🛡️ 5_Supervisor: hệ thống lỗi, health và an toàn

Tài liệu này mô tả toàn bộ cách vận hành mục B (hệ thống lỗi firmware): driver báo lỗi ra sao, lỗi được
ghi và gửi về PC thế nào, drone tự kiểm tra trước khi ARM, và phản ứng khi đang bay.

## 1. Kiến trúc 3 tầng

Ý tưởng giống ArduPilot / PX4: **lỗi không trực tiếp gây phản ứng**. Phản ứng dựa trên **trạng thái hiện tại**
của từng chức năng.

```
 Driver / module                    Tầng 1: LỖI (log)                 Tầng 2: HEALTH              Tầng 3: CHÍNH SÁCH
 ───────────────                    ─────────────────                 ──────────────              ──────────────────
 HAL callback, I2C/SPI/UART  ──▶    Fault_Report(src, code, detail)   health.c (10 Hz)            arm_check.c   chặn ARM
 IMU / baro / ToF / GPS / RF        g_fault: bit latched + count      7 bit 1 = OK, tính từ        health.c      cảnh báo khi bay
 runtime_diag, rc_failsafe          + mã + detail + thời điểm         độ tươi của dữ liệu         fault_watchdog cắt motor (IMU treo)
                                    ──▶ telemetry P10, xóa bằng 'FC'                              rc_failsafe   tự hạ cánh
                                                                                                  altitude_hold về ga tay khi mất độ cao
```

- Tầng 1 chỉ để **ghi và báo**: bit latched tồn tại tới khi PC xóa bằng 'FC'.
- Tầng 2 dựa trên **dữ liệu còn mới hay không**. Ví dụ một NACK I2C lẻ không làm hỏng health; nếu nó làm mất mẫu
  thì timeout tuổi mẫu sẽ bắt.
- Tầng 3 đọc tầng 2 (và vài bit latched cần người xác nhận, vd IMU đã cắt motor, lỗi ADC).

## 2. Tầng 1: báo lỗi (`fault_report.c/h`)

### Mã trạng thái driver `DrvStatus_t`

`DRV_OK, DRV_ERR_BUS, DRV_ERR_TIMEOUT, DRV_ERR_BUSY, DRV_ERR_NACK, DRV_ERR_DATA, DRV_ERR_STALE, DRV_ERR_PARAM, DRV_ERR_NOT_INIT`

Các hàm driver IMU, ToF, GPS, RF, Battery trả `DrvStatus_t`. Lỗi được báo **bên trong** driver, nên nơi gọi
vẫn `(void)` mà không mất thông tin.

### API

| Hàm | Dùng để |
|---|---|
| `Fault_Report(src, code, detail)` | ghi lỗi: bật bit, `count++`, lưu mã, detail, `HAL_GetTick()`. Gọi được trong ngắt |
| `Fault_Hal(src, hal_status, detail)` | đổi `HAL_StatusTypeDef` → `DrvStatus_t`, báo nếu khác OK, trả mã |
| `Fault_Latched()` | mask 32 bit các nguồn đã từng lỗi |
| `Fault_Snapshot(src, &out)` | chép 1 mục an toàn với ngắt |
| `Fault_Clear(mask)` | xóa bit + count (lệnh 'FC') |

Biến `g_fault` (đọc được qua SWD, địa chỉ tra bằng `arm-none-eabi-nm Drone_Project.elf | grep " g_fault$"`):
`latched` U32, sau đó `FAULT_N` mục × 12 B `{count U16, last_code U8, pad, last_detail U32, last_ms U32}`; nguồn k ở offset `4 + 12k`.

### 22 nguồn lỗi `FaultSrc_t`

| # | Nguồn | Ai báo | Detail |
|---|---|---|---|
| 0 | I2C3 | callback lỗi HAL, `imu_mem_read/write` (BMX160 + BMP388) | HAL error code |
| 1 | FMPI2C1 | ToF ReadReg/WriteReg, callback lỗi | HAL error code |
| 2 | SPI1 | `spi()` nRF24; đọc lại thanh ghi sai sau init/reset | `FAULT_DET_RF_READBACK` (bit31) \| reg<<8 \| val |
| 3 | UART_GPS | khởi động RX/TX, `HAL_UART_Init` | HAL error code |
| 4 | ADC | `Battery_Read` (VDDA ngoài 3,0–3,6 V, Vbat > 14 V), không có mẫu > 200 ms | VDDA mV<<16 \| Vbat mV, hoặc tuổi ms |
| 5 | IMU_INIT | BMX160 ID/PMU sai, BMP388 chip ID / sleep sau init | BMP388: lần<<24 \| ERR<<16 \| STATUS<<8 \| PWR; PMU: 0x10000 \| addr<<8 \| pmu |
| 6 | IMU_START | khởi động đọc IT/DMA lỗi | |
| 7 | IMU_DROP | mất mẫu | 1 pending / 2 queue đầy |
| 8 | IMU_GAP | khoảng cách 2 mẫu gyro quá lớn | dt µs |
| 9 | IMU_STALL | không có mẫu ≥ 15 ms (fault_watchdog) | tuổi ms; bit31 `FAULT_DET_IMU_STALL_CUT` = đã cắt motor |
| 10 | BARO_STALE | seq baro đứng (`IMU_BaroStaleCheck`, 1 lần mỗi đợt) | |
| 11 | TOF_DMA | DMA ToF timeout | 1 TX DMA / 2 hist DMA |
| 12 | TOF_STALL | ToF watchdog | lần thử<<24 \| bước<<20 \| mã BSP |
| 13 | GPS_PROTO | checksum / quá cỡ / NAK / tràn RX | 1 ck / 2 oversize / 3 NAK (3<<16 \| class<<8 \| id) / 4 overflow |
| 14 | GPS_LINK | relink, init lỗi | `FAULT_DET_GPS_INIT` (bit31) \| init_result |
| 15 | RF_MAX_RT | nRF24 hết lần gửi lại (**bình thường khi trạm ESP32 tắt**) | |
| 16 | RF_TX_STUCK | TX nRF24 kẹt → reset FIFO | |
| 17 | RC_RESTART | UART RC không có frame 100 ms → restart (**bình thường khi tay điều khiển tắt**) | |
| 18 | LOOP_OVERRUN | task chạy > 1250 µs (1 chu kỳ gyro) | task<<24 \| µs |
| 19 | TOF_INIT | ToF init lỗi | mã BSP |
| 20 | RC_FAILSAFE | rc_failsafe bắt đầu / cắt motor | xem §6 |
| 21 | HEALTH | một chức năng mode đang cần bị hỏng khi đang ARM | mode<<16 \| bit vừa hỏng<<8 \| health lúc đó (xem §3) |

## 3. Tầng 2: health (`health.c/h`) — mới

Gọi `Health_Update()` ở task `lower` (10 Hz) **trước** `ArmCheck_Update()`.

### 7 bit health (1 = OK)

| Bit | Tên | OK khi |
|---|---|---|
| 0x01 | `HLT_IMU` | `IMU_MsSinceLastSample() < 15 ms` |
| 0x02 | `HLT_BARO` | seq baro đổi trong 300 ms gần nhất |
| 0x04 | `HLT_TOF` | altitude estimator nhận mẫu ToF hợp lệ trong 500 ms |
| 0x08 | `HLT_ALT` | `alt_est.valid` (có nguồn độ cao ToF hoặc baro) |
| 0x10 | `HLT_GPS` | `gps_nav.gps_ok` (fix, số vệ tinh, hAcc, sAcc, tuổi) |
| 0x20 | `HLT_RC` | RC failsafe không bật |
| 0x40 | `HLT_BATT` | không pin yếu (`BatteryMonitor_IsLow`) và bit lỗi ADC chưa bật |

### Cảnh báo theo mode

Mỗi mode cần một số chức năng. Đang ARM mà một bit cần thiết hỏng liên tục quá thời gian debounce
→ bật bit trong `Health_Warn()`, báo **1 lần** nguồn lỗi 21 HEALTH. Hết hỏng thì bit cảnh báo tắt ngay.

| Mode | Chức năng cần | Ghi chú |
|---|---|---|
| SAFETY / TEST / DEBUG | — | không cảnh báo (ARM check lo phần dưới đất) |
| IDLE | IMU, BARO, BATT | |
| FLIGHT | IMU, BARO, ALT, BATT | ALT chỉ khi đã rời đất (`GroundDetector`) |

Debounce: 300 ms, riêng BATT 2 s (pin sụt áp khi tăng ga). ToF, GPS và RC **không** cảnh báo qua đây:
ToF ra khỏi tầm khi bay cao là bình thường, GPS chưa có mode dùng, RC đã có rc_failsafe.

Cảnh báo **chỉ báo, không đổi hành vi bay**. Hành động thật nằm ở các module trong §5–§7.

## 4. Tầng 3a: điều kiện ARM (`arm_check.c/h`)

ARM cần **2 thứ**: gạt RC sang IDLE/FLIGHT **và** giấy phép 1 lần từ PC (lệnh 'AR'). Mask `arm_block` (U8) cập nhật 10 Hz:

| Bit | Tên | Bật khi | Tự hết? |
|---|---|---|---|
| 0x01 | NO_PERMIT | chưa có giấy phép 'AR' | khi PC gửi 'AR' hợp lệ |
| 0x02 | BARO_STALE | `HLT_BARO` = 0 | có |
| 0x04 | FAULT | IMU treo đã cắt motor, hoặc lỗi ADC latched (xem `fault_latched`) | **không**, xóa bằng 'FC' |
| 0x08 | NAV_GPS | EKF19 ở mode GPS (EG `gps`) mà chưa có fix (`HLT_GPS` = 0) | có, khi có fix hoặc chuyển `nogps` |
| 0x10 | IMU_RECENT | `HLT_IMU` = 0, hoặc IMU_DROP / LOOP_OVERRUN trong 5 s | có (sau 5 s) |
| 0x20 | VBAT_LOW | Vbat < 10,9 V (trễ 0,1 V) | có |
| 0x40 | SETUP | chưa gửi PID rate/angle | khi PC gửi PID |
| 0x80 | REARM | chưa gạt RC về SAFETY sau khi cắt / khởi động | khi gạt SAFETY |

- Lệnh **'AR'** (0x4152): drone ở SAFETY và không còn bit nào khác NO_PERMIT/REARM → ack **23**, cấp giấy phép; ngược lại ack **24**.
- Giấy phép bị tiêu khi vào IDLE/FLIGHT, và bị hủy nếu xuất hiện bit chặn. Mất PC khi đang bay không ảnh hưởng.
- `FlightMode_HandleRequest` chặn chuyển sang IDLE/FLIGHT khi `arm_block` còn bit khác REARM; FLIGHT còn cần accel offset hợp lệ.

## 5. Tầng 3b: IMU treo → cắt motor (`fault_watchdog.c`)

Chạy trong vòng chính (`app_main`), không phụ thuộc scheduler:

1. Không có mẫu ≥ 15 ms → IMU_STALL (STALE), thử `IMU_BusRecover()` mỗi 50 ms.
2. Recover thất bại, **hoặc** không có mẫu ≥ 100 ms → cắt motor, `FlightMode_ForceSafety`, báo IMU_STALL với bit31.
3. Suốt lúc IMU treo, watchdog tự gọi `NRF24_Send` mỗi 1 ms (task gyro không chạy nên không ai gửi). Chặn ARM tới khi PC xóa ('FC').
4. Recover không chặn vòng chính: 9 xung SCL bằng delay µs (~0,1 ms), SDA/SCL vẫn thấp (board mất nguồn) → trả BUS ngay, không gọi HAL; còn lại chỉ 1 lệnh đọc timeout 2 ms.

Đây là mức "terminate": không có IMU thì không giữ được thăng bằng.

**Dữ liệu đông cứng**: khi board cảm biến mất nguồn mà MCU vẫn chạy, BMX160 reset về suspend, vẫn ACK I2C nhưng trả toàn 0.
`imu.c` coi gyro+accel giống hệt nhau 40 lượt liên tiếp (100 ms, gyro ODR 800 Hz có nhiễu) là **không có mẫu mới** → tuổi mẫu tăng → IMU_STALL như trên.

**Tự khởi tạo lại (chỉ ở SAFETY)**, `IMU_RestartSensors(which)`:
- IMU không có mẫu ≥ 100 ms → khởi tạo lại BMX160 + BMP388 mỗi 1 s (IMU_INIT detail 0x20003).
  Trước khi init, đọc thử chip ID (timeout 2 ms); chip không trả lời thì bỏ qua init. Init đầy đủ (~200 ms chặn) chỉ chạy khi chip đã trả lời.
- Baro đứng > 1 s → chỉ BMP388, giãn 1 → 2 → 4 → 8 → 16 → 32 s (detail 0x20002); mỗi lần chặn bus ~30 ms → 1 IMU_STALL + 1 IMU_GAP.
- Kiểm 2026-12-03 (log `Visualize/TOOLS/logs/20261203_sensor_powerloss_swd.txt`): rút/cắm board 9DOF khi MCU chạy → IMU tự chạy lại ~1 s sau khi cắm.
  **BMP388 không hồi phục** (NACK) tới khi ngắt nguồn hẳn cả MCU. Schematic SEN0252 (`00_Theory/IMU/Schematic.pdf`): CSB kéo lên 3V3 qua 10 kΩ nên không khóa SPI được;
  nghi **cấp nguồn ngược**: R5/R6 10 kΩ kéo SDA_A/SCL_A lên VCC → MCU giữ I2C cao khi VCC board mất / cắm nóng → dòng qua LDO nuôi 3V3 lưng chừng → BMP388 không POR sạch.
  Chưa đo. Khắc phục chắc: cấp VCC board qua load switch do GPIO điều khiển để firmware ngắt nguồn cảm biến khi restart.

## 6. Tầng 3c: RC failsafe (`rc_failsafe.c/h`)

Receiver FS-i6X **giữ giá trị cuối** khi mất sóng, nên tay phải đặt Failsafe CH3 = −120 % (900 µs).
iBUS: chỉ lấy 12 bit thấp mỗi kênh (4 bit cao mang dữ liệu khác).

- **Phát hiện**: ga thô < 950 µs trong 10 frame liên tiếp, hoặc 250 ms không có frame.
- **Dưới đất** (ARM): cắt motor ngay.
- **Đang bay**: giữ thăng bằng (roll/pitch/yaw rate = 0), alt-hold hạ 0,3 m/s (kể cả ở IDLE). Nếu không có độ cao: ga = 0,9 × min(ga hiện tại, ga hover).
- **Kết thúc**: đứng yên gần đất 1 s (h < 0,15 m hoặc ga thấp, |v| < 0,1 m/s) → cắt motor; hoặc quá 60 s → cắt motor.
- **Thoát**: RC trở lại ≥ 980 µs × 10 frame. Nếu đang hạ cánh thì phải gạt SAFETY mới thoát.
- Báo nguồn 20: bắt đầu = mode<<8 \| nguồn (1 ga thấp, 2 không frame); cắt = 0x10000 đã hạ / 0x20000 quá 60 s / 0x40000 đang ở đất.
- P4 `ctrl_flags`: 0x02 failsafe, 0x04 nguồn không frame, 0x08 đang hạ.
- **Chưa bay thử.** Trim ga để 0 (trim âm có thể kéo ga < 950 µs → failsafe giả).

## 7. Phản ứng khác khi bay (module riêng, không đổi trong lần này)

| Sự kiện | Phản ứng |
|---|---|
| Mất độ cao ở FLIGHT (`alt_est.valid` = 0: ToF quá 500 ms **và** baro quá 200 ms) | alt-hold nhả, ga chuyển dần về ga tay trong 1 s. Cảnh báo HEALTH ALT |
| Baro đứng | altitude estimator bỏ baro sau 200 ms, dùng ToF nếu có |
| ToF lỗi | watchdog restart theo 4 bước, mỗi lượt `lower` 1 bước (STOP → LOAD → ARM → VERIFY); khi bay thử lại tối đa 5 lần (backoff 300 ms → 5 s); full reinit chỉ ở SAFETY |
| ADC lỗi / không có mẫu | giữ Vbat tốt cuối; ở SAFETY khởi động lại ADC mỗi 1 s. **Không tự hạ cánh** — PC báo, phi công hạ |
| Pin yếu khi bay | chỉ cảnh báo (HEALTH BATT sau 2 s) |
| GPS mất link | relink chỉ ở SAFETY |
| nRF24 TX kẹt | reset TX FIFO |
| Board cảm biến mất nguồn | xem §5: phát hiện đông cứng + tự khởi tạo lại ở SAFETY |
| BMP388 ngủ sau init | đọc lại ERR/STATUS/PWR_CTRL, sai → soft reset + cấu hình lại (≤ 3 lần) |

## 8. Telemetry và lệnh PC

| Kênh | Nội dung |
|---|---|
| **P10 FAULT** (id 10, 32 B) | `latched` U32, `arm_block` U8, 2 mục `{src, code, count, detail, last_ms}` xoay vòng qua các bit đang bật (src 0xFF = trống). LEGACY: slot 6 xen kẽ CONFIG (~25 Hz); BLOCKS: nhóm 10 |
| **P4 `ctrl_flags`** | 0x02/0x04/0x08 RC failsafe; **0x10** cảnh báo mất độ cao; **0x20** cảnh báo pin/ADC; **0x40** cảnh báo IMU/baro |
| STAT (BLOCKS) | `imu_gap` U16 |
| Lệnh **'FC'** (0x4643) | values[1..2] = mask lo/hi → xóa bit + count, mọi mode, ack 22 |
| Lệnh **'AR'** (0x4152) | xin giấy phép ARM, ack 23 / 24 |

PC (`Visualize/telemetry_protocol.py`): `decode_packet10`, `FAULT_NAMES`, `fault_detail_text`, `HEALTH_NAMES`,
`arm_block_text`, `build_fault_clear_command`, `build_arm_permit_command`.
- `FLIGHT/realtime_data.py`: dòng LOI, nút XOA LOI DRONE, dòng ARM, nút CHO PHEP ARM; ô mode hiện `FAILSAFE …` hoặc `CANH BAO …`.
- `DEBUG/debug_console.py`: card "Lỗi drone" (ẩn RC_RESTART / RF_MAX_RT mặc định), nút xóa, dòng ARM, imu_gap.

## 9. Quy trình dùng

1. Bật drone, mở realtime_data. Dòng ARM liệt kê lý do chặn (`arm_block_text`).
2. Gửi PID (bỏ SETUP), gạt RC về SAFETY (bỏ REARM). Nếu còn bit FAULT: xem lỗi, xử lý, bấm XOA LOI DRONE.
3. Bấm CHO PHEP ARM (ack 23), gạt RC sang IDLE/FLIGHT trong lúc giấy phép còn.
4. Khi bay: ô mode đỏ `CANH BAO …` → hạ cánh. Chi tiết lỗi xem dòng LOI (nguồn HEALTH cho biết chức năng nào mất).
5. Sau mỗi lần cắt motor: gạt SAFETY, xem lỗi, xóa, xin giấy phép lại.

## 10. Thêm một nguồn lỗi / health mới

1. Thêm `FAULT_xxx` **cuối** enum `FaultSrc_t` (trước `FAULT_N`, ≤ 32).
2. Gọi `Fault_Report` / `Fault_Hal` ở driver; nếu cần mã detail, thêm `FAULT_DET_*`.
3. PC: thêm tên cuối `FAULT_NAMES`, giải nghĩa trong `fault_detail_text`.
4. Cần phản ứng: thêm bit `HLT_*` trong `health.h`, đưa vào `HLT_WARN_*` của mode cần nó; hoặc thêm bit vào `arm_check`
   (`arm_block` U8 đã dùng hết 8 bit → gộp vào bit sẵn có hoặc đổi sang U16 cùng lúc với PC).

## 11. Còn mở

- Bay thử RC failsafe (bay thấp ~1 m, tắt tay).
- Khi có EKF19: thêm `HLT_EST` (NIS / reject_run), mode GPS-hold cần GPS + EST; mất GPS khi hold → về alt-hold.
- Health/cảnh báo: đã flash 31b1bca, đọc SWD ở SAFETY đúng (health 0x5F khi tay tắt, warn 0). Chưa kiểm cảnh báo khi ARM (IDLE trên bàn: rút baro / chờ ADC).
- Telemetry theo danh sách biến (plan C) sẽ thay P4/P10; `health` và `warn` nên thành biến riêng.

## 12. Lịch sử commit (nhánh `attitude-ekf`)

| Commit | Nội dung |
|---|---|
| d570656 | `fault_report`, gắn lỗi vào mọi driver, baro sleep fix, ToF timeout 10 ms |
| aa68867 | P10 FAULT + lệnh 'FC', PC card lỗi |
| a357a7f, 8dc4f81 | LOOP_OVERRUN, xoay vòng chi tiết lỗi, imu_gap U16, gom bộ đếm cũ |
| 300e350 | ToF backoff khi bay |
| d2e24ea, c97effc | iBUS mask 12 bit, `rc_failsafe` |
| b7cc154, c9012e8 | `arm_check` + giấy phép 'AR', ADC giữ giá trị cuối; sửa race tuổi mẫu IMU |
| 4179a78 | IMU / GPS / RF trả `DrvStatus_t` |
| dca2dc9 | ToF restart theo bước |
| 31b1bca | `health.c/h`, nguồn 21 HEALTH, cờ P4 0x10/0x20/0x40, README này |
| b8a292b | IMU đông cứng → IMU_STALL, `IMU_RestartSensors`, baro restart giãn dần |
