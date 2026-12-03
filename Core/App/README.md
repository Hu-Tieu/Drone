# 🚁 Core/App: phần mềm điều khiển bay

> [!NOTE]
> Code được chia theo **đường đi của tín hiệu** trong vòng điều khiển (kiểu GNC:
> Guidance – Navigation – Control). Thư mục đánh số **1→6** theo thứ tự tín hiệu đi qua.
> `Config` và `Lib` không nằm trên đường tín hiệu nên không đánh số.

```
 Drivers (IMU, baro, ToF, GPS, receiver)
               │ dữ liệu thô (DroneSensor_t)
               ▼
 ┌────────────────────────────┐
 │ 1_Estimation               │
 │ drone đang thế nào?        │
 └─────────────┬──────────────┘
               │ trạng thái (DroneState_t):
               │ góc, rate, độ cao, v
               ▼
 ┌────────────────────────────┐      ┌──────────────────────┐
 │ 3_Control                  │  ◀── │ 2_Guidance           │
 │ cần lực/mômen bao nhiêu?   │      │ drone cần đi đâu?    │
 └─────────────┬──────────────┘      │ (tay cầm, chế độ)    │
               │ thrust + Torque_t   └──────────────────────┘
               ▼
 ┌────────────────────────────┐
 │ 4_Actuation                │
 │ chia ra 4 motor            │
 └─────────────┬──────────────┘
               ▼
       Drivers/PWM ──▶ ESC

 Xuyên suốt:
   5_Supervisor   an toàn, chế độ, cắt motor
   6_Runtime      lịch chạy, chẩn đoán
   Config         tham số
   Lib            toán dùng chung
```

## 📁 Thư mục

| Thư mục | Trả lời câu hỏi | File |
|---|---|---|
| 🔵 `1_Estimation/` | Drone đang thế nào? | `sensor_prefilter` (bù nhiệt + LPF), `sensor_calibration` (bias gyro, trim), `attitude_estimator` (complementary filter), `altitude_estimator` (accel + ToF + baro), `gps_navigation` |
| 🟢 `2_Guidance/` | Drone cần đi đâu? | `setpoint_generator` (tay cầm → góc / rate yaw / lực đẩy) |
| 🟠 `3_Control/` | Cần lực và mômen bao nhiêu? | `angle_controller` (vòng ngoài), `rate_controller` (vòng trong), `altitude_hold`, `command_compose` (torque PID + feedforward, thrust bù nghiêng) |
| 🔴 `4_Actuation/` | Chia ra 4 motor thế nào? | `motor_mixer` (quad X, KF online), `motor_output` (mô hình nghịch motor, PWM) |
| 🛡️ `5_Supervisor/` | Khi nào phải dừng? | `flight_mode` (chế độ), `fault_report` (lỗi), `health` (sức khỏe), `arm_check` (điều kiện ARM), `rc_failsafe`, `ground_detector`, `battery_monitor`, `fault_watchdog` (IMU treo → cắt motor). Chi tiết: [5_Supervisor/README.md](5_Supervisor/README.md) |
| ⏱️ `6_Runtime/` | Khi nào chạy cái gì? | `scheduler` (tick TIM6, cờ, callback ngắt), `task_table` (bảng tác vụ + pipeline mỗi mẫu IMU), `runtime_diag`, `timebase` |
| ⚙️ `Config/` | Tham số | `vehicle_params.h` (vật lý drone), `filter_params` (bộ lọc, chỉnh từ PC), `flight_params` (cất cánh, chỉnh từ PC) |
| 🧮 `Lib/` | Toán dùng chung | `math_utils.h`, `lowpass_filter`, `pid` |

### 📄 Ở thư mục gốc

- 🔗 `flight_types.h`: kiểu dữ liệu "bus tín hiệu" giữa các khâu (`DroneSensor_t`, `DroneState_t`, setpoint, `Torque_t`, `MotorCommand_t`, `ControlSignals_t`).
- 🧩 `flight_system.h/.c`: struct tổng `ControlSystem_t` và `FlightSystem_Init`. Include `flight_system.h` là có toàn bộ API của App.

## ⏱️ Tần số các vòng (xem `6_Runtime/scheduler.h`)

> [!TIP]
> Tất cả chạy theo **mỗi mẫu gyro** trong `task_table.c → gyro_process_sample`
> (mẫu bị trễ trong hàng đợi IMU vẫn được xử lý đúng thứ tự, dt đo bằng timestamp mẫu).

| Vòng | Tần số | Khâu |
|---|---|---|
| Gyro LPF + CF predict | **800 Hz** | 🔵 1_Estimation |
| Rate loop → mixer → ESC | **400 Hz** | 🟠 3_Control → 🔴 4_Actuation |
| Accel LPF + CF correct | **200 Hz** | 🔵 1_Estimation |
| Angle loop | **200 Hz** | 🟠 3_Control |
| Độ cao (ước lượng + giữ) | **100 Hz** | 🔵 1_Estimation, 🟠 3_Control |
| Baro | **50 Hz** | 🔵 1_Estimation |
| Mag (yaw) | **25 Hz** | 🔵 1_Estimation |
| Lower loop (link, watchdog ToF, GPS) | **10 Hz** | ⏱️ 6_Runtime |

## 📏 Quy tắc phụ thuộc

> [!IMPORTANT]
> - `Lib` không include module nào của App.
> - Mỗi module chỉ dùng kiểu trong `flight_types.h` và header của module nó cần. Riêng file `.c` cần `ControlSystem_t` đầy đủ thì include `flight_system.h`.
> - Tham số chỉnh từ PC chỉ đọc qua accessor (`FilterParams_Get()`, `FlightParams_Get()`) và chỉ ghi qua hàm `Set*` có kẹp giới hạn.
> - Đầu mỗi file `.c` có khối mô tả **Vai trò / Tần số / Vào / Ra / Gọi bởi**.
