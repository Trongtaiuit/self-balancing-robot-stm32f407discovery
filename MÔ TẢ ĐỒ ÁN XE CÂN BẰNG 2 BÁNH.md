# XE CÂN BẰNG 2 BÁNH (SELF-BALANCING ROBOT) — STM32F407 DISCOVERY

| | |
|---|---|
| **Đồ án môn** | Thiết kế hệ thống nhúng |
| **Trường** | Đại học Công nghệ Thông tin – ĐHQG TP.HCM |
| **GVHD** | Trần Ngọc Đức |

**Nhóm thực hiện:**

| Họ tên | MSSV |
|---|---|
| Võ Thái Duy | 23520398 |
| Đỗ Trọng Tài | 23521369 |
| Nguyễn Trường Kiệt | 23520814 |
| Thạch Nguyễn Vũ Duy | 23520387 |

---

## Mục lục

1. [Giới thiệu đề tài](#1-giới-thiệu-đề-tài)
2. [Nguyên lý hoạt động](#2-nguyên-lý-hoạt-động)
3. [Phần cứng sử dụng](#3-phần-cứng-sử-dụng)
4. [Sơ đồ khối hệ thống](#4-sơ-đồ-khối-hệ-thống)
5. [Sơ đồ kết nối chân](#5-sơ-đồ-kết-nối-chân)
6. [Cấu hình clock và ngoại vi](#6-cấu-hình-clock-và-ngoại-vi)
7. [Xử lý cảm biến MPU6050](#7-xử-lý-cảm-biến-mpu6050)
8. [Bộ điều khiển PID tầng (Cascade PID)](#8-bộ-điều-khiển-pid-tầng-cascade-pid)
9. [Cơ chế giữ vị trí (Position Hold)](#9-cơ-chế-giữ-vị-trí-position-hold)
10. [Điều khiển động cơ](#10-điều-khiển-động-cơ)
11. [Luồng thực thi chương trình](#11-luồng-thực-thi-chương-trình)
12. [Cơ chế an toàn](#12-cơ-chế-an-toàn)
13. [Bảng thông số điều khiển chính](#13-bảng-thông-số-điều-khiển-chính)
14. [Cấu trúc source code và vai trò từng file](#14-cấu-trúc-source-code-và-vai-trò-từng-file)
15. [Công cụ phát triển](#15-công-cụ-phát-triển)
16. [Hạn chế hiện tại & hướng phát triển](#16-hạn-chế-hiện-tại--hướng-phát-triển)

---

## 1. GIỚI THIỆU ĐỀ TÀI

Đây là mô hình **xe hai bánh tự cân bằng** dựa trên nguyên lý **con lắc ngược** (inverted pendulum). Xe sử dụng:

- Cảm biến **MPU6050** để đo góc nghiêng, kết hợp **bộ lọc bù (Complementary Filter)** để có góc nghiêng ổn định;
- Thuật toán **PID tầng (cascade PID)** để tính toán tín hiệu điều khiển động cơ, giữ cho khung xe luôn thẳng đứng;
- Cơ chế **giữ vị trí (position hold)** để hạn chế xe trôi dạt theo thời gian.

Vi điều khiển trung tâm là board **STM32F407 Discovery**, giao tiếp với cảm biến qua **I2C**, điều khiển hai động cơ DC có encoder thông qua mạch cầu H **L298N**.

---

## 2. NGUYÊN LÝ HOẠT ĐỘNG

**Nguyên lý con lắc ngược:** khi khung xe nghiêng về phía trước, hệ thống điều khiển bánh xe di chuyển về phía trước để đưa trọng tâm trở lại vị trí cân bằng; ngược lại, nếu nghiêng về phía sau thì bánh xe lùi lại. Mục tiêu là **luôn giữ bánh xe nằm ngay bên dưới trọng tâm của khung xe**.

Việc điều khiển được thực hiện bằng bộ điều khiển **PID** gồm ba thành phần:

| Khâu | Vai trò |
|---|---|
| **P** (tỉ lệ) | Phản ứng theo độ lớn của góc nghiêng hiện tại |
| **I** (tích phân) | Triệt tiêu sai số tồn tại lâu dài do lệch tâm hoặc ma sát |
| **D** (vi phân) | Giảm dao động bằng cách phản ứng theo tốc độ thay đổi góc nghiêng |

---

## 3. PHẦN CỨNG SỬ DỤNG

| Thành phần | Mô tả | Lý do chọn |
|---|---|---|
| Vi điều khiển | Board STM32F407VG Discovery (ARM Cortex-M4, FPU) | Đủ timer cho PWM + 2 encoder + tick điều khiển; có FPU tính PID nhanh |
| Cảm biến góc nghiêng | Module GY-521 (chip MPU6050) — IMU 6 trục: gia tốc kế 3 trục + con quay hồi chuyển 3 trục, giao tiếp I2C tối đa 400kHz | Phổ biến, đủ chính xác cho bài toán cân bằng |
| Động cơ | GA25 — DC giảm tốc, **encoder tích hợp** | Độ ổn định cao, phù hợp khối lượng mô hình |
| Driver động cơ | Mạch cầu H L298N | Điều khiển được 2 động cơ DC, chịu dòng đủ cho GA25 |
| Nguồn | Adapter 12V–5A + mạch hạ áp Buck converter + LDO | Tạo ra các mức **12V / 5V / 3.3V** cho từng khối |

---

## 4. SƠ ĐỒ KHỐI HỆ THỐNG

Hệ thống gồm **bốn khối chính**, tất cả được cấp nguồn bởi khối nguồn dùng chung:

```
                         ┌──────────────────────┐
                         │      KHỐI NGUỒN      │
                         │ Adapter 12V-5A       │
                         │ Buck 12V→5V, LDO→3.3V│
                         └──┬───────┬───────┬───┘
                       12V  │    5V │  3.3V │
                            ▼       ▼       ▼
┌──────────────┐  I2C  ┌───────────────────┐  PWM + DIR   ┌──────────────┐
│ KHỐI CẢM BIẾN│ ────► │ KHỐI XỬ LÝ TRUNG  │ ──────────►  │ KHỐI ĐIỀU    │
│   MPU6050    │       │ TÂM: STM32F407    │              │ KHIỂN ĐỘNG CƠ│──► 2 động cơ
│ (góc nghiêng)│       │(PID, control loop)│ ◄──────────  │   L298N      │    GA25
└──────────────┘       └───────────────────┘   encoder    └──────────────┘
```

- **Khối nguồn**: cấp 12VDC cho khối điều khiển động cơ, 5VDC cho vi điều khiển, 3.3VDC cho cảm biến — thông qua adapter 12V–5A, mạch Buck 12V→5V và LDO 5V→3.3V.
- **Khối cảm biến góc nghiêng**: MPU6050 đọc dữ liệu gia tốc và vận tốc góc, gửi về khối xử lý trung tâm qua chuẩn I2C.
- **Khối xử lý trung tâm**: STM32F407 Discovery nhận tín hiệu từ cảm biến và encoder, tính toán PID theo chương trình đã nạp, xuất tín hiệu điều khiển ra khối động cơ.
- **Khối điều khiển động cơ**: L298N nhận PWM + tín hiệu chiều quay, cấp điện cho hai động cơ DC GA25 (có encoder tích hợp) — tạo thành khối ngõ ra giúp xe di chuyển và giữ thăng bằng.

---

## 5. SƠ ĐỒ KẾT NỐI CHÂN

| Chức năng | Chân STM32 | Ngoại vi | Nối đến |
|---|---|---|---|
| Chiều quay động cơ | PA4, PA5, PA6, PA7 | GPIO Output | IN1–IN4 của L298N |
| PWM tốc độ động cơ | PA8, PA9 | TIM1_CH1, TIM1_CH2 | ENA, ENB của L298N |
| I2C cảm biến | PB6 (SCL), PB7 (SDA) | I2C1 | MPU6050 |
| Encoder động cơ 1 | PA15, PB3 | TIM2_CH1, TIM2_CH2 (Encoder Mode) | Encoder GA25 #1 |
| Encoder động cơ 2 | PC6, PC7 | TIM3_CH1, TIM3_CH2 (Encoder Mode) | Encoder GA25 #2 |
| UART gỡ lỗi | PA2 (TX), PA3 (RX) | USART2, baud 115200 | USB-UART / PC |
| Tick vòng điều khiển | — (nội bộ) | TIM4, ngắt định kỳ 10ms (100Hz) | — |

---

## 6. CẤU HÌNH CLOCK VÀ NGOẠI VI

### 6.1. Clock hệ thống

Dùng thạch anh ngoài **HSE** kết hợp **PLL** với các hệ số `PLLM = 8`, `PLLN = 336`, `PLLP = /2` → xung nhịp hệ thống **168MHz** (mức tối đa của dòng STM32F407).

### 6.2. Bảng cấu hình timer

| Timer | Chế độ | Prescaler | Period | Kết quả |
|---|---|---|---|---|
| TIM1 | PWM (CH1, CH2) | 167 | 999 | PWM ~1kHz; giá trị compare 0–1000 ↔ duty 0–100% |
| TIM2 | Encoder Mode | — | 65535 | Đếm xung encoder động cơ 1 (2 kênh) |
| TIM3 | Encoder Mode | — | 65535 | Đếm xung encoder động cơ 2 (2 kênh) |
| TIM4 | Base timer + ngắt | 419 | 999 | Ngắt định kỳ **10ms → tần số điều khiển 100Hz**, khớp hằng số `CONTROL_FREQ_HZ` và `DT = 0.01s` trong `balance_robot.h` |

> ⚠️ **Ghi chú cần kiểm tra lại:** với clock hệ thống 168MHz, clock cấp cho timer nhóm APB1 (TIM4) thường là 84MHz. Khi đó prescaler 419 + period 999 cho chu kỳ ngắt = (419+1)×(999+1)/84MHz = **5ms (200Hz)**, không phải 10ms. Để đúng 10ms cần prescaler **839** (hoặc 8399 với period 99). Nhóm nên đối chiếu lại file `.ioc`/code thực tế và sửa bảng này hoặc sửa cấu hình cho khớp với `DT = 0.01s` — nếu chu kỳ ngắt thực là 5ms mà PID vẫn tính với `dt = 0.01s`, các hệ số I/D sẽ bị lệch gấp đôi so với thiết kế.

---

## 7. XỬ LÝ CẢM BIẾN MPU6050

### 7.1. Cấu hình cảm biến

| Thông số | Giá trị | Lý do |
|---|---|---|
| Dải đo con quay hồi chuyển | ±250°/s | Độ nhạy cao nhất, phù hợp góc nghiêng nhỏ của xe |
| Dải đo gia tốc kế | ±2g | Xe cân bằng ít khi có gia tốc lớn |
| Bộ lọc thông thấp nội (DLPF) | ~42–44Hz | Giảm nhiễu rung động mà không gây trễ tín hiệu quá nhiều |
| Tần số lấy mẫu | 100Hz | Đồng bộ với vòng lặp điều khiển |

### 7.2. Đọc và xử lý dữ liệu

- `MPU6050_ReadRawData()`: đọc liên tục **14 byte** bắt đầu từ thanh ghi `ACCEL_XOUT_H`, ghép từng cặp byte cao/thấp thành giá trị 16-bit cho: 3 trục gia tốc, nhiệt độ, 3 trục vận tốc góc.
- `MPU6050_ProcessData()`:
  - Tính góc nghiêng từ gia tốc kế: `atan2(accY, accZ)`.
  - Quy đổi vận tốc góc thô sang độ/giây: chia cho độ nhạy **131 LSB/(°/s)** (ứng với dải ±250°/s).

### 7.3. Bộ lọc bù (Complementary Filter)

Hai nguồn đo góc có điểm mạnh/yếu bù trừ nhau:

| Nguồn | Ưu điểm | Nhược điểm |
|---|---|---|
| Gia tốc kế | Không trôi theo thời gian | Nhiễu mạnh khi có rung động tức thời |
| Con quay hồi chuyển | Mượt, phản ứng nhanh | Trôi dần do tích lũy sai số |

Bộ lọc bù kết hợp cả hai bằng công thức trọng số:

```
góc = α × (góc_cũ + vận_tốc_góc × dt) + (1 − α) × góc_từ_gia_tốc_kế
```

với **α = 0.98** — tin tưởng con quay hồi chuyển phần lớn để có phản ứng nhanh, đồng thời dùng gia tốc kế hiệu chỉnh dần sai số trôi.

Ngoài ra, khi khởi động hệ thống có bước **hiệu chuẩn offset con quay hồi chuyển** (gyro calibration) để loại bỏ sai số tĩnh.

---

## 8. BỘ ĐIỀU KHIỂN PID TẦNG (CASCADE PID)

Hệ thống dùng **hai vòng PID lồng nhau**:

```
                        góc đo (từ bộ lọc bù)         tốc độ thực (từ encoder)
                              │                              │
setpoint góc ──►(+/-)──► [PID GÓC] ──► target_speed ──►(+/-)──► [PID TỐC ĐỘ] ──► PWM ──► động cơ
(0° + hiệu chỉnh                        (vòng ngoài            (vòng trong
 position hold)                          chạy chậm hơn)         phản ứng nhanh)
```

- **Vòng ngoài — PID góc (`pid_angle`)**: nhận sai số giữa góc đặt (mặc định 0° = thẳng đứng) và góc nghiêng đo được → tính ra **tốc độ mục tiêu** `target_speed` cho bánh xe.
- **Vòng trong — PID tốc độ (`pid_speed`)**: nhận sai số giữa tốc độ mục tiêu và tốc độ thực đo từ encoder → tính ra **giá trị PWM** cuối cùng cấp cho động cơ.

**Hệ số điều khiển:**

| Bộ PID | Kp | Ki | Kd |
|---|---|---|---|
| PID góc (vòng ngoài) | 23 | 90 | 5 |
| PID tốc độ (vòng trong) | 2 | 0.05 | 0 (không dùng) |

- Thành phần tích phân được giới hạn trong khoảng **±500** để chống hiện tượng **windup** (tích lũy sai số quá lớn gây mất kiểm soát khi động cơ bão hòa).
- **Điểm đáng chú ý:** thành phần vi phân trong `PID_Compute` **không** tính theo đạo hàm của sai số góc như công thức PID cổ điển, mà lấy trực tiếp vận tốc góc tức thời từ con quay hồi chuyển: `d_term = -Kd × gyro_rate`. Cách này (derivative-on-measurement) giảm nhiễu đáng kể vì tín hiệu gyro vốn đã mượt, tránh hiện tượng đạo hàm khuếch đại nhiễu khi tính vi phân từ sai số rời rạc.

---

## 9. CƠ CHẾ GIỮ VỊ TRÍ (POSITION HOLD)

Ngoài việc giữ thăng bằng, hệ thống có thêm một vòng điều chỉnh nhỏ để hạn chế xe **trôi dạt** theo thời gian:

1. **Vị trí hiện tại** được tích lũy từ tốc độ trung bình của hai encoder nhân với chu kỳ điều khiển.
2. **Sai lệch vị trí** (vị trí ban đầu − vị trí hiện tại) nhân với hệ số rất nhỏ `Kp_position = 0.03` → tạo ra góc điều chỉnh `angle_adjustment`.
3. Góc điều chỉnh được **giới hạn tối đa ±2°**, rồi **cộng vào setpoint** của PID góc.

Nhờ vậy, nếu xe trôi dần về một hướng, hệ thống sẽ tự nghiêng nhẹ về hướng ngược lại để kéo xe quay về vị trí ban đầu — mà không ảnh hưởng lớn đến khả năng giữ thăng bằng chính.

---

## 10. ĐIỀU KHIỂN ĐỘNG CƠ

- `Motor_SetPWM(left, right)`:
  1. Giới hạn hai giá trị PWM trong khoảng **±1000**.
  2. Thiết lập chiều quay qua các chân IN1–IN4: giá trị **dương** = quay tiến, **âm** = quay lùi, **0** = dừng.
  3. Ghi **giá trị tuyệt đối** của PWM vào thanh ghi compare của TIM1 để tạo độ rộng xung tương ứng.
- `Motor_Stop()`: dừng khẩn cấp — đưa tất cả chân điều khiển chiều về mức thấp và đặt duty cycle PWM về 0.

---

## 11. LUỒNG THỰC THI CHƯƠNG TRÌNH

### 11.1. Khởi động (trong `main()`)

1. Cấu hình clock hệ thống; khởi tạo toàn bộ ngoại vi: GPIO, I2C1, TIM1–TIM4, USART2.
2. Bật PWM cho TIM1; bật chế độ đếm encoder cho TIM2, TIM3.
3. Khởi tạo cảm biến MPU6050 — nếu thất bại → gọi `Error_Handler()`.
4. Khởi tạo trạng thái robot bằng `Balance_Init()`.
5. **Chờ 1 giây** để người dùng đặt xe vào tư thế thẳng đứng; đọc góc ban đầu từ gia tốc kế làm giá trị khởi tạo cho bộ lọc bù.
6. Bật TIM4 ở chế độ ngắt → kích hoạt vòng lặp điều khiển định kỳ 10ms.

### 11.2. Vòng lặp điều khiển

Trong `while(1)`, chương trình chỉ **chờ cờ** `control_loop_flag` được bật bởi ngắt TIM4 (trong `HAL_TIM_PeriodElapsedCallback`) rồi mới gọi `ControlLoop_Update()`. Cách này đảm bảo vòng điều khiển chạy **đúng nhịp 100Hz**, không phụ thuộc tốc độ thực thi của vòng `while`.

Mỗi chu kỳ `ControlLoop_Update()` thực hiện tuần tự:

```
1. Đọc dữ liệu thô MPU6050
2. Xử lý → góc nghiêng đã lọc (complementary filter)
3. Kiểm tra an toàn: |góc| > 45° → dừng động cơ + reset PID, kết thúc chu kỳ
4. Nếu động cơ chưa bật và |góc| < 5° → tự động kích hoạt động cơ, ghi nhận vị trí xuất phát
5. Đọc encoder → tính tốc độ + vị trí hiện tại
6. Tính điều chỉnh giữ vị trí (position hold) → cộng vào setpoint góc
7. PID góc  → tốc độ mục tiêu (target_speed)
8. PID tốc độ → giá trị PWM
9. Cấp PWM cho cả hai động cơ
```

---

## 12. CƠ CHẾ AN TOÀN

| Cơ chế | Ngưỡng | Hành vi |
|---|---|---|
| Giới hạn góc nghiêng tối đa | `MAX_TILT_ANGLE = 45°` | Vượt quá → **dừng động cơ ngay** + reset toàn bộ trạng thái tích phân của cả hai bộ PID (tránh vọt lố khi xe được dựng lại) |
| Kích hoạt động cơ có điều kiện | góc < 5° | Động cơ chỉ tự bật khi xe đã gần thẳng đứng — tránh bật đột ngột khi xe đang nghiêng nhiều |
| Chống windup tích phân | `INTEGRAL_LIMIT = 500` | Giới hạn cứng thành phần tích phân của PID |

---

## 13. BẢNG THÔNG SỐ ĐIỀU KHIỂN CHÍNH

| Thông số | Giá trị | Ý nghĩa |
|---|---|---|
| `DT` | 0.01s | Chu kỳ lấy mẫu, tương ứng 100Hz |
| `COMP_FILTER_ALPHA` | 0.98 | Trọng số bộ lọc bù, ưu tiên con quay hồi chuyển |
| `KP_ANGLE / KI_ANGLE / KD_ANGLE` | 23 / 90 / 5 | Hệ số PID vòng ngoài (góc nghiêng) |
| `KP_SPEED / KI_SPEED` | 2 / 0.05 | Hệ số PID vòng trong (tốc độ bánh xe) |
| `KP_POSITION` | 0.03 | Hệ số điều chỉnh giữ vị trí |
| `MAX_ANGLE_ADJUST` | 2° | Giới hạn góc điều chỉnh vị trí |
| `MAX_TILT_ANGLE` | 45° | Ngưỡng an toàn — vượt quá sẽ dừng động cơ |
| `INTEGRAL_LIMIT` | 500 | Giới hạn chống windup của thành phần tích phân |
| `PWM_MAX / PWM_PERIOD` | 1000 / 1000 | Giới hạn và chu kỳ đếm của xung PWM |
| `ENCODER_PPR` | 280 | Số xung encoder trên một vòng quay |
| `WHEEL_CIRCUMFERENCE` | 0.2m | Chu vi bánh xe — quy đổi vận tốc thực |

---

## 14. CẤU TRÚC SOURCE CODE VÀ VAI TRÒ TỪNG FILE

### 14.1. File do nhóm viết

| File | Vai trò |
|---|---|
| `main.c` | Hàm `main`, cấu hình clock hệ thống, khởi tạo toàn bộ ngoại vi (GPIO, I2C1, TIM1–TIM4, USART2); chứa `Balance_Init()` (khởi tạo trạng thái robot) và `ControlLoop_Update()` (vòng điều khiển chính chạy mỗi 10ms) |
| `balance_robot.h` | Header trung tâm: định nghĩa toàn bộ chân cứng, thanh ghi và hằng số MPU6050, thông số điều khiển (hệ số PID, tần số lấy mẫu, giới hạn an toàn) và các cấu trúc dữ liệu dùng chung: `MPU6050_RawData_t`, `IMU_Data_t`, `PID_Controller_t`, `Encoder_Data_t`, `Robot_State_t` |
| `mpu6050.c` | Khởi tạo MPU6050, đọc 14 byte dữ liệu thô, xử lý thành góc nghiêng + vận tốc góc, bộ lọc bù Complementary Filter, hiệu chuẩn offset con quay hồi chuyển |
| `pid_motor.c` | Bộ điều khiển PID (khởi tạo / tính toán / reset); đọc encoder + tính tốc độ; điều khiển động cơ (đặt PWM theo chiều quay, dừng, bật/tắt); các hàm tiện ích giới hạn giá trị |

### 14.2. File sinh tự động bởi STM32CubeIDE

| File | Vai trò |
|---|---|
| `stm32f4xx_hal_msp.c` | Cấu hình phần cứng MSP cho từng ngoại vi (chân GPIO, clock cho I2C1, TIM1–TIM4, USART2) |
| `stm32f4xx_it.c` | Các hàm xử lý ngắt hệ thống và ngắt TIM4 |
| `system_stm32f4xx.c` | Thiết lập clock hệ thống mức thấp |
| `syscalls.c`, `sysmem.c` | Hàm hệ thống cho thư viện C chuẩn (Newlib), ví dụ cấp phát heap |
| `*.ld` | Linker script cho bộ nhớ Flash và RAM của STM32F407VGTx |

---

## 15. CÔNG CỤ PHÁT TRIỂN

- IDE: **STM32CubeIDE**, dùng thư viện **HAL** của ST.
- Cấu hình ngoại vi qua file `xecanbang.ioc` (STM32CubeMX).
- Linker script `STM32F407VGTX_FLASH.ld` / `STM32F407VGTX_RAM.ld`: build chương trình chạy trực tiếp từ Flash, hoặc debug chạy từ RAM.
- Gỡ lỗi runtime qua **UART (USART2, 115200 baud)**.

---

## 16. HẠN CHẾ HIỆN TẠI & HƯỚNG PHÁT TRIỂN

1. **Kiểm chứng chu kỳ TIM4** — như ghi chú ở mục 6.2, cấu hình prescaler 419/period 999 trên timer clock 84MHz cho 5ms chứ không phải 10ms; cần đo thực tế (toggle 1 chân GPIO trong ISR và xem bằng oscilloscope/logic analyzer) để xác nhận chu kỳ điều khiển khớp `DT = 0.01s`.
2. **Driver L298N hiệu suất thấp** — cầu H dùng BJT nên sụt áp ~1.4–2.6V, làm mất đáng kể điện áp cấp cho động cơ. Có thể thay bằng driver MOSFET (TB6612FNG, DRV8871) để động cơ nhận đủ áp và đáp ứng nhanh hơn.
3. **Bộ lọc bù → Kalman** — Complementary Filter đơn giản và đủ dùng; nếu muốn nâng cao có thể thử Kalman Filter để so sánh chất lượng ước lượng góc.
4. **Tinh chỉnh PID qua UART** — hiện UART chỉ dùng gỡ lỗi; có thể mở rộng thành giao diện chỉnh Kp/Ki/Kd trực tuyến (không cần nạp lại firmware mỗi lần tune).
5. **Nguồn dây adapter** — dây nguồn adapter nối vào xe có thể tạo lực kéo bên ngoài ảnh hưởng đến việc cân bằng; hướng cải tiến là dùng pin Li-ion 3S (11.1V) gắn trên khung xe.
