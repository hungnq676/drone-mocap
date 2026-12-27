# Mocap 4 cam PS3 Eye (Low-Cost-Mocap)

Hệ motion capture dựa trên [jyjblrd/Low-Cost-Mocap](https://github.com/jyjblrd/Low-Cost-Mocap): 4 cam PS3 Eye (mượn của anh cộng sự), LED hồng ngoại trên drone, máy tính tính vị trí 3D. README này nói về **hệ mocap**. Firmware ESP32 có README riêng trong `firmware_backup/`.

## Thư mục

| Đường dẫn | Nội dung |
|---|---|
| `Low-Cost-Mocap/` | Repo gốc, đã sửa nhiều chỗ (xem phần "Đã sửa trong repo") |
| `pseyepy/` | Thư viện đọc cam PS3 Eye (build từ source) |
| `view_cams.py` | Xem 4 cam trên máy tính (cửa sổ OpenCV), có số `max` độ sáng |
| `cam_web.py` | Xem 4 cam trên điện thoại qua web, cổng 8080 |
| `calib_web.py` | Calibrate thông số trong từng cam bằng bàn cờ, điều khiển qua web, cổng 8080 |
| `calib_images/cam0..3/` | Ảnh bàn cờ đã chụp (21 ảnh/cam) |
| `checkerboard_A4_7x5_37mm.pdf` | Bàn cờ in A4 (7×5 ô, ô 37 mm, 6×4 góc trong), in đúng 100% |
| `checkerboard_screen_1920x1080.png`, `charuco_7x4.png` | Bàn cờ để hiển thị trên màn hình (không dùng tới) |
| `firmware_backup/esp_now_rx_94a990cf6d3c/` | Firmware gốc ESP32-S3 bên nhận trên drone, có README riêng |

## Phần cứng

- **4 cam PS3 Eye** (`1415:2000`), cắm chung một hub USB 2.0. Treo cao, chĩa xuống, **cố định, không được dời** (đồ mượn).
- Đo được: 4 cam × 100 fps chạy đủ trên một hub. Từ 125 fps trở lên thì tụt còn khoảng 30 fps, vì một đường USB 2.0 chỉ chịu khoảng 400 khung hình/giây cộng dồn. Muốn trên 100 fps thì chia 2 + 2 sang hai bộ điều khiển USB khác nhau.
- **LED**: 850 nm (cam nhạy hơn 940 nm 2–3 lần). Loại 1–3 W đế nhôm, cấp dòng khoảng 350 mA qua điện trở hoặc mạch cấp dòng. Không cấp thẳng nguồn 1.6 V.
- **Drone**: 3 LED tam giác cân. **2 LED trên 2 motor trước, cách nhau 18.6 cm**; **LED đỉnh ở giữa thân, cao hơn 4.2 cm, cách mỗi LED motor 11.5 cm** (dung sai ±2.5 cm). Mũi tam giác chỉ về sau, hướng bay = từ LED đỉnh tới giữa 2 LED motor. Vị trí drone = LED đỉnh.
- **Sàn gạch bóng phản chiếu LED** thành điểm ma. Lót vải hoặc giấy tối màu dưới vùng bay.
- Quyền USB cho cam: `/etc/udev/rules.d/99-ps3eye.rules`
  ```
  SUBSYSTEM=="usb", ATTRS{idVendor}=="1415", ATTRS{idProduct}=="2000", MODE="0666"
  ```

## Chạy

Môi trường conda `mocap` (Python 3.10).

```bash
cd ~/RL/mocap/Low-Cost-Mocap/computer_code && conda run --no-capture-output -n mocap python api/index.py
```
```bash
cd ~/RL/mocap/Low-Cost-Mocap/computer_code && yarn run dev --host
```

Mở `http://localhost:5173`, hoặc `http://<IP máy tính>:5173` trên điện thoại cùng WiFi. Nếu bị chặn thì `sudo ufw allow 5173/tcp && sudo ufw allow 3001/tcp`.

- Backend cổng 3001, chạy ở chế độ debug: sửa file `.py` là nó tự khởi động lại. Khi đó phải bấm Camera Stream Stop → Start.
- Chỉ một chương trình được dùng cam tại một thời điểm (`index.py`, `cam_web.py`, `calib_web.py`, `view_cams.py`). Chạy hai cái cùng lúc sẽ bị segfault.
- Live Triangulation là trạng thái chung của backend. Nếu Collect points không tăng điểm, bấm Live Triangulation Start → Stop để tắt hẳn.

## Calibrate (làm lại 2026-12-18)

| Bước | Cách làm | Kết quả |
|---|---|---|
| 1. Thông số trong từng cam | `calib_web.py`, bàn cờ A4, 21 ảnh/cam, nghiêng nhiều góc, phủ 4 góc ảnh | RMS 0.14–0.19 px, f ≈ 264–277 px, góc nhìn ngang ≈ 61°, k1 ≈ −0.39 |
| 2. Vị trí cam | Collect points (1 LED giơ lên, đi khắp phòng khoảng 1 phút) → Calculate Camera Pose | 2026-12-18: RMS 0.88 px, trung vị 0.71 px (12/12: trung vị 1.2 px) |
| 3. Sàn | Live Triangulation Stop → Start, đặt LED **đứng yên ở 5 chỗ** trên sàn (4 góc hình vuông ≥ 1.5 m và 1 chỗ giữa) → Acquire Floor | Các điểm trên sàn có z ≈ 0, lệch ±1 cm |
| 4. Gốc | Stop, đặt LED ở chỗ làm gốc, Start, giữ yên 3 giây → Set Origin | LED ở gốc đọc ra (0, 0, 0) |
| 5. Tỉ lệ (mét) | LED đặt ở 4 góc một viên gạch 60 cm, tính tay rồi sửa file trạng thái | 2026-12-18: gốc ở tâm viên gạch, 2.4962 m/đơn vị, sai số < 1 cm. Cam 0–1: 2.51 m, 0–2: 3.64 m, 0–3: 2.68 m |

**Thứ tự bắt buộc:** vị trí cam → (tỉ lệ) → sàn → gốc. Tính lại vị trí cam thì ma trận sàn/gốc được đặt lại, phải làm lại sàn và gốc.

Hệ toạ độ sau calibrate: **z hướng lên, sàn là z = 0, đơn vị mét**. Góc mũi drone 0 = mũi chỉ theo chiều +x.

### File calibrate
- `computer_code/api/camera-params.json`: thông số trong 4 cam. Bản gốc của tác giả ở `camera-params.json.bak`.
  - **`cy` = cy đo trên ảnh gốc + 40**, vì app đệm ảnh 320×240 thành 320×320 (`make_square`) trước khi khử méo. `calib_web.py` đã tự cộng khi lưu.
- `computer_code/api/mocap-state.json`: vị trí cam và ma trận toạ độ. Backend tự lưu sau Calculate / Floor / Origin / Scale, và gửi lại khi trang web mở. Bản 12/12 ở `mocap-state.2026-12-12.json`; bản 18/12 trước khi đổi tỉ lệ ở `mocap-state.2026-12-18.before-scale.json`. Trang web xin lại trạng thái (`get-saved-state`) sau khi đăng ký listener, vì bản gửi lúc connect có thể đến sớm và bị bỏ lỡ.

## Đã sửa trong repo (chưa commit)

- Bỏ phụ thuộc OpenCV-SFM (`fundamental_from_projections`, `decomposeEssentialMat` / `recoverPose`).
- Cổng serial tuỳ chọn qua biến môi trường `MOCAP_SERIAL`, không có ESP32 thì dùng `NullSerial`.
- Frontend lấy địa chỉ backend từ trang đang mở (`window.location.hostname`), backend nghe `0.0.0.0`, nên mở được trên điện thoại.
- **Lỗi gán nhầm thông số trong giữa các cam** khi một cam không thấy điểm (`triangulate_point`, `calculate_reprojection_error`).
- Ước lượng vị trí ban đầu từng cặp cam: dùng thông số trong của đúng cặp đó, ghép phép biến đổi đúng (`recoverPose`).
- Bundle adjustment: sai số tính bằng px (float64, trước đây là px² float32), điều kiện dừng chặt hơn, chỉ dùng tối đa 600 điểm. In ra sai số RMS và trung vị.
- Acquire Floor viết lại: mỗi khung hình 1 điểm, RANSAC mặt phẳng, từ chối nếu các điểm không phủ thành một mặt; xoay đúng chỗ trong chuỗi biến đổi.
- Set Origin dùng trung vị các điểm thay vì một điểm đầu tiên.
- Lưu và nạp lại trạng thái calibrate (`mocap-state.json`).
- Nhận dạng drone (`locate_objects`): chọn tam giác khớp nhất; 2 LED mũi + 1 LED đuôi cho góc mũi đủ 360°; luôn là drone 0; bỏ điểm dưới sàn (z < −3 cm).
- Bộ lọc góc mũi (`KalmanFilter.py`) không còn nhảy khi qua ±180°.

## FC trên drone (của anh cộng sự, chỉ đọc, không sửa)

Đọc qua MAVLink ngày 2026-12-12. Toàn bộ 1150 tham số được lưu ở `fc_backup/speedybee_f405mini_ardu471_params_goc.json` (chỉ đọc). **Firmware gốc đọc thẳng từ FC (2026-12-17)** và tham số mới nhất nằm ở `fc_backup/firmware_goc_arducopter_4.7.1/` (có README riêng). Đây là bản build riêng có optical flow, **không thay được bằng bản 4.7.1 chính thức**.

| | |
|---|---|
| Board | SpeedyBee F405 Mini (USB `1209:5741`) |
| Firmware | **ArduCopter 4.7.1** (git `dbe79216`), Quad X (`FRAME_CLASS=1`, `FRAME_TYPE=12`), DShot300 motor 1–4 |
| Cổng serial | SERIAL0 USB MAVLink2 · SERIAL1 MAVLink1 115200 · SERIAL2 MAVLink2 115200 · SERIAL3 RC input · SERIAL5 ESC telemetry · SERIAL6 GPS 57600 |
| RC | `RCMAP` 1-2-3-4 = roll/pitch/ga/yaw · kênh 5 chọn chế độ (`FLTMODE1` Stabilize, `FLTMODE2` Loiter, còn lại Stabilize) · **kênh 7 arm/disarm** (`RC7_OPTION=153`) · arm bằng rudder (`ARMING_RUDDER=2`) |
| Định vị | EKF3: vị trí XY không có, độ cao từ rangefinder (MAVLink), vận tốc XY từ optical flow (`FLOW_TYPE=5`), compass tắt |
| Mocap | **Bản firmware này không có Visual Odometry** (không có tham số `VISO_*`), nên không gửi `VISION_POSITION_ESTIMATE` được. Khả năng khác: giả GPS qua MAVLink (`GPS1_TYPE=14`, bản tin `GPS_INPUT`). Việc này đòi đổi cấu hình FC, phải hỏi chủ FC trước |

Dây nối trên FC (user xác nhận 2026-12-17):

| UART | Pad | Nối với | ArduPilot đang đặt |
|---|---|---|---|
| UART1 | R1/T1 | Optical flow **MTF-01P** | MAVLink1 115200 (`FLOW_TYPE=5`, `RNGFND1_TYPE=10`) |
| UART2 | R2/T2 | ESP32 **XIAO S3** (`esp_now_rx`) | MAVLink2 115200 |
| UART3 | R3/T3 | ESP32 **XIAO S3** (RC) | RC input |
| UART4 | — | Bluetooth trên board | tắt |
| UART5 | R5 (đầu ESC) | ESC telemetry | ESC telemetry |
| UART6 | R6/T6 | **RX ELRS của mình** | GPS (đang trống) |

**Đã đổi trên FC (2026-12-17), để dùng RX ELRS của mình:**

| Tham số | Gốc | Mới |
|---|---|---|
| `SERIAL6_PROTOCOL` | 5 (GPS) | 23 (RC input) |
| `SERIAL6_BAUD` | 57 | 115 |
| `SERIAL3_PROTOCOL` | 23 (RC của ESP32) | -1 (tắt) |
| `RC_OPTIONS` | 32 | 8224 (thêm bit 13: ELRS 420 kbaud) |

PID, bộ lọc và cài đặt pin 4S giữ nguyên tune của họ. Khung GEPRC DoMain 3.6", để nguyên `FRAME_TYPE=12` (BetaFlight X). Danh sách 103 tham số họ chỉnh khác mặc định: `fc_backup/firmware_goc_arducopter_4.7.1/params_khac_mac_dinh.txt`.

## Tình trạng và việc tiếp theo

**Đo được với drone (trước khi viết lại phần nhận dạng):** nhận ra drone ở khoảng 78% khung hình khi đứng yên, vị trí rung khoảng 1–3 cm.

1. Thử lại nhận dạng mới: xoay drone 360° và kiểm tra góc mũi.
2. Gửi vị trí sang drone. Thiết bị trên drone là firmware riêng `esp_now_rx` của anh cộng sự, **không phải** sender/receiver trong repo. Cần source hoặc định dạng dữ liệu của bên gửi, và biết FC chạy Betaflight hay ArduPilot. Không sửa FC.
3. Cải thiện độ chính xác: tính tâm LED dưới 1 pixel (hiện đang làm tròn về số nguyên), chỉ khử méo toạ độ điểm thay vì cả khung hình, giảm làm mờ 9×9.
4. Tầm nhìn LED hiện khoảng 3 m. Đổi LED 850 nm 1 W và úp tán sáng.
5. Sau này: chuyển sang Jetson Nano (user `j3`, nối dây LAN, IP 10.42.0.122), tách cam 2 + 2 để chạy fps cao hơn.

## FC: firmware có Visual Odometry (2026-12-18)

- Firmware gốc của anh cộng sự **không có Visual Odometry** (không có `VISO_*`), nên FC bỏ qua `VISION_POSITION_ESTIMATE`.
- So chuỗi trong firmware gốc với bản chính thức 4.7.1: bản gốc có thêm optical flow (MAVLink, PX4Flow, Pixart, FlowCal), IMU TEMPCAL, và **code tự viết `RF_Z_ENABLE`** (giữ độ cao bằng cảm biến khoảng cách, log `Hgt,RFPos,EKFPos,...`). Phần tự viết này không build được trên custom.ardupilot.org nên **bản mới không có `RF_Z_ENABLE`**.
- Build trên custom.ardupilot.org: Copter 4.7.1, SpeedyBeeF405Mini, mặc định của board + `OPTICALFLOW`, `OPTICALFLOW_MAV`, `OPTICALFLOW_PX4FLOW`, `OPTICALFLOW_PIXART`, `EKF3_OPTFLOW`, `RANGEFINDER_MAVLINK`, `TEMPCAL`, `VISUALODOM` (build `5b388b35`).
- **Đã nạp 2026-12-18 08:57** bằng `uploader.py` (tag Copter-4.7.1), verify 100%. FC khởi động bình thường, có `VISO_TYPE`. Tham số được giữ nguyên qua lần nạp: so với bản đang bay chỉ khác các giá trị tự hiệu chỉnh mỗi lần khởi động (gyro offset, áp suất mặt đất) và mất `RF_Z_ENABLE`, `TCAL_BARO_GAIN`, `TCAL_TEMP_ZERO` (thuộc code tự viết). Ảnh chụp tham số sau khi nạp: `fc_backup/params_2026-12-18_sau_khi_nap_visodom.param`.
- 2026-12-18: bật `SURFTRAK_MODE=1` (giữ độ cao theo cảm biến khoảng cách) để thay phần `RF_Z` tự viết đã mất. Trước đó là 0.
- 2026-12-18: tham số an toàn bay trong nhà: `ATC_ANGLE_MAX` 30→20, `PSC_ANGLE_MAX` 0→10, `LOIT_SPEED_MS` 2→0.5, `LOIT_ACC_MAX_M` 3→1, `FENCE_ENABLE` 0→1, `FENCE_TYPE` 7→1 (chỉ độ cao), `FENCE_ALT_MAX` 100→1.5, `FENCE_ACTION` 1, `VISO_POS_Z` −0.04→−0.06. `FS_EKF_ACTION` giữ 1 (Land).
- 2026-12-18 16:3x: bản `5b388b35` thiếu `EK3_FEATURE_EXTERNAL_NAV` (board 1 MB tắt mặc định) nên EKF không bao giờ dùng mocap. Build lại `627c0c53` = cùng tùy chọn + `EKF3_EXTNAV` (`fc_backup/firmware_moi_extnav_4.7.1_627c0c53/`), nạp qua USB. Tham số trước/sau: `params_2026-12-18_truoc_extnav.param` / `params_2026-12-18_sau_khi_nap_extnav.param`, khác 0 (trừ giá trị tự đo khi khởi động). Kiểm tra dưới đất ở Set 2: hướng FC = hướng mocap, vị trí khớp, cờ posH_abs, không lỗi PreArm.
- 2026-12-18 17:xx: **hệ trục world của backend là ảnh gương của phòng** (log bay: con quay −29° nhưng mocap +28°; `yaw_sign_test.py`: FC +716° / mocap −713°, roll ngược dấu). Đây là nguyên nhân Loiter trôi. Không sửa backend (calib sàn/gốc và web dựa trên hệ đó); `mocap_frame.py` lật y khi gửi FC: N = x, E = +y_backend, D = −z, yaw = −heading. `mocap_to_mavlink.py`, `mocap_check.py`, `drone_attitude.py` (trình xem), `yaw_sign_test.py` đều dùng nó. Đổi hệ trục thì phải rút pin FC cho EKF khởi tạo lại.
- 2026-12-18: backend dùng `drone_locator.py` khi bật Locate Objects (ghép điểm 3D từ mọi cặp cam, chọn tam giác theo hình dạng + vị trí và hướng khung trước, loại tam giác nghiêng > 45°, phạt điểm chỉ 2 cam thấy; sửa sau khi đứng yên mà hướng nhảy 6.6% khung → "PreArm: EKF compass variance"), chịu được 2 LED trùng chấm. Lý do: bay lơ lửng ổn ở yaw −42° nhưng xoay sang +7° thì mocap tụt 30–40 Hz, độ cao nhảy ±10 cm. `mocap_to_mavlink.py` thêm `JumpGate`: bỏ khung nhảy xa hơn 5 cm + 1.5 m/s·dt hoặc xoay hơn 10° + 180°/s·dt so với khung tốt trước, cột `dropped` trong dòng in.
- Tham số đang bay trước khi nạp: `fc_backup/params_2026-12-18_dang_bay.param` (1161 tham số, `SHA256SUMS_dang_bay`). Nạp xong bản mới thì load lại file này, rồi mới chỉnh thêm `VISO_*` và `EK3_SRC*`.

## Trả lại đồ cho anh cộng sự (BẮT BUỘC khi làm xong)

FC và ESP32 trên drone là của anh cộng sự. Được nạp code của mình vào, nhưng làm xong **phải nạp lại firmware gốc**:

1. **FC:** Mission Planner → Install Firmware → Load custom firmware → `fc_backup/firmware_goc_arducopter_4.7.1/firmware_goc_fc_arducopter_4.7.1.apj`. Sau đó load tham số `params_2026-12-17.param`. **Không dùng bản 4.7.1 tải trên mạng**, vì bản đó thiếu optical flow.
2. **ESP32-S3:** `esptool.py ... write_flash 0x0 firmware_goc_esp_now_rx_2MB.bin`, lệnh đầy đủ trong `firmware_backup/esp_now_rx_94a990cf6d3c/README.md`.
3. Trước khi nạp, chạy `sha256sum -c` để chắc file còn nguyên. Nạp xong, kiểm tra FC báo `ArduCopter V4.7.1 (dbe79216)` và ESP32 in `esp_now_rx`.
