# drone-mocap

Hệ motion capture trong nhà giá rẻ để bay drone ArduCopter bằng vị trí mocap (LOITER không cần GPS).
4 camera OBSBOT Meet SE (1080p, 100 fps) nhìn LED trên drone. Máy tính tính vị trí và hướng của từng drone,
gửi qua WiFi tới ESP32 trên drone, ESP32 chuyển vào FC. Tay cầm RadioMaster cắm vào máy tính cũng đi theo đường đó (CRSF).

```
4 cam USB ──► server mocap (mocap/api) ──UDP 14555 MAVLink──► ESP32 bridge ──UART──► FC (ArduCopter)
                 │   ▲                   ──UDP 14600 RC──────►      │        ──CRSF──►
   tay cầm USB ──┘   └── web (mocap/src), cổng 5173
```

Tác giả: hungnq676.

## Thư mục

| Đường dẫn | Nội dung |
|---|---|
| `mocap/api/` | Server Python (cổng 3001): đọc cam, tìm chấm, dựng 3D, nhận dạng drone theo hình LED (`rigid_body.py`), cali (`pose_calib.py`, `floor_calib.py`, `sync_calib.py`, `fix_cam.py`), liên kết drone + tay cầm (`drone_link.py`) |
| `mocap/src/` | Web điều khiển (React + three.js): tổng quan, camera, hướng dẫn cali từng bước, bay (tay cầm, KILL, đường bay 3D) |
| `mocap/api/mocap-state.json` | Cali hiện tại của phòng (vị trí cam, gốc toạ độ) và danh sách hình LED các drone |
| `mocap/config/cam_settings/` | Thông số nội tại 4 cam, cấu hình cam, công cụ điều khiển cam (tắt AI framing…) |
| `firmware/esp32_bridge/` | Firmware ESP32-S3 (XIAO) trên drone: WiFi ↔ MAVLink UART, xuất CRSF cho FC, điều khiển LED. Env `esp32s3` = drone 1, `drone2` = drone 2 |
| `firmware/esp32cam_flow/` | Thử nghiệm optical flow bằng camera ESP32 |
| `firmware/esp32c3_led/` | Firmware LED cũ (ESP32-C3) |
| `fc/firmware/extnav_4.7.1_627c0c53/` | Firmware ArduCopter 4.7.1 build riêng cho SpeedyBee F405 Mini, **có EKF dùng mocap** |
| `fc/params/` | Param đầy đủ của từng drone, `param_changes.log` (mọi lần đổi param: cũ → mới) |
| `tools/` | Cali nội tại cam, xem cam, đo fps, đọc param và tải log FC qua MAVLink |
| `legacy/ps3/` | Phiên bản đầu dùng 4 cam PS3 Eye (có README riêng; thư viện cam [pseyepy](https://github.com/bensondaled/pseyepy) cài riêng) |

## Chạy

```bash
# server (Python 3.10, môi trường conda "mocap")
cd mocap/api && python -u index.py

# web
cd mocap && yarn && yarn dev --host     # mở http://<máy>:5173
```

Trên web: **Hiệu chỉnh** đi lần lượt các bước (nội tại cam → vị trí cam → sàn, gốc toạ độ → hình LED drone → kiểm tra).
Sau đó ở **Tổng quan**: Bật camera → Bật định vị 3D → Nhận dạng drone. Trang **Bay**: chọn Con 1 / Con 2 cho tay cầm, phím Space = KILL.

Lưu ý: code đang đọc thông số cam ở `~/RL/mocap/cam_settings`. Chạy từ chỗ khác thì sửa đường dẫn đó cho trỏ về `mocap/config/cam_settings`.

## Toạ độ

- Gốc: tâm hình vuông 2×2 viên gạch dùng ở bước cali sàn. +x hướng về phía cam A–C, +y về phía cam B–C, z lên.
- Gửi vào FC theo NED: x giữ nguyên, y và z đổi dấu.
- Học hình LED: drone đặt phẳng trên hộp cao ≥ 30 cm (sàn bóng phản chiếu LED), **mũi theo +x**.

## Drone

| | Drone 1 | Drone 2 |
|---|---|---|
| FC | SpeedyBee F405 Mini, sysid 1 | SpeedyBee F405 Mini, sysid 2 |
| ESP32 → FC MAVLink | SERIAL2, 460800 | UART2 (D7/D8), 460800 |
| ESP32 → FC CRSF (tay cầm) | D6 → SERIAL6 (RCIN) | D6 → UART3 (RCIN), D5 ← UART3 TX |
| LED | 2 vòng trước + 2 thanh sau (2 bóng cuối) = 4 chấm | 1 vòng + 2 thanh sau (bóng đầu và cuối) = 5 chấm |

Kênh tay cầm: 5 = arm, 6 = dừng động cơ khẩn cấp, 7 = STABILIZE / ALT_HOLD / LOITER,
8 = nguồn định vị EKF (thấp: optical flow + cảm biến khoảng cách, giữa: toàn bộ mocap, cao: mocap XY + khoảng cách Z).

**Firmware FC phải là bản `extnav` (627c0c53).** Bản build trước đó (visodom, 5b388b35) cũng nhận gói vision và ghi log,
nhưng EKF không có code dùng nó (`EK3_FEATURE_EXTERNAL_NAV 0`): drone không có vị trí, báo "EKF attitude is bad" và tự reset.
Hai bản cùng báo git dbe79216, phân biệt bằng `extra_hwdef.dat`.

## Ghi công

Phần `mocap/` phát triển từ [Low-Cost-Mocap](https://github.com/jyjblrd/Low-Cost-Mocap) (MIT, © 2023 Joshua Bird);
giấy phép gốc giữ trong `mocap/LICENSE-Low-Cost-Mocap` theo yêu cầu của giấy phép MIT.
