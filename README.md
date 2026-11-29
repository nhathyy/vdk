# vdk

Firmware bãi giữ xe cho ESP32-S3 và Arduino Uno R3. Mỗi bài test trong bảng có một file riêng. Trong VS Code, chọn **PlatformIO → Project Tasks → tên bài test → Upload and Monitor**. Serial Monitor dùng **115200 baud**. Nạp `bai-do-xe` để quay lại chương trình chính.

| Bài test ESP32 | File | Cách thử và kết quả |
|---|---|---|
| `test-rfid` (cổng vào) | [RC522 vào](tests/rfid/main.cpp) | Áp thẻ để xem UID. SS/SCK/MOSI/MISO/RST lần lượt là GPIO5/6/7/15/16. |
| `test-rfid-ra` | [RC522 ra](tests/rfid_ra/main.cpp) | Áp thẻ để xem UID. SS/SCK/MOSI/MISO/RST là GPIO2/42/41/40/39. |
| `test-servo` (cổng vào) | [Servo vào](tests/servo/main.cpp) | Servo GPIO4 tự đóng/mở mỗi 2 giây. |
| `test-servo-ra` | [Servo ra](tests/servo_ra/main.cpp) | Gửi `M` để mở hoặc `D` để đóng servo GPIO1. |
| `test-sieu-am` (cổng vào) | [HC-SR04 vào](tests/sieu_am/main.cpp) | Đưa vật lại gần, xem khoảng cách. TRIG18, ECHO17. |
| `test-hcsr04-ra` | [HC-SR04 ra](tests/hcsr04_ra/main.cpp) | Đưa vật lại gần, xem khoảng cách. TRIG38, ECHO47. |
| `test-p1` | [IR ô P1](tests/p1/main.cpp) | Che P1, GPIO20 báo `CO XE`. |
| `test-p2` | [IR ô P2](tests/p2/main.cpp) | Che P2, GPIO14 báo `CO XE`. |
| `test-p3` | [IR ô P3](tests/p3/main.cpp) | Che P3, GPIO19 báo `CO XE`. |
| `test-p4` | [IR ô P4](tests/p4/main.cpp) | Che P4, GPIO8 báo `CO XE`. |
| `test-bao-chay` | [Cảm biến lửa](tests/bao_chay/main.cpp) | Theo dõi DO trên GPIO21. Mức 0 báo phát hiện. |
| `test-man-hinh` | [TFT ILI9341](tests/man_hinh/main.cpp) | Mỗi màn mẫu dừng 2 giây. CS10, DC11, MOSI12, SCK13, RESET nối 3V3. |
| `test-coi` | [Tín hiệu còi từ ESP32](tests/coi/main.cpp) | Gửi `B` trên terminal ESP32 để phát lệnh bíp qua GPIO9. |

### Chạy chương trình chính trên máy khác

1. Cài Git và VS Code với PlatformIO IDE. Chạy `git clone https://github.com/nhathyy/vdk.git`, rồi mở thư mục `vdk` chứa `platformio.ini`. Lần build đầu cần Internet để tải toolchain và thư viện. Hai bản đều dùng bảng chân trong `tests/chan_o_do.h`.
2. Chọn một trong hai môi trường ESP32-S3. `bai-do-xe` dùng [parking_firmware.cpp](parking_firmware.cpp). `bai-do-xe-tieng-viet` dùng [bai_do_xe_tieng_viet.cpp](bai_do_xe_tieng_viet.cpp) với tên hàm và biến tiếng Việt không dấu. Hai môi trường dùng cùng GPIO, thời gian chờ, khóa NVS và lệnh Serial.
3. Trong **PlatformIO → Project Tasks**, chọn môi trường rồi **Upload and Monitor**. Chọn cổng USB của ESP32 trên máy đang dùng nếu có nhiều thiết bị. Log dùng 115200 baud.
4. Để còi hoạt động, Uno cần chạy [coi_uno.ino](tests/coi_uno/coi_uno.ino). Dữ liệu lượt gửi và doanh thu nằm trong bộ nhớ NVS của ESP32 đang dùng.

### Còi trên Arduino Uno

Nối **ESP32 GPIO9 → Uno D2**, **Uno D3 → dây tím (+)**, **dây đen (−) → GND Uno** và nối GND hai mạch. Trong Arduino IDE chọn **Arduino Uno**, chọn cổng USB của Uno rồi nạp một trong hai file.

| File Uno | Kết quả khi ESP32 gửi lệnh |
|---|---|
| [Test còi](tests/test_coi_uno/test_coi_uno.ino) | Uno nhận xung trên D2 và phát bốn tần số trên D3. |
| [Còi chạy bãi xe](tests/coi_uno/coi_uno.ino) | Bíp một lần khi mở cổng, hú khi ESP32 gửi lệnh báo cháy. |

### Nguồn và tín hiệu

Hai RC522, bốn cảm biến ô đỗ và module lửa dùng 3V3, chung GND. Với HC-SR04 loại 5V, giảm mức ECHO xuống 3,3V trước khi nối GPIO17 hoặc GPIO47. Servo dùng nguồn 5V đủ dòng và nối GND chung với ESP32. Firmware chính nằm trong [parking_firmware.cpp](parking_firmware.cpp).
