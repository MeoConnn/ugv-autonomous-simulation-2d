# 🚗 UGV Autonomous Navigation Simulation in Complex Environments
*Phần mềm mô phỏng điều khiển xe tự hành hoạt động trong môi trường phức tạp (SITL Simulation 2D)*

[![Python Version](https://img.shields.io/badge/Python-3.8%2B-blue.svg?style=for-the-badge&logo=python&logoColor=white)](https://www.python.org/)
[![Pygame Frame Rate](https://img.shields.io/badge/Pygame-60.0%20FPS-green.svg?style=for-the-badge&logo=python&logoColor=white)](https://www.pygame.org/)
[![Control Architecture](https://img.shields.io/badge/Control-VFH%20%2B%20PID%20%2B%20Hysteresis-orange.svg?style=for-the-badge)](https://github.com/)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg?style=for-the-badge)](https://opensource.org/licenses/MIT)

---

## 📌 Giới thiệu Đồ án (Project Overview)
Trong các môi trường đặc thù và nguy hiểm như hầm mỏ khai thác khoáng sản, hang động hay khu vực sập đổ, việc triển khai robot tự hành (Unmanned Ground Vehicle - UGV) là nhu cầu cấp thiết. Tuy nhiên, việc thiếu tín hiệu định vị toàn cầu (GPS), không gian di chuyển nhỏ hẹp dạng zigzag/chữ U và bề mặt vách đá đa giác gồ ghề khiến các thuật toán dẫn đường truyền thống như Trường thế nhân tạo (APF) dễ rơi vào bế tắc cục bộ (*Local Minima*).

Dự án này xây dựng một hệ thống phần mềm điều khiển xe tự hành vòng kín thời gian thực (**Closed-loop SITL Simulation 2D**) dựa trên mô hình động học xe đạp (**Bicycle Model**), kết hợp các giải pháp điều khiển tiên tiến để giải quyết triệt để bài toán định tuyến trong không gian hẹp.

---

## 🧠 Kiến trúc Điều khiển Cốt lõi (Core Algorithms)

Hệ thống điều khiển lai (*Hybrid Control Architecture*) được tích hợp từ 3 thuật toán nền tảng:

1. **Quy hoạch định tuyến VFH (*Vector Field Histogram*):** Xử lý dữ liệu quét từ cảm biến Lidar 15 tia phía trước để lập Biểu đồ rủi ro (*Risk Histogram*), tự động nhận diện các "Thung lũng an toàn" (*Safe Valleys*) và tối ưu hóa hàm chi phí $G(c)$ để xuất góc bẻ vô lăng tối ưu.
2. **Điều khiển động học PID (*Proportional-Integral-Derivative*):** Thay thế cơ chế ga/phanh Bang-Bang giật cục bằng bộ vi tích phân liên tục nhằm duy trì khoảng cách an toàn. Khâu Vi phân ($K_d$) đóng vai trò giảm chấn chủ động, triệt tiêu hiện tượng vọt lố (*Overshoot*) khi tiến sát tường.
3. **Phản xạ sinh tồn Hysteresis (*Deadlock Recovery*):** Giải quyết nhược điểm khóa cứng vô lăng khi vận tốc $v=0$ của mô hình xe đạp. Khi khoảng cách trước mặt $< 60\text{ px}$, xe tự động chuyển sang số lùi (`REVERSING`), bẻ vô lăng ngược hướng đích để thoát vùng góc cụt chữ U và tái kích hoạt chế độ tiến khi $> 75\text{ px}$.

---

## 🏗️ Sơ đồ Kiến trúc Hệ thống (System Architecture)

Phần mềm được thiết kế theo mô hình Hướng đối tượng (**OOP**), phân tách thành các module độc lập và giao tiếp thời gian thực với tần số làm tươi **60.0 Hz**:

```mermaid
graph TD
    subgraph Environment [Môi trường & Sa hình]
        ENV[environment.py<br/><i>Khối tường & Vách đá đa giác</i>]
    end

    subgraph Perception [Nhận thức Môi trường]
        LIDAR[perception.py / LidarSensor<br/><i>Quét 15 tia & Lọc trung bình động SMA</i>]
    end

    subgraph Planning_Control [Quy hoạch & Điều khiển]
        VFH[planner.py / VFHPlanner<br/><i>Tính Biểu đồ rủi ro & Góc lái δ</i>]
        PID[pid.py / PIDController<br/><i>Tính lực ga u t theo khoảng cách</i>]
        HYST[vehicle.py / Vehicle<br/><i>Chuyển mạch Hysteresis Tiến / Lùi</i>]
    end

    subgraph Simulation [Điều phối & Đồ họa]
        MAIN[main.py / Simulation<br/><i>Vòng lặp 60 FPS, HUD & Phím tắt</i>]
    end

    ENV -->|Va chạm hình học| LIDAR
    LIDAR -->|Mảng khoảng cách d_i| VFH
    LIDAR -->|Khoảng cách trước mặt| PID
    LIDAR -->|FrontDist| HYST
    VFH -->|Góc vô lăng δ| HYST
    PID -->|Chân ga u t| HYST
    HYST -->|Tọa độ x, y, θ| MAIN
    MAIN -->|Render 2D Top-down| ENV
    ⚙️ Cấu trúc Mã nguồn (Project Structure)Plaintext📦 ugv-autonomous-simulation-2d
 ┣ 📜 main.py           # Khởi tạo Pygame, quản lý vòng lặp chính 60 FPS và hiển thị HUD
 ┣ 📜 vehicle.py        # Mô hình động học xe đạp (Bicycle Model) & logic Hysteresis
 ┣ 📜 planner.py        # Thuật toán dẫn đường cục bộ VFH (Vector Field Histogram)
 ┣ 📜 pid.py            # Bộ điều khiển PID liên tục cho vận tốc dọc
 ┣ 📜 perception.py     # Giả lập cảm biến Lidar 15 tia, xử lý va chạm & bộ lọc SMA
 ┣ 📜 environment.py    # Kiến tạo sa hình, bản đồ hang động đa giác phức tạp
 ┣ 📜 .gitignore        # Cấu hình bỏ qua file tạm của Python và IDE
 ┗ 📜 README.md         # Tài liệu mô tả kỹ thuật đồ án
🚀 Hướng dẫn Cài đặt & Sử dụng (Installation & Usage)1. Yêu cầu Hệ thống (Prerequisites)Hệ điều hành: Linux (Ubuntu 20.04/22.04/24.04), Windows 10/11, hoặc macOS.Python: Phiên bản 3.8 trở lên.2. Cài đặt Môi trường (Setup)Mở Terminal, tải mã nguồn về và cài đặt thư viện đồ họa Pygame:Bash# Clone repository về máy cá nhân
git clone [https://github.com/](https://github.com/)<TÊN-GITHUB-CỦA-BẠN>/ugv-autonomous-simulation-2d.git
cd ugv-autonomous-simulation-2d

# Cài đặt thư viện phụ thuộc
pip install pygame
(Lưu ý: Thay <TÊN-GITHUB-CỦA-BẠN> bằng username GitHub của bạn).3. Khởi chạy Mô phỏng (Run Simulation)Bashpython3 main.py
🎮 Khách hàng & Phím tắt Tương tác (Controls & Shortcuts)Trong quá trình chạy mô phỏng, phần mềm hỗ trợ các phím tắt ngoại vi phục vụ công tác kiểm thử liên tục:R : Reset Sa hình — Hủy đối tượng cũ, dọn dẹp bộ nhớ và tái khởi tạo bản đồ cùng xe về tọa độ xuất phát $(x_0, y_0)$ lập tức mà không cần khởi động lại Terminal.P : Pause / Freeze Frame — Đóng băng tính toán vật lý của xe và cảm biến để quan sát hướng tia Lidar hoặc chụp ảnh minh họa báo cáo.ESC : Thoát chương trình một cách an toàn.📊 Tiêu chí Nghiệm thu (Performance Criteria)Hệ thống đạt chuẩn nghiệm thu kỹ thuật theo 3 chỉ số khắt khe:Duy trì hiệu năng: Tần số làm tươi đạt chuẩn 60.0 FPS ổn định trong suốt hành trình, không sụt giảm khung hình khi xử lý va chạm đa giác mật độ cao.Khắc phục Deadlock: Tự động nhận diện góc bế tắc, lùi ra an toàn trong thời gian $< 3.0\text{ s}$ và hướng về đích.Phanh khẩn cấp tại vạch đích: Khi chạm Waypoint cuối cùng (8/7), xe chuyển sang chế độ FINISHED, gán vận tốc $v=0.0$ triệt tiêu hoàn toàn quán tính, dừng chính xác tại tâm mục tiêu.👨‍💻 Tác giả & Thông tin Đồ án (Author)Sinh viên thực hiện: Nguyễn Hoàng NamGiảng viên hướng dẫn: PGS.TS Nguyễn Hữu PhátTrường: Trường Điện - Điện tử, Đại học Bách Khoa Hà Nội (HUST)Khóa/Ngành: Kỹ thuật Điều khiển và Tự động hóa — Đồ án chuyên ngành I (07/2026)Developed with ❤️ using Python, Pygame, and Antigravity IDE on Linux Ubuntu.
### Bước tiếp theo để cập nhật lên GitHub:
Sau khi dán xong nội dung trên vào file `README.md`, bạn chỉ cần mở Terminal trong Antigravity và gõ 3 lệnh quen thuộc để đẩy file này lên GitHub:

```bash
git add README.md
git commit -m "docs: Thêm file README.md chuyên nghiệp kèm sơ đồ kiến trúc Mermaid