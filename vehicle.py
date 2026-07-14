"""
vehicle.py - Class Car: chứa TOÀN BỘ logic liên quan đến xe.

Trách nhiệm:
  - Động học (Kinematic Bicycle Model)
  - Va chạm (check-before-move với collidelist)
  - Cảm biến Lidar (ray-casting)
  - Điều khiển thủ công (đọc phím)
  - Kết xuất (vẽ thân xe + tia Lidar)
"""

import pygame
import math
from config import (
    CAR_COLOR, LIDAR_SAFE, LIDAR_DANGER,
    CAR_LENGTH, CAR_WIDTH,
    CAR_MANUAL_SPEED, CAR_MAX_SPEED,
    CAR_STEER_RATE, CAR_MAX_STEERING,
    NUM_RAYS, LIDAR_FOV, LIDAR_MAX,
)


class Car:
    """
    Mô hình xe tự hành: cảm biến, động học, va chạm, kết xuất.

    Thuộc tính trạng thái:
        x, y     : Tâm xe (px).
        theta    : Góc hướng so với trục Ox (rad).
        speed    : Vận tốc tức thời (px/s).
        steering : Góc lái bánh trước (rad) – dùng cho AI.

    Dữ liệu cảm biến (cập nhật mỗi frame qua sense()):
        lidar_distances : list[float] – NUM_RAYS khoảng cách (px).
        risk_histogram  : list[float] – NUM_RAYS giá trị 0.0/1.0.
        min_front_dist  : float       – khoảng cách nhỏ nhất 7 tia giữa.
    """

    # ── Hằng số lớp ─────────────────────────────────────────────
    LENGTH       = CAR_LENGTH
    WIDTH        = CAR_WIDTH
    MANUAL_SPEED = CAR_MANUAL_SPEED
    MAX_SPEED    = CAR_MAX_SPEED
    STEER_RATE   = CAR_STEER_RATE
    MAX_STEERING = CAR_MAX_STEERING

    def __init__(self, x: float, y: float, theta: float = 0.0):
        # Trạng thái động học
        self.x        = float(x)
        self.y        = float(y)
        self.theta    = float(theta)
        self.speed    = 0.0
        self.steering = 0.0

        # Dữ liệu cảm biến (khởi tạo mặc định = tầm xa tối đa)
        self.lidar_distances = [LIDAR_MAX] * NUM_RAYS
        self.risk_histogram  = [0.0]       * NUM_RAYS
        self.min_front_dist  = LIDAR_MAX

        # Cache phím bấm (cập nhật bởi handle_keys)
        self._speed_cmd       = 0.0
        self._steer_delta_cmd = 0.0

    # ════════════════════════════════════════════════════════════
    #  PHÍM BẤM
    # ════════════════════════════════════════════════════════════
    def handle_keys(self):
        """
        Đọc trạng thái bàn phím và lưu lệnh điều khiển nội bộ.
        Gọi đầu mỗi frame TRƯỚC update_physics().

        ↑ giữ  → tiến  (MANUAL_SPEED px/s)
        ↓ giữ  → lùi   (-MANUAL_SPEED px/s)
        Nhả    → dừng ngay (speed = 0)
        ←/→    → xoay theta (±STEER_RATE rad/s)
        """
        keys = pygame.key.get_pressed()
        self._speed_cmd       = 0.0
        self._steer_delta_cmd = 0.0

        if keys[pygame.K_UP]:    self._speed_cmd =  self.MANUAL_SPEED
        if keys[pygame.K_DOWN]:  self._speed_cmd = -self.MANUAL_SPEED
        if keys[pygame.K_LEFT]:  self._steer_delta_cmd = -self.STEER_RATE
        if keys[pygame.K_RIGHT]: self._steer_delta_cmd =  self.STEER_RATE

    # ════════════════════════════════════════════════════════════
    #  VẬT LÝ & VA CHẠM
    # ════════════════════════════════════════════════════════════
    def update_physics(self, dt: float, walls: list):
        """
        Cập nhật vị trí xe theo lệnh thủ công (từ handle_keys).
        Áp dụng chiến lược check-before-move để tránh xuyên tường.

        Args:
            dt    : Delta time (giây).
            walls : list[pygame.Rect] – danh sách tường va chạm.
        """
        self.speed  = self._speed_cmd
        self.theta += self._steer_delta_cmd * dt

        new_x = self.x + self.speed * math.cos(self.theta) * dt
        new_y = self.y + self.speed * math.sin(self.theta) * dt

        if self._bbox(new_x, new_y).collidelist(walls) == -1:
            self.x, self.y = new_x, new_y
        else:
            self.speed = 0.0

    def update_semi_auto(self, steer_cmd: float, dt: float, walls: list):
        """
        Chế độ Bán tự động:
          - Speed lấy từ lệnh thủ công (đã được handle_keys() đặt vào _speed_cmd).
          - Steer lấy từ AI (VFH Planner) truyền vào.
        Cá collision detection check-before-move vẫn được áp dụng.

        Args:
            steer_cmd : Góc lái do AI tính (rad).
            dt        : Delta time (giây).
            walls     : Danh sách tường để kiểm tra va chạm.
        """
        self.speed    = self._speed_cmd
        self.steering = max(-self.MAX_STEERING,
                            min(self.MAX_STEERING, steer_cmd))

        # Kinematic Bicycle Model
        ang_vel = (self.speed / (self.LENGTH / math.tan(self.steering))
                   if abs(self.steering) > 1e-4 else 0.0)
        self.theta += ang_vel * dt

        new_x = self.x + self.speed * math.cos(self.theta) * dt
        new_y = self.y + self.speed * math.sin(self.theta) * dt

        if self._bbox(new_x, new_y).collidelist(walls) == -1:
            self.x, self.y = new_x, new_y
        else:
            self.speed = 0.0

    def update_ai(self, throttle: float, steer_cmd: float,
                  dt: float, walls: list | None = None):
        """
        Cập nhật theo Kinematic Bicycle Model (dùng cho PID / Planner).

        Args:
            throttle  : [-1, 1] → gia tốc / phanh tích luỹ.
            steer_cmd : Góc lái mong muốn (rad).
            dt        : Delta time (giây).
            walls     : Danh sách tường để check va chạm (tuỳ chọn).
        """
        self.speed = max(-self.MAX_SPEED,
                         min(self.MAX_SPEED,
                             self.speed + throttle * 200 * dt))
        self.steering = max(-self.MAX_STEERING,
                            min(self.MAX_STEERING, steer_cmd))

        ang_vel = (self.speed / (self.LENGTH / math.tan(self.steering))
                   if abs(self.steering) > 1e-4 else 0.0)
        self.theta += ang_vel * dt

        new_x = self.x + self.speed * math.cos(self.theta) * dt
        new_y = self.y + self.speed * math.sin(self.theta) * dt

        if walls and self._bbox(new_x, new_y).collidelist(walls) != -1:
            self.speed = 0.0
            return
        self.x, self.y = new_x, new_y

    # ════════════════════════════════════════════════════════════
    #  CẢM BIẾN LIDAR
    # ════════════════════════════════════════════════════════════
    def sense(self, walls: list, step: float = 2.0):
        """
        Ray-casting Lidar: cập nhật lidar_distances mỗi frame.
        Các tia phát từ mũi xe, trải đều trong góc ±FOV/2.

        Args:
            walls : list[pygame.Rect] – danh sách tường.
            step  : Bước tiến mỗi lần (px). Nhỏ hơn = chính xác hơn.

        Kết quả lưu vào:
            self.lidar_distances : NUM_RAYS khoảng cách (px).
        """
        nose_x = self.x + math.cos(self.theta) * (self.LENGTH / 2)
        nose_y = self.y + math.sin(self.theta) * (self.LENGTH / 2)
        half   = LIDAR_FOV / 2
        step_a = LIDAR_FOV / (NUM_RAYS - 1) if NUM_RAYS > 1 else 0

        distances = []
        for i in range(NUM_RAYS):
            angle = self.theta - half + i * step_a
            ca, sa = math.cos(angle), math.sin(angle)
            dist, hit = 0.0, False
            while dist < LIDAR_MAX:
                dist += step
                if any(w.collidepoint(nose_x + ca * dist,
                                      nose_y + sa * dist)
                       for w in walls):
                    hit = True
                    break
            distances.append(dist if hit else LIDAR_MAX)

        self.lidar_distances = distances

    # ════════════════════════════════════════════════════════════
    #  KẾT XUẤT
    # ════════════════════════════════════════════════════════════
    def draw(self, surface: pygame.Surface, risk_histogram: list | None = None):
        """
        Vẽ tia Lidar (nếu có risk_histogram), thân xe (dạng Xe Tải) và mũi tên.
        """
        # Vẽ Lidar trước (dưới thân xe)
        if risk_histogram is not None:
            self._draw_lidar(surface, risk_histogram)

        # ── Vẽ hình dáng Xe Tải (Top-down view) ──────────────────
        surf = pygame.Surface((self.LENGTH, self.WIDTH), pygame.SRCALPHA)
        
        # 1. Thùng xe (Cargo): chiếm 2/3 chiều dài, màu xám/bạc
        cargo_len = int(self.LENGTH * 0.65)
        cargo_rect = pygame.Rect(0, 0, cargo_len, self.WIDTH)
        pygame.draw.rect(surf, (140, 140, 150, 255), cargo_rect, border_radius=3)
        # Viền thùng xe
        pygame.draw.rect(surf, (100, 100, 110, 255), cargo_rect, width=2, border_radius=3)
        
        # 2. Cabin: chiếm phần còn lại, thụt vào một chút, màu nổi bật (Cam/Xanh)
        cabin_len = self.LENGTH - cargo_len
        cabin_rect = pygame.Rect(cargo_len, 2, cabin_len, self.WIDTH - 4)
        pygame.draw.rect(surf, (255, 120, 50, 255), cabin_rect, border_radius=4)
        # Kính lái (màu đen/xanh nhạt)
        windshield = pygame.Rect(cargo_len + int(cabin_len*0.4), 4, int(cabin_len*0.4), self.WIDTH - 8)
        pygame.draw.rect(surf, (40, 40, 50, 255), windshield, border_radius=1)

        # ── Xoay bề mặt theo góc theta ───────────────────────────
        rot  = pygame.transform.rotate(surf, -math.degrees(self.theta))
        rect = rot.get_rect(center=(int(self.x), int(self.y)))
        surface.blit(rot, rect.topleft)

        # Mũi tên hướng tuyến
        tip = (self.x + math.cos(self.theta) * 28,
               self.y + math.sin(self.theta) * 28)
        pygame.draw.line(surface, (255, 255, 100),
                         (int(self.x), int(self.y)),
                         (int(tip[0]), int(tip[1])), 3)

    def _draw_lidar(self, surface: pygame.Surface, risk: list):
        """Vẽ 15 tia Lidar – xanh lá = OK, đỏ cam = vật cản."""
        nose_x = self.x + math.cos(self.theta) * (self.LENGTH / 2)
        nose_y = self.y + math.sin(self.theta) * (self.LENGTH / 2)
        half   = LIDAR_FOV / 2
        step_a = LIDAR_FOV / (NUM_RAYS - 1) if NUM_RAYS > 1 else 0

        for i, dist in enumerate(self.lidar_distances):
            angle = self.theta - half + i * step_a
            ex = nose_x + math.cos(angle) * dist
            ey = nose_y + math.sin(angle) * dist
            color = LIDAR_DANGER if risk[i] == 1.0 else LIDAR_SAFE

            pygame.draw.line(surface, color,
                             (int(nose_x), int(nose_y)),
                             (int(ex), int(ey)), 1)
            if risk[i] == 1.0:
                pygame.draw.circle(surface, LIDAR_DANGER,
                                   (int(ex), int(ey)), 3)

    # ════════════════════════════════════════════════════════════
    #  TIỆN ÍCH
    # ════════════════════════════════════════════════════════════
    def _bbox(self, x: float, y: float, pad: int = 2) -> pygame.Rect:
        """Bounding Box tại (x, y) để check va chạm."""
        return pygame.Rect(
            x - self.LENGTH // 2 - pad,
            y - self.WIDTH  // 2 - pad,
            self.LENGTH + pad * 2,
            self.WIDTH  + pad * 2,
        )

    @property
    def rect(self) -> pygame.Rect:
        return self._bbox(self.x, self.y)

    @property
    def state(self) -> dict:
        """Dict trạng thái để truyền cho Planner / PID Controller."""
        return {"x": self.x, "y": self.y,
                "theta": self.theta, "speed": self.speed}
