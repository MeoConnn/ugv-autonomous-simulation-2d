"""
main.py - Orchestrator: Full-Auto mode (VFH + PID + Hysteresis thoát kẹt).

Luồng điều khiển mỗi frame:
  1. Lidar → Perception → histogram, min_front_dist
  2. VFH Planner → steer_cmd
  3. PID (setpoint=120px, feedback=min_front) → throttle_base
  4. Hysteresis: is_reversing? → ghi đè throttle và steer
  5. An toàn ôm cua: giảm throttle khi bẻ lái gắt
  6. car.update_ai(throttle, steer, dt, walls)
"""

import pygame
import math
import sys

from config      import *
from environment import create_walls, WAYPOINTS, generate_rock_polygons
from vehicle     import Car
from perception  import PerceptionModule
from planner     import VFHPlanner
from pid         import PIDController


# ── Hằng số Full-Auto ───────────────────────────────────────────
PID_SETPOINT     = 120.0   # px – khoảng cách an toàn mục tiêu phía trước
REVERSE_TRIGGER  =  60.0   # px – bật lùi khi quá sát tường (đã nâng lên 60)
REVERSE_CLEAR    =  75.0   # px – tắt lùi khi đã đủ xa (đã hạ xuống 75)
REVERSE_THROTTLE = -40.0   # px/s – tốc độ lùi cố định
SHARP_STEER_THR  = math.radians(20)  # rad – ngưỡng "cua gắt"
SHARP_STEER_SLOW =  30.0   # px/s – tốc độ tối đa khi cua gắt (kết hợp creep speed)


class Simulation:
    """
    Orchestrator Full-Auto: điều phối VFH + PID + Hysteresis không cần tay lái.
    """

    def __init__(self):
        pygame.init()
        self.screen  = pygame.display.set_mode((WIN_W, WIN_H))
        pygame.display.set_caption("Mine SITL 2D – Full-Auto Autonomous Vehicle")
        self.clock   = pygame.time.Clock()
        self.font    = pygame.font.SysFont("monospace", 16)
        self.running = False

        # Môi trường
        self.walls         = create_walls()
        self.rock_polygons = generate_rock_polygons(self.walls)
        self.waypoints     = list(WAYPOINTS)
        self.wp_index  = 0

        # Các module AI
        self.car        = Car(x=100, y=400, theta=0.0)
        self.perception = PerceptionModule(threshold=LIDAR_THRESH)
        self.planner    = VFHPlanner()
        self.pid        = PIDController(
            kp=0.8, ki=0.05, kd=0.1,
            min_out=-40.0,
            max_out=100.0,
        )

        # Cache trạng thái mỗi frame
        self.histogram    = [0.0] * NUM_RAYS
        self.min_front    = LIDAR_MAX
        self.steer_cmd    = 0.0
        self.throttle_cmd = 0.0
        self.mode         = "FORWARD"   # "FORWARD" | "REVERSING"

        # Hysteresis: dùng boolean và bộ đếm thời gian lùi
        self.is_reversing  = False
        self.reverse_timer = 0.0        # giây đã lùi

    # ════════════════════════════════════════════════════════════
    #  Vòng lặp chính
    # ════════════════════════════════════════════════════════════
    def run(self):
        self.running = True
        self.wants_restart = False  # Cờ báo hiệu muốn chạy lại
        
        while self.running:
            dt = self.clock.tick(FPS) / 1000.0
            self._handle_events()
            self._update(dt)
            self._render()
            
        # Vòng lặp kết thúc, trả về tín hiệu xem user muốn thoát hay chạy lại
        return self.wants_restart

    def _handle_events(self):
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                self.running = False
                self.wants_restart = False  # Tắt cửa sổ -> Không chạy lại
            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_r: # Nếu ấn phím R
                    self.running = False
                    self.wants_restart = True   # Kích hoạt cờ xin chạy lại
    def _update(self, dt: float):
        # ── Trạng thái Hoàn thành (FINISHED) ────────────────────
        if self.wp_index >= len(self.waypoints):
            self.mode = "FINISHED"
            
            # Phanh chết ngay lập tức (ngắt quán tính)
            self.car.speed = 0.0
            self.throttle_cmd = 0.0
            self.steer_cmd    = 0.0
            
            # Vẫn chạy cảm biến Lidar để vẽ tia báo an toàn,
            # TUYỆT ĐỐI KHÔNG gọi update_ai hay update_physics để xe không nhúc nhích.
            self.car.sense(self.walls)
            self.histogram, self.min_front = self.perception.binarize(
                self.car.lidar_distances
            )
            return

        # ── Bước 1: Cảm biến ────────────────────────────────────
        self.car.sense(self.walls)
        self.histogram, self.min_front = self.perception.binarize(
            self.car.lidar_distances
        )

        # ── Bước 2: VFH → góc lái cơ sở ────────────────────────
        if self.wp_index < len(self.waypoints):
            wx, wy      = self.waypoints[self.wp_index]
            angle_to_wp = math.atan2(wy - self.car.y, wx - self.car.x)
            target_ray  = VFHPlanner.angle_to_ray(angle_to_wp, self.car.theta)
            steer_vfh   = self.planner.calculate_steering(
                self.histogram, target_ray
            )
        else:
            steer_vfh  = 0.0
            target_ray = VFHPlanner.MIDDLE_RAY

        # ── Bước 3: PID → ga cơ sở ──────────────────────────────
        # Setpoint = khoảng cách an toàn 120px.
        # Feedback = min_front_dist (gần tường → error âm → phanh).
        throttle_pid = self.pid.compute(self.min_front, PID_SETPOINT, dt)
        
        # Duy trì Creep Speed (Ga cầm chừng): không bao giờ để ga rớt xuống 0
        throttle_pid = max(throttle_pid, 30.0)

        # ── Bước 4: Hysteresis – cập nhật cờ is_reversing ───────
        if self.min_front < REVERSE_TRIGGER:
            self.is_reversing = True
            self.reverse_timer = 0.0
            self.pid.reset()       # reset PID để tránh windup tích luỹ

        if self.is_reversing and self.min_front > REVERSE_CLEAR:
            self.is_reversing = False

        # ── Bước 5: Chọn hành động theo trạng thái ──────────────
        if self.is_reversing:
            self.mode = "REVERSING"
            self.reverse_timer += dt

            # Ga lùi cố định
            throttle = REVERSE_THROTTLE

            # Ghi đè lái để văng đuôi về phía waypoint:
            # Target bên phải (target_ray > MIDDLE) → lái trái khi lùi
            # để mũi xe hất sang phải
            if target_ray >= VFHPlanner.MIDDLE_RAY:
                steer = -self.car.MAX_STEERING   # lái trái kịch
            else:
                steer =  self.car.MAX_STEERING   # lái phải kịch

        else:
            self.mode = "FORWARD"

            # An toàn ôm cua: nếu cua gắt thì giảm tốc nhưng không dừng hẳn
            if abs(steer_vfh) > SHARP_STEER_THR:
                throttle = min(throttle_pid, SHARP_STEER_SLOW)
                throttle = max(throttle, 30.0) # Kẹp thêm lần nữa để chắc chắn > 0
            else:
                throttle = throttle_pid

            steer = steer_vfh

        self.steer_cmd    = steer
        self.throttle_cmd = throttle

        # ── Bước 6: Cập nhật vật lý xe (Bicycle Model + collision) ─
        self.car.update_ai(throttle, steer, dt, self.walls)

        # ── Bước 7: Kiểm tra waypoint ───────────────────────────
        self._check_waypoint()

    def _check_waypoint(self, threshold: float = 40.0):
        if self.wp_index >= len(self.waypoints):
            return
        wx, wy = self.waypoints[self.wp_index]
        if math.hypot(self.car.x - wx, self.car.y - wy) < threshold:
            self.wp_index  += 1
            self.pid.reset()   # reset PID khi đổi mục tiêu

    # ════════════════════════════════════════════════════════════
    #  Kết xuất đồ họa
    # ════════════════════════════════════════════════════════════
    def _render(self):
        self.screen.fill(BG_COLOR)
        self._draw_walls()
        self._draw_waypoints()
        self.car.draw(self.screen, self.histogram)
        self._draw_hud()
        pygame.display.flip()

    def _draw_walls(self):
        # Vẽ đa giác gồ ghề thay vì hình chữ nhật
        for poly in self.rock_polygons:
            pygame.draw.polygon(self.screen, WALL_COLOR, poly)
            pygame.draw.polygon(self.screen, WALL_EDGE,  poly, 2)

    def _draw_waypoints(self):
        remaining = self.waypoints[self.wp_index:]
        if len(remaining) >= 2:
            pygame.draw.lines(self.screen, (50, 130, 50),
                              False, remaining, 1)
        for i, (wx, wy) in enumerate(self.waypoints):
            if i < self.wp_index:
                color, r = WP_DONE_CLR, 5
            elif i == self.wp_index:
                color, r = WP_COLOR, 12
                pulse = int(6 * abs(math.sin(pygame.time.get_ticks() / 400)))
                pygame.draw.circle(self.screen, (*WP_COLOR, 70),
                                   (wx, wy), r + pulse + 6)
            else:
                color, r = WP_NEXT_CLR, 8
            pygame.draw.circle(self.screen, color, (wx, wy), r)
            self.screen.blit(
                self.font.render(str(i + 1), True, TEXT_COLOR),
                (wx + 14, wy - 8))

    def _draw_hud(self):
        danger  = self.perception.danger_level()
        d_color = {"CRITICAL": (255, 60,  60),
                   "WARNING" : (255, 200, 50),
                   "SAFE"    : (80,  220, 120)}.get(danger, TEXT_COLOR)
        mode_color = (255, 100, 80) if self.is_reversing else (80, 220, 120)

        lines = [
            (f"FPS      : {self.clock.get_fps():5.1f}",                   TEXT_COLOR),
            (f"Mode     : {self.mode}",                                    mode_color),
            (f"Speed    : {self.car.speed:+6.1f} px/s",                   TEXT_COLOR),
            (f"Theta    : {math.degrees(self.car.theta) % 360:6.1f} deg", TEXT_COLOR),
            (f"WP       : {self.wp_index + 1}/{len(self.waypoints)}",     TEXT_COLOR),
            (f"FrontDist: {self.min_front:6.1f} px",                      TEXT_COLOR),
            (f"SteerAI  : {math.degrees(self.steer_cmd):+6.1f} deg",      (180, 180, 255)),
            (f"Throttle : {self.throttle_cmd:+6.1f}",                     TEXT_COLOR),
            (f"Danger   : {danger}",                                       d_color),
        ]
        bg = pygame.Surface((240, len(lines) * 20 + 10), pygame.SRCALPHA)
        bg.fill((0, 0, 0, 150))
        self.screen.blit(bg, (20, 20))
        for i, (text, color) in enumerate(lines):
            self.screen.blit(
                self.font.render(text, True, color), (28, 28 + i * 20))


# ════════════════════════════════════════════════════════════════
if __name__ == "__main__":
    chay_lai = True
    while chay_lai:
        sim = Simulation()
        # Biến chay_lai sẽ nhận kết quả True/False từ hàm run() trả về
        chay_lai = sim.run()
        
    # Đưa các lệnh thoát hệ thống ra ngoài cùng
    pygame.quit()
    sys.exit()
