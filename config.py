"""
config.py - Toàn bộ hằng số cấu hình của dự án SITL.
Import file này vào bất kỳ module nào cần dùng hằng số.
"""
import math

# ── Màn hình & vòng lặp ─────────────────────────────────────────
WIN_W   = 1200
WIN_H   = 800
FPS     = 60

# ── Màu sắc ─────────────────────────────────────────────────────
BG_COLOR     = (25,  25,  35)
WALL_COLOR   = (90,  90,  90)
WALL_EDGE    = (130, 130, 130)
CAR_COLOR    = (30, 144, 255)
WP_COLOR     = (50, 205,  50)
WP_DONE_CLR  = (90,  90,  90)
WP_NEXT_CLR  = (80, 160,  80)
TEXT_COLOR   = (220, 220, 220)
LIDAR_SAFE   = (80, 220, 120)
LIDAR_DANGER = (255, 80,  50)

# ── Cấu hình Lidar ──────────────────────────────────────────────
NUM_RAYS     = 15
LIDAR_FOV    = math.radians(120)   # Góc quét tổng: ±60°
LIDAR_MAX    = 200.0               # Tầm quét tối đa (px)
LIDAR_THRESH = 60.0                # Ngưỡng rủi ro (px)

# ── Cấu hình xe ─────────────────────────────────────────────────
CAR_LENGTH       = 40
CAR_WIDTH        = 25
CAR_MANUAL_SPEED = 80.0              # px/s – tốc độ test thủ công
CAR_MAX_SPEED    = 150.0             # px/s – giới hạn cho AI
CAR_STEER_RATE   = math.radians(90)  # rad/s – tốc độ xoay thủ công
CAR_MAX_STEERING = math.radians(35)  # ±35°
