"""
environment.py - Bản đồ hầm mỏ và danh sách Waypoints.

Thiết kế zigzag mới: 4 biên + 3 vật cản nhỏ (trên - dưới - trên).
"""

import pygame


def create_walls() -> list:
    """
    Trả về danh sách pygame.Rect là các bức tường của bản đồ.
    Gọi hàm này SAU KHI pygame.init() đã được gọi.
    """
    return [
        # ── 4 Biên ngoài ────────────────────────────────────────
        pygame.Rect(   0,   0, 1200,  20),   # trên
        pygame.Rect(   0, 780, 1200,  20),   # dưới
        pygame.Rect(   0,   0,   20, 800),   # trái
        pygame.Rect(1180,   0,   20, 800),   # phải

        # ── Cục 1: Nhô từ viền TRÊN xuống (x=300..400) ──────────
        # Chiều cao 500px, để lại khe hở 260px ở dưới (y=520..780)
        pygame.Rect(300, 20, 100, 500),

        # ── Cục 2: Nhô từ viền DƯỚI lên (x=600..700) ────────────
        # Chiều cao 480px, để lại khe hở 280px ở trên (y=20..300)
        pygame.Rect(600, 300, 100, 480),

        # ── Cục 3: Nhô từ viền TRÊN xuống (x=900..1000) ─────────
        # Chiều cao 500px, để lại khe hở 260px ở dưới (y=520..780)
        pygame.Rect(900, 20, 100, 500),
    ]


# Tuyến Waypoints luồn lách qua 3 khe hở (khoảng 6 điểm)
WAYPOINTS = [
    ( 100, 400),   # WP1 – Xuất phát (trái, giữa)
    ( 350, 650),   # WP2 – Luồn qua dưới Cục 1
    ( 500, 400),   # WP3 – Đi chéo lên giữa Cục 1 và Cục 2
    ( 650, 150),   # WP4 – Luồn qua trên Cục 2
    ( 800, 400),   # WP5 – Đi chéo xuống giữa Cục 2 và Cục 3
    ( 950, 650),   # WP6 – Luồn qua dưới Cục 3
    (1080, 400),   # WP7 – Đích cuối (đã dời lùi lại cách viền phải 100px để có khoảng trống phanh)
]

import random

def generate_rock_polygons(walls: list, jitter: int = 8, step: int = 20) -> list:
    """Sinh ra đa giác gồ ghề bám theo viền các bức tường để kết xuất đồ hoạ."""
    polygons = []
    # Seed cố định để mỏm đá không bị đổi hình dáng mỗi lần chạy lại
    random.seed(42)
    
    for wall in walls:
        points = []
        # Cạnh trên (trái -> phải)
        for x in range(wall.left, wall.right, step):
            points.append((x + random.randint(-jitter, jitter), wall.top + random.randint(-jitter, jitter)))
        points.append((wall.right + random.randint(-jitter, jitter), wall.top + random.randint(-jitter, jitter)))
        
        # Cạnh phải (trên -> xuống)
        for y in range(wall.top, wall.bottom, step):
            points.append((wall.right + random.randint(-jitter, jitter), y + random.randint(-jitter, jitter)))
        points.append((wall.right + random.randint(-jitter, jitter), wall.bottom + random.randint(-jitter, jitter)))
        
        # Cạnh dưới (phải -> trái)
        for x in range(wall.right, wall.left, -step):
            points.append((x + random.randint(-jitter, jitter), wall.bottom + random.randint(-jitter, jitter)))
        points.append((wall.left + random.randint(-jitter, jitter), wall.bottom + random.randint(-jitter, jitter)))
        
        # Cạnh trái (xuống -> trên)
        for y in range(wall.bottom, wall.top, -step):
            points.append((wall.left + random.randint(-jitter, jitter), y + random.randint(-jitter, jitter)))
        points.append((wall.left + random.randint(-jitter, jitter), wall.top + random.randint(-jitter, jitter)))
        
        polygons.append(points)
        
    return polygons
