"""
planner.py - Thuật toán quy hoạch quỹ đạo Vector Field Histogram (VFH).

VFH hoạt động theo 3 bước:
  1. Valley Selection  : Tìm các khe hở an toàn (chuỗi 0.0) trong histogram.
  2. Cost Function     : Chấm điểm từng tia trong khe hở (hướng đích + khoảng hở).
  3. Steering Output   : Quy đổi tia tốt nhất → góc lái thực tế.
"""

import math
from config import CAR_MAX_STEERING, NUM_RAYS


class VFHPlanner:
    """
    Vector Field Histogram Planner.

    Nhận đầu vào:
        histogram  : list[float] – NUM_RAYS giá trị 0.0 (thoáng) / 1.0 (vật cản).
        target_ray : float       – Chỉ số tia hướng về Waypoint (0..NUM_RAYS-1).

    Trả về:
        steer_cmd  : float – Góc lái (rad), kẹp trong [-max_steer, +max_steer].
    """

    MIDDLE_RAY  = (NUM_RAYS - 1) / 2.0   # = 7.0 với 15 tia
    COST_TARGET = 10.0                    # Trọng số hướng đích
    COST_CLEAR  = 50.0                    # Trọng số khoảng hở an toàn

    def __init__(self, max_steer: float = CAR_MAX_STEERING):
        """
        Args:
            max_steer : Góc lái tối đa (rad). Mặc định = CAR_MAX_STEERING từ config.
        """
        self.max_steer = max_steer

    # ════════════════════════════════════════════════════════════
    #  API chính
    # ════════════════════════════════════════════════════════════
    def calculate_steering(self, histogram: list, target_ray: float) -> float:
        """
        Tính góc lái tối ưu để hướng về target_ray mà không va chạm.

        Args:
            histogram  : list[float] có NUM_RAYS phần tử (0.0 = an toàn, 1.0 = vật cản).
            target_ray : float – Chỉ số tia mục tiêu [0, NUM_RAYS-1].

        Returns:
            float: Góc lái (rad) trong [-max_steer, +max_steer].
                   Dương = rẽ phải, Âm = rẽ trái (theo chiều Pygame).
        """
        # ── Bước 1: Valley Selection ─────────────────────────────
        valleys = self._find_valleys(histogram)

        # ── Bước 2: Thoát bẫy cục bộ ────────────────────────────
        if not valleys:
            return self._escape_steer(target_ray)

        # ── Bước 3: Cost Function → tia tốt nhất ────────────────
        best_ray  = self._best_ray_in_valleys(valleys, target_ray)

        # ── Bước 4: Quy đổi tia → góc lái ──────────────────────
        return self._ray_to_steer(best_ray)

    # ════════════════════════════════════════════════════════════
    #  Bước 1 – Valley Selection
    # ════════════════════════════════════════════════════════════
    def _find_valleys(self, histogram: list) -> list:
        """
        Gom các tia liên tiếp có giá trị 0.0 thành danh sách thung lũng.

        Returns:
            list[dict]: Mỗi phần tử là {"start": int, "end": int}
                        chỉ số đầu và cuối (inclusive) của khe hở.
        """
        valleys = []
        n = len(histogram)
        i = 0
        while i < n:
            if histogram[i] == 0.0:
                start = i
                while i < n and histogram[i] == 0.0:
                    i += 1
                valleys.append({"start": start, "end": i - 1})
            else:
                i += 1
        return valleys

    # ════════════════════════════════════════════════════════════
    #  Bước 2 – Cost Function
    # ════════════════════════════════════════════════════════════
    def _best_ray_in_valleys(self, valleys: list, target_ray: float) -> float:
        """
        Duyệt qua mọi tia trong mọi thung lũng, tính tổng chi phí và
        chọn tia có chi phí nhỏ nhất.

        Chi phí mỗi tia ray_idx:
            cost_target    = |ray_idx - target_ray| × COST_TARGET
            dist_to_edge   = min(ray_idx - start, end - ray_idx)
            cost_clearance = COST_CLEAR / (dist_to_edge + 1)
            total          = cost_target + cost_clearance

        Returns:
            float: Chỉ số tia tốt nhất (float để nội suy nếu cần).
        """
        best_ray  = self.MIDDLE_RAY
        best_cost = float("inf")

        for v in valleys:
            start, end = v["start"], v["end"]
            for ray_idx in range(start, end + 1):
                cost_target    = abs(ray_idx - target_ray) * self.COST_TARGET
                dist_to_edge   = min(ray_idx - start, end - ray_idx)
                cost_clearance = self.COST_CLEAR / (dist_to_edge + 1.0)
                total_cost     = cost_target + cost_clearance

                if total_cost < best_cost:
                    best_cost = total_cost
                    best_ray  = float(ray_idx)

        return best_ray

    # ════════════════════════════════════════════════════════════
    #  Bước 3 – Thoát bẫy cục bộ
    # ════════════════════════════════════════════════════════════
    def _escape_steer(self, target_ray: float) -> float:
        """
        Khi histogram toàn 1.0 (không có khe nào), ép xe quay mạnh
        về phía target_ray để thoát khỏi bẫy cục bộ.

        Returns:
            float: +max_steer nếu target ở phải, -max_steer nếu ở trái.
        """
        if target_ray >= self.MIDDLE_RAY:
            return  self.max_steer    # Rẽ phải mạnh
        else:
            return -self.max_steer    # Rẽ trái mạnh

    # ════════════════════════════════════════════════════════════
    #  Bước 4 – Quy đổi tia → góc lái
    # ════════════════════════════════════════════════════════════
    def _ray_to_steer(self, best_ray: float) -> float:
        """
        Chuyển chỉ số tia → góc lái thực tế và kẹp vào [-max_steer, max_steer].

        Công thức:
            steer_ratio = (best_ray - MIDDLE_RAY) / MIDDLE_RAY   ∈ [-1, 1]
            steer_cmd   = steer_ratio × max_steer

        Returns:
            float: Góc lái (rad).
        """
        steer_ratio = (best_ray - self.MIDDLE_RAY) / self.MIDDLE_RAY
        steer_cmd   = steer_ratio * self.max_steer
        return max(-self.max_steer, min(self.max_steer, steer_cmd))

    # ════════════════════════════════════════════════════════════
    #  Tiện ích: tính target_ray từ góc tương đối
    # ════════════════════════════════════════════════════════════
    @staticmethod
    def angle_to_ray(angle_to_target: float, car_theta: float,
                     fov: float = None) -> float:
        """
        Quy đổi góc tuyệt đối đến Waypoint → chỉ số tia Lidar.

        Args:
            angle_to_target : Góc tuyệt đối (rad) từ xe đến Waypoint (atan2).
            car_theta       : Hướng hiện tại của xe (rad).
            fov             : Góc quét Lidar (rad). Mặc định = LIDAR_FOV từ config.

        Returns:
            float: Chỉ số tia [0, NUM_RAYS-1], kẹp nếu nằm ngoài FOV.
        """
        from config import LIDAR_FOV
        if fov is None:
            fov = LIDAR_FOV

        # Góc tương đối trong khung tham chiếu xe (-π, π]
        rel = angle_to_target - car_theta
        rel = (rel + math.pi) % (2 * math.pi) - math.pi

        half_fov = fov / 2.0
        # Ánh xạ tuyến tính [-half_fov, +half_fov] → [0, NUM_RAYS-1]
        ray = (rel + half_fov) / fov * (NUM_RAYS - 1)
        return max(0.0, min(float(NUM_RAYS - 1), ray))
