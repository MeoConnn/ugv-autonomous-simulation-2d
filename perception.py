"""
perception.py - Module xử lý dữ liệu cảm biến Lidar.
Chuyển đổi mảng khoảng cách thô thành histogram rủi ro phục vụ điều hướng.
"""

from typing import Tuple


class PerceptionModule:
    """
    Xử lý dữ liệu đầu ra từ cụm Lidar 15 tia (-60° → +60°).

    Pipeline:
        distances (15 giá trị px)
            → binarize()
            → risk_histogram (15 giá trị 0.0 / 1.0)
            → min_front_dist  (khoảng cách nhỏ nhất 7 tia giữa)
    """

    # Số tia của cụm Lidar (phải khớp với NUM_RAYS trong main.py)
    NUM_RAYS   : int   = 15
    # Chỉ số tia giữa: tia số 4 → 10 (7 tia, 0-indexed)
    FRONT_SLICE: slice = slice(4, 11)

    def __init__(self, threshold: float = 60.0):
        """
        Args:
            threshold (float): Ngưỡng khoảng cách (px).
                               Tia < threshold → có vật cản (rủi ro = 1.0).
        """
        self.threshold = threshold

        # Cache kết quả frame trước để module khác đọc bất cứ lúc nào
        self.risk_histogram : list  = [0.0] * self.NUM_RAYS
        self.min_front_dist : float = float("inf")

    # ─────────────────────────────────────────────────────────────
    def binarize(
        self,
        distances: list,
        threshold: float | None = None
    ) -> Tuple[list, float]:
        """
        Chuyển mảng khoảng cách Lidar thành histogram rủi ro nhị phân.

        Args:
            distances (list[float]): 15 giá trị khoảng cách (px),
                                     tia 0 = -60°, tia 14 = +60°.
            threshold (float | None): Ghi đè ngưỡng mặc định nếu cần.

        Returns:
            Tuple[list[float], float]:
                - risk_histogram : 15 phần tử, 1.0 = có vật cản, 0.0 = thông thoáng.
                - min_front_dist : khoảng cách nhỏ nhất trong 7 tia chính giữa (px).
                                   Dùng cho logic phanh khẩn cấp.

        Ví dụ:
            >>> pm = PerceptionModule(threshold=60.0)
            >>> hist, d = pm.binarize([200]*15)
            >>> hist   # tất cả tia đều thông thoáng
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        """
        thr = threshold if threshold is not None else self.threshold

        # ── Bước 1: Nhị phân hoá ─────────────────────────────────
        histogram = [
            1.0 if d < thr else 0.0
            for d in distances
        ]

        # ── Bước 2: Khoảng cách nhỏ nhất 7 tia giữa ─────────────
        front_distances = distances[self.FRONT_SLICE]   # tia 4..10
        min_dist = min(front_distances) if front_distances else float("inf")

        # Lưu cache
        self.risk_histogram  = histogram
        self.min_front_dist  = min_dist

        return histogram, min_dist

    # ─────────────────────────────────────────────────────────────
    def danger_level(self) -> str:
        """
        Trả về mức nguy hiểm dạng chuỗi dựa trên min_front_dist.
        Tiện lợi để hiển thị HUD hoặc trigger phanh khẩn cấp.

        Returns:
            str: "CRITICAL" | "WARNING" | "SAFE"
        """
        d = self.min_front_dist
        if d < self.threshold * 0.5:
            return "CRITICAL"
        elif d < self.threshold:
            return "WARNING"
        return "SAFE"
