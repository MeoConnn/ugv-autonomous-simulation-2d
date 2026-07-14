"""
pid.py - Bộ điều khiển PID cho chân ga xe tự hành.

Quy ước dấu (quan trọng):
    error = current_value - setpoint

    Ví dụ với setpoint = 120 px (khoảng cách an toàn):
      ┌─────────────────────────────────────────────────────────┐
      │ min_front = 200 → error = +80 → output > 0 → TIẾN ✓   │
      │ min_front = 120 → error =   0 → output = 0 → GIỮ  ✓   │
      │ min_front =  50 → error = -70 → output < 0 → PHANH ✓  │
      └─────────────────────────────────────────────────────────┘

Anti-windup: Reset tích phân khi sai số đổi dấu để tránh quán tính I.
Clamp đầu ra: [min_out, max_out] để giới hạn ga/phanh vật lý.
"""


class PIDController:
    """
    Bộ điều khiển tỉ lệ - tích phân - vi phân (PID).

    Sơ đồ:
        error  = current_value - setpoint
        P      = Kp × error
        I      = Ki × ∑(error × dt)   [có anti-windup đổi dấu]
        D      = Kd × Δerror / dt
        output = clip(P + I + D,  min_out, max_out)
    """

    def __init__(self,
                 kp: float, ki: float, kd: float,
                 min_out: float = -40.0,
                 max_out: float = 100.0,
                 integral_limit: float = 60.0):
        """
        Args:
            kp, ki, kd     : Hệ số tỉ lệ, tích phân, vi phân.
            min_out        : Giới hạn dưới đầu ra (phanh / lùi).
            max_out        : Giới hạn trên đầu ra (ga tiến).
            integral_limit : Giới hạn tích luỹ I (chống windup cứng).
        """
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.min_out       = min_out
        self.max_out       = max_out
        self.integral_limit = integral_limit

        self._integral   = 0.0
        self._prev_error = 0.0

    # ────────────────────────────────────────────────────────────
    def compute(self, current_value: float, setpoint: float,
                dt: float) -> float:
        """
        Tính đầu ra PID cho một bước thời gian.

        Args:
            current_value : Giá trị đo được (ví dụ: min_front_dist).
            setpoint      : Giá trị mục tiêu (ví dụ: 120.0 px).
            dt            : Delta time (giây, phải > 0).

        Returns:
            float: Tín hiệu điều khiển (throttle) trong [min_out, max_out].
        """
        if dt <= 0:
            return 0.0

        # Quy ước: error dương → cần đạp ga thêm
        error = current_value - setpoint

        # ── Anti-windup: Đổi dấu error → reset tích phân ────────
        if (error > 0) != (self._prev_error > 0):   # dấu vừa đổi
            self._integral = 0.0

        # ── Thành phần I (giới hạn cứng) ────────────────────────
        self._integral = max(-self.integral_limit,
                             min(self.integral_limit,
                                 self._integral + error * dt))

        # ── Thành phần D ─────────────────────────────────────────
        d_term = self.kd * (error - self._prev_error) / dt
        self._prev_error = error

        # ── Tổng hợp và kẹp đầu ra ──────────────────────────────
        raw = self.kp * error + self.ki * self._integral + d_term
        return max(self.min_out, min(self.max_out, raw))

    # ────────────────────────────────────────────────────────────
    def reset(self):
        """
        Đặt lại toàn bộ trạng thái bộ nhớ.
        Gọi khi: chuyển waypoint, kích hoạt chế độ lùi, hoặc khởi động lại.
        """
        self._integral   = 0.0
        self._prev_error = 0.0
