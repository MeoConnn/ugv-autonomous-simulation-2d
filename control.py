"""
Module Control
Thuật toán điều khiển động lực học (PID, Pure Pursuit, Stanley...)
"""

class PIDController:
    """
    Bộ điều khiển PID cơ bản cho góc lái (Steering) hoặc vận tốc (Throttle).
    """
    def __init__(self, kp: float, ki: float, kd: float):
        """
        Khởi tạo các hệ số Kp, Ki, Kd cho bộ điều khiển PID.
        """
        self.kp = kp
        self.ki = ki
        self.kd = kd
        
        self.prev_error = 0.0
        self.integral = 0.0

    def compute(self, target: float, current: float, dt: float) -> float:
        """
        Tính toán tín hiệu điều khiển dựa trên sai số.
        
        Args:
            target (float): Giá trị mục tiêu (Setpoint).
            current (float): Giá trị thực tế hiện tại.
            dt (float): Delta time (Thời gian trôi qua giữa 2 lần cập nhật).
            
        Returns:
            float: Tín hiệu điều khiển ở đầu ra.
        """
        error = target - current
        self.integral += error * dt
        derivative = (error - self.prev_error) / dt if dt > 0 else 0.0
        
        output = (self.kp * error) + (self.ki * self.integral) + (self.kd * derivative)
        
        self.prev_error = error
        return output

class VehicleController:
    """
    Bộ điều khiển tổng thể của xe (Longitudinal & Lateral Control).
    Ví dụ: Dùng PID cho vận tốc (Longitudinal) và thuật toán bám quỹ đạo cho góc lái (Lateral).
    """
    def __init__(self):
        """Khởi tạo các bộ điều khiển con."""
        # Điều khiển tốc độ (Throttle/Brake)
        self.speed_pid = PIDController(kp=1.0, ki=0.1, kd=0.05)
        
        # Điều khiển góc lái (Steering) - Có thể thay bằng Stanley hoặc Pure Pursuit sau này
        self.steer_pid = PIDController(kp=1.5, ki=0.0, kd=0.1)

    def calculate_commands(self, target_waypoint: tuple, current_state: dict, dt: float) -> tuple:
        """
        Tính toán lệnh ga và vô lăng để bám theo target_waypoint.
        
        Args:
            target_waypoint (tuple): Điểm ảnh (x, y) mục tiêu tiếp theo trên quỹ đạo.
            current_state (dict): Trạng thái hiện tại của xe (x, y, yaw, speed).
            dt (float): Delta time.
            
        Returns:
            tuple: (throttle, steering_angle) - Tín hiệu ga (hoặc phanh) và góc bẻ lái.
        """
        # TODO: Cài đặt logic tính toán sai số góc (cross-track error, heading error)
        # từ waypoint so với tọa độ và hướng (yaw) của xe để đưa vào PID.
        
        throttle = 0.0
        steering_angle = 0.0
        
        return throttle, steering_angle
