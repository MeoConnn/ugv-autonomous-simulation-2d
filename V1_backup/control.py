class VehicleController:
    """
    Module Control: Triển khai thuật toán điều khiển động lực học, 
    ví dụ như Bộ điều khiển tỷ lệ-tích phân-đạo hàm (PID) hoặc Pure Pursuit.
    Dùng để bám theo quỹ đạo (Trajectory Tracking) do Planner cung cấp.
    """

    def __init__(self, kp: float = 1.0, ki: float = 0.0, kd: float = 0.1):
        """
        Khởi tạo các tham số cơ bản cho bộ điều khiển (Ví dụ: PID cho đánh lái).

        Args:
            kp (float): Hệ số tỷ lệ (Proportional).
            ki (float): Hệ số tích phân (Integral).
            kd (float): Hệ số đạo hàm (Derivative).
        """
        self.kp = kp
        self.ki = ki
        self.kd = kd
        
        self.prev_error = 0.0
        self.integral_error = 0.0

    def compute_control_command(self, current_state: dict, target_waypoint: tuple, dt: float) -> dict:
        """
        Tính toán tín hiệu điều khiển (Góc đánh lái, chân ga) dựa trên sai số 
        giữa trạng thái hiện tại và điểm cần đến. Thuật toán này rất nhẹ, 
        nên sẽ được chạy trực tiếp trong Main loop của Pygame.

        Args:
            current_state (dict): Trạng thái hiện tại (Vị trí x, y, góc yaw, vận tốc v).
            target_waypoint (tuple): Toạ độ điểm đến tiếp theo (x, y) thuộc quỹ đạo.
            dt (float): Độ lệch thời gian (Delta time) kể từ lần gọi trước.

        Returns:
            dict: Lệnh điều khiển chứa {'steering_angle': float, 'throttle': float}.
        """
        # TODO: Tính toán sai số (Error) khoảng cách và góc
        # cross_track_error = ...
        # heading_error = ...
        
        # TODO: Tính toán công thức PID
        # p_term = self.kp * error
        # i_term = self.ki * self.integral_error
        # d_term = self.kd * (error - self.prev_error) / dt
        # output = p_term + i_term + d_term
        
        # Giả lập trả về giá trị mặc định
        command = {
            'steering_angle': 0.0,
            'throttle': 0.5
        }
        
        return command

    def reset(self):
        """
        Reset các giá trị tích luỹ (I) và đạo hàm (D) của bộ điều khiển, 
        thường dùng khi xe bị kẹt hoặc chuyển hướng đi mới hoàn toàn.
        """
        self.prev_error = 0.0
        self.integral_error = 0.0
