import threading
import time
import queue

class LocalPlanner(threading.Thread):
    """
    Module Planner: Chạy trên một luồng (thread) riêng biệt để không làm 
    chậm (drop FPS) vòng lặp render của Pygame.
    Chịu trách nhiệm tính toán quỹ đạo (trajectory) cục bộ giúp xe tránh vật cản 
    và tiến tới mục tiêu.
    """

    def __init__(self, data_queue: queue.Queue, result_queue: queue.Queue):
        """
        Khởi tạo Local Planner dưới dạng một luồng độc lập.

        Args:
            data_queue (queue.Queue): Hàng đợi để nhận dữ liệu trạng thái xe và Perception từ Main Thread.
            result_queue (queue.Queue): Hàng đợi để gửi kết quả Quỹ đạo (Trajectory) tính được trả về Main Thread.
        """
        super().__init__(daemon=True)  # daemon=True giúp thread tự động đóng khi chương trình chính kết thúc
        self.data_queue = data_queue
        self.result_queue = result_queue
        
        self.running = True
        self.current_goal = None
        
        # Các tham số thuật toán có thể định nghĩa ở đây
        self.planning_rate = 10  # Hz, giới hạn tốc độ chạy của thuật toán (ví dụ: 10 lần/giây)

    def run(self):
        """
        Vòng lặp chính của luồng Planner. 
        Phương thức này sẽ tự động được gọi khi chạy `planner.start()`.
        """
        while self.running:
            start_time = time.time()

            try:
                # Cố gắng lấy dữ liệu mới nhất (không block quá lâu)
                # Dữ liệu có thể bao gồm: (vehicle_state, perception_data, goal)
                sensor_data = self.data_queue.get(timeout=0.01)
                
                # Gọi thuật toán tính toán quỹ đạo (A*, DWA, RRT, v.v.)
                trajectory = self._compute_trajectory(sensor_data)
                
                # Đưa kết quả vào queue trả về để Controller sử dụng
                if not self.result_queue.full():
                    self.result_queue.put(trajectory)
                    
            except queue.Empty:
                # Nếu không có dữ liệu mới, cứ tiếp tục chờ
                pass

            # Đảm bảo luồng chạy ổn định theo định mức (Hz) đã đặt
            elapsed = time.time() - start_time
            sleep_time = max(0, (1.0 / self.planning_rate) - elapsed)
            time.sleep(sleep_time)

    def _compute_trajectory(self, sensor_data: dict) -> list:
        """
        Hàm nội bộ để thực thi thuật toán Local Planning cụ thể.
        
        Args:
            sensor_data (dict): Dictionary chứa 'state' (vị trí xe), 'obstacles' (từ Lidar), 'goal' (đích).

        Returns:
            list: Danh sách các điểm toạ độ [x, y] tạo thành quỹ đạo cục bộ.
        """
        # TODO: Triển khai logic tính toán (VD: Dynamic Window Approach - DWA)
        # Giả lập thuật toán tốn thời gian tính toán
        # time.sleep(0.05) # Tính toán mất 50ms (Nếu chạy main thread sẽ gây giật lag Pygame)
        
        trajectory_skeleton = [] 
        return trajectory_skeleton

    def set_goal(self, goal: tuple):
        """
        Thiết lập toạ độ mục tiêu cho thuật toán.
        
        Args:
            goal (tuple): Toạ độ (x, y) của mục tiêu.
        """
        self.current_goal = goal

    def stop(self):
        """
        Dừng vòng lặp tính toán của luồng Planner một cách an toàn.
        """
        self.running = False
