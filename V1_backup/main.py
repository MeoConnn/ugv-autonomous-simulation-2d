import pygame
import sys
import queue

# Import các module đã tạo
from perception import PerceptionModule
from planner import LocalPlanner
from control import VehicleController

# Hằng số Pygame
WIDTH, HEIGHT = 800, 600
FPS = 60

class Simulation:
    """
    Class khởi tạo và quản lý vòng lặp chính của Pygame.
    Liên kết các module Perception, Planner, Controller lại với nhau.
    """

    def __init__(self):
        """Khởi tạo môi trường đồ hoạ và các thành phần của hệ thống xe."""
        pygame.init()
        self.screen = pygame.display.set_mode((WIDTH, HEIGHT))
        pygame.display.set_caption("2D SITL Autonomous Vehicle Simulation")
        self.clock = pygame.time.Clock()

        # Khởi tạo dữ liệu giao tiếp (Thread-safe queues)
        # Giới hạn kích thước queue = 1 để chỉ lấy dữ liệu mới nhất (tránh độ trễ cũ)
        self.planner_input_queue = queue.Queue(maxsize=1)
        self.planner_output_queue = queue.Queue(maxsize=1)

        # Khởi tạo các Modules
        self.perception = PerceptionModule()
        
        self.planner = LocalPlanner(self.planner_input_queue, self.planner_output_queue)
        self.planner.start() # Khởi động luồng (thread) chạy ngầm
        
        self.controller = VehicleController()

        # Biến trạng thái mô phỏng
        self.running = True
        
        # Giả lập trạng thái của Xe (Trong thực tế sẽ có Class Vehicle riêng)
        self.vehicle_state = {
            'x': WIDTH // 2,
            'y': HEIGHT // 2,
            'yaw': 0.0,
            'v': 0.0
        }
        self.current_trajectory = []

    def handle_events(self):
        """Xử lý các sự kiện chuột, phím bấm của người dùng."""
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                self.running = False
            elif event.type == pygame.MOUSEBUTTONDOWN:
                # Lấy toạ độ chuột làm điểm đến (Goal) mới
                goal_pos = pygame.mouse.get_pos()
                self.planner.set_goal(goal_pos)
                print(f"New goal set at: {goal_pos}")

    def update(self, dt: float):
        """
        Cập nhật trạng thái của tất cả đối tượng trong mỗi khung hình.
        
        Args:
            dt (float): Thời gian trôi qua kể từ khung hình trước (giây).
        """
        # 1. Perception: Đọc dữ liệu môi trường hiện tại
        static_obstacles = [] # TODO: Định nghĩa danh sách các chướng ngại vật
        sensor_data = self.perception.scan_environment(self.vehicle_state, static_obstacles)

        # 2. Gửi dữ liệu mới nhất cho Planner Thread (Xoá dữ liệu cũ nếu hàng đợi đầy)
        data_to_planner = {
            'state': self.vehicle_state,
            'perception': sensor_data,
            # 'goal': ... (Đã xử lý set_goal ở sự kiện)
        }
        
        if self.planner_input_queue.full():
            try: self.planner_input_queue.get_nowait() # Xoá cái cũ
            except queue.Empty: pass
        self.planner_input_queue.put(data_to_planner)

        # 3. Nhận kết quả quỹ đạo từ Planner Thread (nếu có)
        try:
            self.current_trajectory = self.planner_output_queue.get_nowait()
        except queue.Empty:
            # Planner chưa tính xong, cứ chạy với quỹ đạo cũ
            pass

        # 4. Control: Tính toán tín hiệu điều khiển bám theo quỹ đạo
        if self.current_trajectory:
            target_waypoint = self.current_trajectory[0] # Lấy điểm đầu tiên làm ví dụ
            command = self.controller.compute_control_command(self.vehicle_state, target_waypoint, dt)
            
            # TODO: Cập nhật động lực học xe (Vehicle Dynamics) bằng command
            # self.vehicle_state['x'] += ...

    def render(self):
        """Vẽ toàn bộ môi trường và vật thể lên màn hình."""
        self.screen.fill((30, 30, 30))  # Nền tối mờ xám

        # TODO: Vẽ chướng ngại vật
        # TODO: Vẽ Lidar scan
        # TODO: Vẽ quỹ đạo hiện tại (self.current_trajectory)
        
        # Vẽ chiếc xe (Đơn giản là một hình chữ nhật/chấm đỏ)
        pygame.draw.circle(self.screen, (255, 0, 0), (int(self.vehicle_state['x']), int(self.vehicle_state['y'])), 10)

        pygame.display.flip()

    def run(self):
        """Vòng lặp chính của mô phỏng."""
        print("Simulation started. Click on the screen to set a goal.")
        while self.running:
            dt = self.clock.tick(FPS) / 1000.0  # Giữ FPS ổn định và tính Delta Time
            
            self.handle_events()
            self.update(dt)
            self.render()
            
            # FPS ở Title bar để dễ theo dõi
            pygame.display.set_caption(f"2D SITL Autonomous Vehicle | FPS: {self.clock.get_fps():.1f}")

        # Dọn dẹp tài nguyên khi thoát
        self.planner.stop()
        self.planner.join() # Đợi thread đóng hoàn toàn
        pygame.quit()
        sys.exit()

if __name__ == "__main__":
    sim = Simulation()
    sim.run()
