class PerceptionModule:
    """
    Module Perception: Xử lý dữ liệu mảng Lidar (giả lập 15 tia).
    """

    def __init__(self, ray_count: int = 15):
        """
        Khởi tạo PerceptionModule.

        Args:
            ray_count (int): Số lượng tia quét. Mặc định 15 tia theo yêu cầu.
        """
        self.ray_count = ray_count
        self.min_front_dist = float('inf')

    def binarize(self, distances: list, threshold: float = 60.0) -> list:
        """
        Nhị phân hóa (Binarize) mảng khoảng cách Lidar.
        
        Quy tắc:
        - Không gian an toàn (khoảng cách > threshold): 0.0
        - Có vật cản (khoảng cách <= threshold): 1.0

        Args:
            distances (list): Mảng chứa 15 giá trị khoảng cách (pixel).
            threshold (float): Ngưỡng khoảng cách phát hiện vật cản.

        Returns:
            list: Mảng histogram gồm 15 phần tử (0.0 hoặc 1.0).
        """
        if len(distances) != self.ray_count:
            # Nếu mảng không đủ số lượng, in cảnh báo và bỏ qua (hoặc xử lý tuỳ logic của bạn)
            print(f"[Warning] Perception expected {self.ray_count} rays, got {len(distances)}")
            
        histogram = []
        for dist in distances:
            if dist <= threshold:
                histogram.append(1.0)
            else:
                histogram.append(0.0)
                
        return histogram

    def scan_environment(self, vehicle_state: dict, static_obstacles: list) -> dict:
        """
        Thực hiện một chu kỳ quét Lidar giả lập trong môi trường 2D.
        
        Phương thức này tính toán giao điểm giữa các tia quét (rays) từ vị trí hiện tại
        của xe và các chướng ngại vật trong môi trường để tạo ra mảng dữ liệu khoảng cách.

        Args:
            vehicle_state (dict): Trạng thái hiện tại của xe (ví dụ: {'x': 10, 'y': 20, 'yaw': 0.5}).
            static_obstacles (list): Danh sách các chướng ngại vật tĩnh trên bản đồ.

        Returns:
            dict: Kết quả phân tích dạng {'histogram': list, 'min_front_dist': float, 'raw_distances': list}
        """
        # TODO: Cài đặt thuật toán Ray-casting (bắn tia) từ vị trí xe đến các chướng ngại vật
        # Tạm thời giả lập trả về mảng khoảng cách an toàn (ví dụ: 100.0)
        max_range = 100.0
        distances = [max_range] * self.ray_count
        
        # Gọi hàm process để xử lý logic binarize và min_front_dist
        processed_data = self.process(distances)
        processed_data['raw_distances'] = distances
        
        return processed_data

    def extract_min_front_dist(self, distances: list) -> float:
        """
        Trích xuất giá trị khoảng cách nhỏ nhất của 7 tia trung tâm.
        Phục vụ cho hệ thống phản xạ va chạm khẩn cấp (Emergency Collision Reflex).
        
        Với 15 tia (index 0 đến 14), 7 tia trung tâm nằm từ index 4 đến 10.

        Args:
            distances (list): Mảng chứa 15 giá trị khoảng cách.

        Returns:
            float: Khoảng cách ngắn nhất trong khu vực phía trước mũi xe.
        """
        if len(distances) < 7:
            self.min_front_dist = min(distances) if distances else float('inf')
            return self.min_front_dist
            
        # Lấy 7 tia ở trung tâm
        center_count = 7
        start_idx = (len(distances) - center_count) // 2
        end_idx = start_idx + center_count
        
        center_rays = distances[start_idx:end_idx]
        self.min_front_dist = min(center_rays)
        
        return self.min_front_dist

    def process(self, distances: list, threshold: float = 60.0) -> dict:
        """
        Xử lý toàn bộ luồng dữ liệu của Perception.

        Args:
            distances (list): Mảng khoảng cách quét được từ môi trường.
            threshold (float): Ngưỡng va chạm.

        Returns:
            dict: Kết quả phân tích dạng {'histogram': list, 'min_front_dist': float}
        """
        histogram = self.binarize(distances, threshold)
        min_front_dist = self.extract_min_front_dist(distances)
        
        return {
            'histogram': histogram,
            'min_front_dist': min_front_dist
        }
