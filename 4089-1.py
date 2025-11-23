import cv2
import requests
import numpy as np
import time
import os
import serial
import serial.tools.list_ports
from datetime import datetime
from ultralytics import YOLO
import json


class ESP32CamArduinoTracker:
    def __init__(self, esp32_ip, arduino_port="COM7", baud_rate=9600):
        # 清理IP地址
        self.esp32_ip = self.clean_ip_input(esp32_ip)
        print(f"📍 ESP32-CAM IP: {self.esp32_ip}")

        # ESP32-CAM API端點
        self.frame_url = f"http://{self.esp32_ip}/frame"
        self.photo_url = f"http://{self.esp32_ip}/photo"
        self.status_url = f"http://{self.esp32_ip}/status"

        # Arduino串口配置
        self.arduino_port = arduino_port
        self.baud_rate = baud_rate
        self.arduino = None

        # 🔄 保留180度旋转功能
        self.rotate_image = True
        self.rotation_method = "flip"
        print("📷 Image rotation: ENABLED (180°)")

        # 🎯 中心保持功能配置
        self.center_keep_enabled = True
        self.center_tolerance = 50
        self.center_x_target = None
        self.center_y_target = None
        self.tracking_smoothness = 0.3
        self.last_valid_center_x = None
        self.last_valid_center_y = None
        self.center_lock_active = False

        # 🔍 新增：主动搜索功能配置
        self.search_enabled = True  # 启用主动搜索
        self.search_mode = "scan"  # 搜索模式: "scan"(扫描) 或 "spiral"(螺旋)
        self.frames_without_detection = 0  # 未检测到人的帧数
        self.search_trigger_frames = 10  # 多少帧未检测后触发搜索
        self.search_active = False  # 搜索状态
        self.search_step = 0  # 搜索步骤计数

        # 扫描模式参数
        self.scan_pan_positions = [90, 60, 120, 45, 135, 30, 150, 90]  # 水平扫描位置
        self.scan_tilt_positions = [90, 75, 105, 60, 120]  # 垂直扫描位置
        self.current_scan_index = 0
        self.scan_pattern = "horizontal_first"  # "horizontal_first" 或 "vertical_first"

        # 螺旋搜索参数
        self.spiral_radius = 0
        self.spiral_angle = 0
        self.spiral_max_radius = 45

        print("🔍 Active search mode: ENABLED - Camera will search for people")

        # 載入YOLOv8模型
        print("🤖 Loading YOLOv8 model...")
        try:
            self.model = YOLO('yolov8n.pt')
            print("✅ YOLOv8 model loaded successfully")
        except Exception as e:
            print(f"❌ YOLOv8 model loading failed: {e}")
            self.model = None

        # 統計變量
        self.frame_count = 0
        self.detection_count = 0
        self.servo_commands = 0
        self.search_commands = 0
        self.tracking_active = False

        # 30秒照片保存
        self.last_photo_save = time.time()
        self.photo_save_interval = 30
        self.photo_dir = "saved_photos"
        self.create_photo_directory()

        # Arduino连接
        self.connect_arduino()

    def clean_ip_input(self, ip_input):
        """清理IP地址輸入"""
        ip_input = ip_input.strip()
        if ip_input.startswith('http://'):
            ip_input = ip_input[7:]
        elif ip_input.startswith('https://'):
            ip_input = ip_input[8:]
        return ip_input.rstrip('/')

    def create_photo_directory(self):
        """創建照片保存目錄"""
        if not os.path.exists(self.photo_dir):
            os.makedirs(self.photo_dir)
            print(f"📁 Created photo directory: {self.photo_dir}")

    def connect_arduino(self):
        """连接Arduino串口"""
        try:
            print(f"🔌 Connecting to Arduino: {self.arduino_port} @ {self.baud_rate}")
            self.arduino = serial.Serial(self.arduino_port, self.baud_rate, timeout=2)
            time.sleep(3)

            self.send_arduino_command("STATUS")
            time.sleep(1)

            if self.arduino.in_waiting > 0:
                response = self.arduino.readline().decode().strip()
                print(f"📡 Arduino response: {response}")
                print("✅ Arduino serial connection successful")
                return True
            else:
                print("⚠️ Arduino no response, but port opened")
                return True
        except Exception as e:
            print(f"❌ Arduino connection failed: {e}")
            print("💡 TIP: Close Arduino IDE Serial Monitor if port is in use")
            print("⚠️ Continuing without Arduino (ESP32-CAM only mode)")
            self.arduino = None
            return False

    def send_arduino_command(self, command):
        """发送命令到Arduino"""
        if self.arduino is None:
            return False

        try:
            command = command.strip()
            if not command:
                return False

            self.arduino.write((command + '\n').encode())
            self.arduino.flush()
            time.sleep(0.08)
            return True
        except Exception as e:
            print(f"❌ Arduino command send failed: {e}")
            return False

    def test_esp32_connection(self):
        """測試ESP32-CAM連接"""
        try:
            response = requests.get(self.status_url, timeout=5)
            if response.status_code == 200:
                print("✅ ESP32-CAM connection successful")
                try:
                    status = response.json()
                    print(f"📊 Camera: {'Ready' if status.get('camera_ready', False) else 'Error'}")
                    print(f"📡 Requests: {status.get('requests', 0)}")
                except:
                    pass
                return True
            else:
                print(f"❌ HTTP error: {response.status_code}")
                return False
        except Exception as e:
            print(f"❌ ESP32-CAM connection failed: {e}")
            return False

    def get_frame(self):
        """獲取攝像頭幀 - 支持180度旋转"""
        try:
            response = requests.get(self.frame_url, timeout=5)
            if response.status_code == 200:
                image_data = np.frombuffer(response.content, dtype=np.uint8)
                frame = cv2.imdecode(image_data, cv2.IMREAD_COLOR)

                if frame is not None and self.rotate_image:
                    if self.rotation_method == "flip":
                        frame = cv2.flip(frame, -1)
                    elif self.rotation_method == "rotate":
                        frame = cv2.rotate(frame, cv2.ROTATE_180)

                return frame
            return None
        except Exception as e:
            print(f"❌ Get frame failed: {e}")
            return None

    def detect_and_track(self, frame):
        """简化版YOLOv8人体检测 - 增加中心保持可视化"""
        if self.model is None:
            return frame, []

        try:
            results = self.model(frame, classes=[0], verbose=False)

            raw_detections = 0
            for result in results:
                if result.boxes is not None:
                    raw_detections += len(result.boxes)

            print(f"🎯 Raw detections found: {raw_detections}")

            detections = []
            annotated_frame = frame.copy()
            frame_height, frame_width = frame.shape[:2]

            # 绘制中心目标区域
            if self.center_keep_enabled:
                center_x = frame_width // 2
                center_y = frame_height // 2

                cv2.line(annotated_frame, (center_x - 30, center_y), (center_x + 30, center_y), (0, 255, 255), 2)
                cv2.line(annotated_frame, (center_x, center_y - 30), (center_x, center_y + 30), (0, 255, 255), 2)
                cv2.circle(annotated_frame, (center_x, center_y), self.center_tolerance, (0, 255, 255), 2)
                cv2.putText(annotated_frame, "CENTER TARGET", (center_x - 60, center_y - 40),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)

            for result in results:
                boxes = result.boxes
                if boxes is not None and len(boxes) > 0:
                    for box in boxes:
                        try:
                            coords = box.xyxy[0].cpu().numpy()
                            conf = float(box.conf[0].cpu().numpy())

                            print(f"   🔍 Detection: conf={conf:.3f}, coords={coords}")

                            if len(coords) >= 4 and conf > 0.6:
                                x1, y1, x2, y2 = int(coords[0]), int(coords[1]), int(coords[2]), int(coords[3])

                                print(f"      📐 Coordinates: ({x1}, {y1}) to ({x2}, {y2})")

                                if x2 > x1 and y2 > y1:
                                    center_x_person = int((x1 + x2) / 2)
                                    center_y_person = int((y1 + y2) / 2)

                                    if self.center_keep_enabled:
                                        target_center_x = frame_width // 2
                                        target_center_y = frame_height // 2
                                        distance_from_center = ((center_x_person - target_center_x) ** 2 + (
                                                center_y_person - target_center_y) ** 2) ** 0.5

                                        if distance_from_center <= self.center_tolerance:
                                            box_color = (0, 255, 0)
                                            status = "CENTERED"
                                        else:
                                            box_color = (0, 165, 255)
                                            status = "MOVING TO CENTER"
                                    else:
                                        box_color = (0, 255, 0)
                                        status = ""

                                    cv2.rectangle(annotated_frame, (x1, y1), (x2, y2), box_color, 2)
                                    cv2.circle(annotated_frame, (center_x_person, center_y_person), 8, (0, 0, 255), -1)

                                    if self.center_keep_enabled:
                                        target_center_x = frame_width // 2
                                        target_center_y = frame_height // 2
                                        cv2.arrowedLine(annotated_frame, (center_x_person, center_y_person),
                                                        (target_center_x, target_center_y), (255, 0, 255), 2)

                                        distance = int(distance_from_center)
                                        cv2.putText(annotated_frame, f"Dist: {distance}px", (x1, y2 + 20),
                                                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, box_color, 1)

                                    label = f"Person {conf:.2f} {status}"
                                    cv2.putText(annotated_frame, label, (x1, y1 - 10),
                                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, box_color, 2)

                                    detections.append({
                                        'center_x': center_x_person,
                                        'center_y': center_y_person,
                                        'confidence': conf,
                                        'bbox': [x1, y1, x2, y2],
                                        'rotated': self.rotate_image
                                    })

                                    print(
                                        f"      ✅ VALID: Person at ({center_x_person}, {center_y_person}), conf={conf:.3f}")

                        except Exception as e:
                            print(f"      ❌ Error processing detection: {e}")
                            continue

            print(f"✅ Final detections: {len(detections)}")
            return annotated_frame, detections

        except Exception as e:
            print(f"❌ YOLOv8 detection failed: {e}")
            return frame, []

    def perform_active_search(self):
        """🔍 主动搜索模式 - 两个舵机都运动"""
        if not self.arduino:
            return False

        if self.search_mode == "scan":
            return self.scan_search()
        elif self.search_mode == "spiral":
            return self.spiral_search()
        else:
            return self.scan_search()

    def scan_search(self):
        """🔍 扫描搜索 - 水平和垂直都移动"""
        # 水平优先模式：先扫描整个水平范围，再改变垂直角度
        if self.scan_pattern == "horizontal_first":
            # 获取当前扫描位置
            pan_index = self.current_scan_index % len(self.scan_pan_positions)
            tilt_index = (self.current_scan_index // len(self.scan_pan_positions)) % len(self.scan_tilt_positions)

            pan_angle = self.scan_pan_positions[pan_index]
            tilt_angle = self.scan_tilt_positions[tilt_index]

        # 垂直优先模式：先扫描整个垂直范围，再改变水平角度
        else:
            tilt_index = self.current_scan_index % len(self.scan_tilt_positions)
            pan_index = (self.current_scan_index // len(self.scan_tilt_positions)) % len(self.scan_pan_positions)

            pan_angle = self.scan_pan_positions[pan_index]
            tilt_angle = self.scan_tilt_positions[tilt_index]

        # 发送搜索命令
        command = f"MOVE:{pan_angle},{tilt_angle},0.0"

        if self.send_arduino_command(command):
            self.search_commands += 1
            self.current_scan_index += 1

            # 重置扫描索引
            if self.current_scan_index >= len(self.scan_pan_positions) * len(self.scan_tilt_positions):
                self.current_scan_index = 0
                print("🔄 Scan cycle completed, restarting from beginning")

            print(f"🔍 Scanning: Pan={pan_angle}° Tilt={tilt_angle}° (Step {self.search_step})")
            self.search_step += 1
            return True

        return False

    def spiral_search(self):
        """🔍 螺旋搜索 - 从中心向外螺旋扫描"""
        # 螺旋搜索算法：从中心开始，逐渐扩大半径
        center_pan = 90
        center_tilt = 90

        # 计算螺旋坐标
        pan_offset = int(self.spiral_radius * np.cos(np.radians(self.spiral_angle)))
        tilt_offset = int(self.spiral_radius * np.sin(np.radians(self.spiral_angle)))

        pan_angle = center_pan + pan_offset
        tilt_angle = center_tilt + tilt_offset

        # 角度限制
        pan_angle = max(30, min(150, pan_angle))
        tilt_angle = max(60, min(120, tilt_angle))

        # 发送命令
        command = f"MOVE:{pan_angle},{tilt_angle},0.0"

        if self.send_arduino_command(command):
            self.search_commands += 1
            print(
                f"🌀 Spiral search: Pan={pan_angle}° Tilt={tilt_angle}° (r={self.spiral_radius:.0f}, θ={self.spiral_angle}°)")

            # 更新螺旋参数
            self.spiral_angle += 30  # 每次转30度
            if self.spiral_angle >= 360:
                self.spiral_angle = 0
                self.spiral_radius += 10  # 增加半径

                if self.spiral_radius > self.spiral_max_radius:
                    self.spiral_radius = 0  # 重新开始
                    print("🔄 Spiral cycle completed, restarting")

            self.search_step += 1
            return True

        return False

    def check_and_trigger_search(self, detections):
        """检查是否需要触发主动搜索"""
        if not self.search_enabled or not self.arduino:
            return

        if len(detections) == 0:
            self.frames_without_detection += 1

            # 触发搜索
            if self.frames_without_detection >= self.search_trigger_frames:
                if not self.search_active:
                    print(f"🔍 No person detected for {self.frames_without_detection} frames")
                    print(f"🔍 Activating active search mode: {self.search_mode}")
                    self.search_active = True
                    self.search_step = 0

                # 执行搜索
                self.perform_active_search()
        else:
            # 检测到人，停止搜索
            if self.search_active:
                print("✅ Person found! Deactivating search mode")
                self.search_active = False
                self.search_step = 0
                self.spiral_radius = 0
                self.spiral_angle = 0

            self.frames_without_detection = 0

    def control_servo(self, detections, frame_width, frame_height):
        """Arduino舵机控制 - 中心保持功能"""
        if not detections or self.arduino is None:
            return False

        if self.center_x_target is None:
            self.center_x_target = frame_width // 2
            self.center_y_target = frame_height // 2
            print(f"🎯 Center target set: ({self.center_x_target}, {self.center_y_target})")

        best_detection = max(detections, key=lambda x: x['confidence'])

        current_x = best_detection['center_x']
        current_y = best_detection['center_y']
        confidence = best_detection['confidence']

        if self.center_keep_enabled:
            x_error = current_x - self.center_x_target
            y_error = current_y - self.center_y_target

            print(f"🎯 Position error: X={x_error:+.0f}px, Y={y_error:+.0f}px")

            if abs(x_error) <= self.center_tolerance and abs(y_error) <= self.center_tolerance:
                if not self.center_lock_active:
                    print("✅ Person centered! Activating center lock mode")
                    self.center_lock_active = True
                return self.fine_adjust_center(x_error, y_error, confidence)
            else:
                self.center_lock_active = False
                return self.move_person_to_center(x_error, y_error, confidence, frame_width, frame_height)
        else:
            return self.original_servo_control(best_detection, frame_width, frame_height)

    def move_person_to_center(self, x_error, y_error, confidence, frame_width, frame_height):
        """Calculate new servo angles based on error and apply smooth adjustment."""
        x_move_strength = min(abs(x_error) / (frame_width / 2), 1.0) * self.tracking_smoothness
        y_move_strength = min(abs(y_error) / (frame_height / 2), 1.0) * self.tracking_smoothness

        pan_adjustment = -x_error / (frame_width / 2) * 45 * x_move_strength
        tilt_adjustment = y_error / (frame_height / 2) * 30 * y_move_strength

        pan_angle = int(90 + pan_adjustment)
        tilt_angle = int(90 + tilt_adjustment)

        pan_angle = max(0, min(180, pan_angle))
        tilt_angle = max(30, min(150, tilt_angle))

        command = f"MOVE:{pan_angle},{tilt_angle},{confidence:.2f}"

        if self.send_arduino_command(command):
            self.servo_commands += 1
            move_direction = self.get_move_direction(x_error, y_error)
            print(
                f"🎮 Centering: Pan={pan_angle}° Tilt={tilt_angle}° {move_direction} (Err: {x_error:+.0f},{y_error:+.0f})")

            self.last_valid_center_x = self.center_x_target + x_error  # ✅ 正确

            self.last_valid_center_y = self.center_y_target + y_error  # ✅ 正确

            self.tracking_active = True
            return True

        return False

    def fine_adjust_center(self, x_error, y_error, confidence):
        """Fine-tuning the center position"""
        fine_pan_adj = -x_error * 0.1
        fine_tilt_adj = y_error * 0.1

        pan_angle = int(90 + fine_pan_adj)
        tilt_angle = int(90 + fine_tilt_adj)

        pan_angle = max(45, min(135, pan_angle))
        tilt_angle = max(60, min(120, tilt_angle))

        command = f"MOVE:{pan_angle},{tilt_angle},{confidence:.2f}"

        if self.send_arduino_command(command):
            self.servo_commands += 1
            print(f"🔒 Fine adjust: Pan={pan_angle}° Tilt={tilt_angle}° (Fine: {x_error:+.1f},{y_error:+.1f})")
            return True

        return False

    def get_move_direction(self, x_error, y_error):
        """获取移动方向描述"""
        h_dir = "←Left" if x_error > 0 else "Right→" if x_error < 0 else "Center"
        v_dir = "↑Up" if y_error > 0 else "Down↓" if y_error < 0 else "Center"
        return f"{h_dir} {v_dir}"

    def original_servo_control(self, best_detection, frame_width, frame_height):
        """原始的舵机控制方式"""
        center_x = best_detection['center_x']
        center_y = best_detection['center_y']
        confidence = best_detection['confidence']

        pan_offset = (center_x - frame_width / 2) / (frame_width / 2)
        tilt_offset = (center_y - frame_height / 2) / (frame_height / 2)

        pan_angle = int(90 + pan_offset * 45)
        tilt_angle = int(90 - tilt_offset * 30)

        pan_angle = max(0, min(180, pan_angle))
        tilt_angle = max(30, min(150, tilt_angle))

        command = f"MOVE:{pan_angle},{tilt_angle},{confidence:.2f}"

        if self.send_arduino_command(command):
            self.servo_commands += 1
            print(f"🎮 Servo: Pan={pan_angle}° Tilt={tilt_angle}° Conf={confidence:.2f}")
            return True

        return False

    def read_arduino_response(self):
        """读取Arduino响应"""
        if self.arduino and self.arduino.in_waiting > 0:
            try:
                response = self.arduino.readline().decode().strip()
                if response:
                    print(f"🤖 Arduino: {response}")
                    return response
            except Exception as e:
                pass
        return None

    def toggle_search_mode(self):
        """切换搜索模式"""
        if self.search_mode == "scan":
            self.search_mode = "spiral"
        else:
            self.search_mode = "scan"
        print(f"🔍 Search mode: {self.search_mode}")
        return self.search_mode

    def toggle_scan_pattern(self):
        """切换扫描模式"""
        if self.scan_pattern == "horizontal_first":
            self.scan_pattern = "vertical_first"
        else:
            self.scan_pattern = "horizontal_first"
        print(f"🔍 Scan pattern: {self.scan_pattern}")
        return self.scan_pattern

    def run_tracking(self):
        """运行YOLOv8追踪系统 - 增加主动搜索功能"""
        print("\n🎯 ESP32-CAM + Arduino Human Tracking System")
        print("📷 Image Rotation: ENABLED (180°)")
        print("🎯 Center Keep Mode: ENABLED")
        print("🔍 Active Search Mode: ENABLED - Camera searches for people")
        print("=" * 60)
        print("System Config:")
        print(f"   ESP32-CAM: {self.esp32_ip}")
        print(f"   Arduino: {self.arduino_port if self.arduino else 'DISABLED'}")
        print(f"   Center keep: {'✅ ON' if self.center_keep_enabled else '❌ OFF'}")
        print(f"   Center tolerance: {self.center_tolerance}px")
        print(f"   Active search: {'✅ ON' if self.search_enabled else '❌ OFF'}")
        print(f"   Search mode: {self.search_mode}")
        print(f"   Search trigger: {self.search_trigger_frames} frames")
        print(f"   Tracking smoothness: {self.tracking_smoothness}")
        print("=" * 60)
        print("Controls:")
        print("  'q' - Exit")
        print("  's' - Save image")
        print("  'c' - Center servos")
        print("  't' - Test servos")
        print("  'k' - Toggle center keep")
        print("  'a' - Toggle active search")  # 新增
        print("  'x' - Toggle search mode (scan/spiral)")  # 新增
        print("  'z' - Toggle scan pattern (H/V first)")  # 新增
        print("  'n' - Trigger search now")  # 新增
        print("  '+/-' - Adjust center tolerance")
        print("  'f' - Adjust smoothness")
        print("  'r' - Toggle rotation")
        print("=" * 60)

        if not self.test_esp32_connection():
            print("❌ ESP32-CAM connection failed")
            return

        print("▶️ Starting tracking loop with active search...")

        if self.arduino:
            self.send_arduino_command("INIT")
            time.sleep(1)

        consecutive_failures = 0
        max_failures = 5

        try:
            while True:
                loop_start = time.time()

                frame = self.get_frame()

                if frame is not None:
                    consecutive_failures = 0
                    frame_height, frame_width = frame.shape[:2]

                    annotated_frame, detections = self.detect_and_track(frame)

                    # 🔍 检查并触发主动搜索
                    self.check_and_trigger_search(detections)

                    if detections:
                        self.control_servo(detections, frame_width, frame_height)
                        self.detection_count += 1
                        status_text = f"TRACKING: {len(detections)} person(s)"
                        status_color = (0, 255, 0)
                    else:
                        if self.search_active:
                            status_text = f"ACTIVE SEARCH: {self.search_mode.upper()} (Step {self.search_step})"
                            status_color = (255, 165, 0)  # 橙色
                        else:
                            status_text = f"SEARCHING... ({self.frames_without_detection}/{self.search_trigger_frames})"
                            status_color = (0, 255, 255)
                        self.tracking_active = False

                    # 显示中心保持状态
                    if self.center_keep_enabled and detections:
                        if self.center_lock_active:
                            center_status = "CENTER LOCKED"
                            center_color = (0, 255, 0)
                        else:
                            center_status = "CENTERING..."
                            center_color = (0, 255, 255)

                        cv2.putText(annotated_frame, center_status, (10, frame_height - 150),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, center_color, 2)

                    # 显示主状态
                    cv2.putText(annotated_frame, status_text, (10, frame_height - 120),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.8, status_color, 2)

                    # 显示统计
                    stats_text = f"Frame:{self.frame_count} Det:{self.detection_count} Servo:{self.servo_commands} Search:{self.search_commands}"
                    cv2.putText(annotated_frame, stats_text, (10, 30),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2)

                    # 显示搜索信息
                    search_info = f"Search: {'ON' if self.search_enabled else 'OFF'} | Mode: {self.search_mode} | Pattern: {self.scan_pattern}"
                    cv2.putText(annotated_frame, search_info, (10, 60),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 200, 0), 1)

                    # 显示中心保持参数
                    center_info = f"Center: {'ON' if self.center_keep_enabled else 'OFF'} | Tolerance: {self.center_tolerance}px | Smooth: {self.tracking_smoothness}"
                    cv2.putText(annotated_frame, center_info, (10, 85),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)

                    # 显示连接状态
                    esp32_status = f"ESP32: {self.esp32_ip}"
                    arduino_status = f"Arduino: {self.arduino_port if self.arduino else 'DISABLED'}"
                    cv2.putText(annotated_frame, esp32_status, (10, 110),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 0), 1)
                    cv2.putText(annotated_frame, arduino_status, (10, frame_height - 90),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 0), 1)

                    # 显示FPS
                    fps = 1.0 / (time.time() - loop_start) if time.time() > loop_start else 0
                    fps_text = f"FPS: {fps:.1f}"
                    cv2.putText(annotated_frame, fps_text, (10, frame_height - 60),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)

                    cv2.imshow('ESP32-CAM Human Tracking - Active Search Mode', annotated_frame)
                    self.frame_count += 1

                    # 处理按键
                    key = cv2.waitKey(1) & 0xFF
                    if key == ord('q'):
                        print("👋 User exit")
                        break
                    elif key == ord('s'):
                        filename = f"detection_{int(time.time())}.jpg"
                        cv2.imwrite(filename, annotated_frame)
                        print(f"💾 Saved: {filename}")
                    elif key == ord('c') and self.arduino:
                        self.send_arduino_command("CENTER")
                        self.search_active = False
                        self.frames_without_detection = 0
                        print("🏠 Servos centered, search reset")
                    elif key == ord('t') and self.arduino:
                        self.send_arduino_command("TEST")
                        print("🧪 Testing servos")
                    elif key == ord('k'):
                        self.center_keep_enabled = not self.center_keep_enabled
                        print(f"🎯 Center keep: {'ON' if self.center_keep_enabled else 'OFF'}")
                        if not self.center_keep_enabled:
                            self.center_lock_active = False
                    elif key == ord('a'):
                        self.search_enabled = not self.search_enabled
                        if not self.search_enabled:
                            self.search_active = False
                            self.frames_without_detection = 0
                        print(f"🔍 Active search: {'ON' if self.search_enabled else 'OFF'}")
                    elif key == ord('x'):
                        self.toggle_search_mode()
                        self.search_step = 0
                        self.spiral_radius = 0
                        self.spiral_angle = 0
                        self.current_scan_index = 0
                    elif key == ord('z'):
                        self.toggle_scan_pattern()
                        self.current_scan_index = 0
                    elif key == ord('n') and self.arduino:
                        print("🔍 Manual search trigger")
                        self.search_active = True
                        self.search_step = 0
                        self.frames_without_detection = self.search_trigger_frames
                    elif key == ord('+') or key == ord('='):
                        self.center_tolerance = min(self.center_tolerance + 10, 100)
                        print(f"🎯 Tolerance: {self.center_tolerance}px")
                    elif key == ord('-'):
                        self.center_tolerance = max(self.center_tolerance - 10, 20)
                        print(f"🎯 Tolerance: {self.center_tolerance}px")
                    elif key == ord('f'):
                        smoothness_values = [0.1, 0.3, 0.5, 0.7, 1.0]
                        current_index = smoothness_values.index(
                            self.tracking_smoothness) if self.tracking_smoothness in smoothness_values else 1
                        next_index = (current_index + 1) % len(smoothness_values)
                        self.tracking_smoothness = smoothness_values[next_index]
                        print(f"🎯 Smoothness: {self.tracking_smoothness}")
                    elif key == ord('r'):
                        self.rotate_image = not self.rotate_image
                        print(f"🔄 Rotation: {'ON' if self.rotate_image else 'OFF'}")

                else:
                    consecutive_failures += 1
                    print(f"❌ Frame failed ({consecutive_failures}/{max_failures})")
                    if consecutive_failures >= max_failures:
                        break

                self.save_timed_photo()

                if self.arduino:
                    self.read_arduino_response()

                elapsed = time.time() - loop_start
                if elapsed < 0.5:
                    time.sleep(0.5 - elapsed)

        except KeyboardInterrupt:
            print("\n👋 Program interrupted")

        finally:
            self.cleanup()

    def save_timed_photo(self):
        """30秒定时保存照片"""
        current_time = time.time()
        if current_time - self.last_photo_save >= self.photo_save_interval:
            try:
                response = requests.get(self.photo_url, timeout=10)
                if response.status_code == 200:
                    image_data = np.frombuffer(response.content, dtype=np.uint8)
                    photo_frame = cv2.imdecode(image_data, cv2.IMREAD_COLOR)

                    if photo_frame is not None and self.rotate_image:
                        if self.rotation_method == "flip":
                            photo_frame = cv2.flip(photo_frame, -1)
                        elif self.rotation_method == "rotate":
                            photo_frame = cv2.rotate(photo_frame, cv2.ROTATE_180)

                    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
                    filename = f"{self.photo_dir}/photo_{timestamp}.jpg"

                    if photo_frame is not None:
                        cv2.imwrite(filename, photo_frame)
                        print(f"📸 Timed photo saved: {filename}")
                        self.last_photo_save = current_time
            except Exception as e:
                print(f"❌ Timed photo save failed: {e}")

    def cleanup(self):
        """清理资源"""
        cv2.destroyAllWindows()

        if self.arduino:
            self.send_arduino_command("CENTER")
            time.sleep(1)
            self.arduino.close()
            print("🔌 Arduino closed")

        self.print_final_statistics()

    def print_final_statistics(self):
        """打印最终统计"""
        print("\n" + "=" * 60)
        print("📊 Tracking Session Statistics")
        print("=" * 60)
        print(f"Processed frames: {self.frame_count}")
        print(f"Detections: {self.detection_count}")
        print(f"Servo commands: {self.servo_commands}")
        print(f"Search commands: {self.search_commands}")
        print(f"Center keep: {'ON' if self.center_keep_enabled else 'OFF'}")
        print(f"Active search: {'ON' if self.search_enabled else 'OFF'}")
        print(f"Search mode: {self.search_mode}")
        print(
            f"Detection rate: {(self.detection_count * 100.0) / self.frame_count:.1f}%" if self.frame_count > 0 else "Detection rate: 0%")
        print(f"ESP32-CAM IP: {self.esp32_ip}")
        print(f"Arduino port: {self.arduino_port if self.arduino else 'DISABLED'}")
        print("=" * 60)


def find_arduino_port():
    """自动查找Arduino端口"""
    ports = serial.tools.list_ports.comports()
    arduino_ports = []

    print("🔍 Scanning ports...")
    for port in ports:
        print(f"   {port.device} - {port.description}")
        if 'Arduino' in port.description or 'CH340' in port.description or 'USB' in port.description:
            arduino_ports.append(port.device)

    if arduino_ports:
        print(f"\n🎯 Arduino ports: {', '.join(arduino_ports)}")
        if len(arduino_ports) == 1:
            print(f"✅ Auto-selected: {arduino_ports[0]}")
            return arduino_ports[0]
        else:
            for i, port in enumerate(arduino_ports):
                print(f"  {i + 1}. {port}")
            choice = input(f"Select (1-{len(arduino_ports)}) or 's' to skip: ").strip()
            if choice.lower() == 's':
                return None
            try:
                return arduino_ports[int(choice) - 1]
            except:
                return arduino_ports[0]

    print("⚠️ No Arduino found")
    skip = input("Skip Arduino? (y/n): ").strip().lower()
    return None if skip in ['y', 'yes'] else input("Enter COM port: ").strip()


def main():
    print("🎯 ESP32-CAM Human Tracking System with Active Search")
    print("=" * 60)

    ip_input = input("Enter ESP32-CAM IP address: ").strip()
    if not ip_input:
        print("❌ IP required")
        return

    arduino_port = find_arduino_port()

    rotate = input("Enable 180° rotation? (y/n) [y]: ").strip().lower()
    enable_rotation = rotate in ['', 'y', 'yes']

    # 创建追踪器
    tracker = ESP32CamArduinoTracker(ip_input, arduino_port if arduino_port else "")
    tracker.rotate_image = enable_rotation

    print(f"\n🎬 Rotation: {'ON (180°)' if enable_rotation else 'OFF'}")
    print(f"🎯 Center keep: ON")
    print(f"🔍 Active search: ON - {tracker.search_mode} mode")
    print("💡 Camera will automatically search when no person detected")

    tracker.run_tracking()


if __name__ == "__main__":
    try:
        main()
    except Exception as e:
        print(f"\n❌ Error: {e}")
        import traceback

        traceback.print_exc()