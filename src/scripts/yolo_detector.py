#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
from ultralytics import YOLO
from rclpy.qos import qos_profile_sensor_data

class YoloDetectorNode(Node):
    def __init__(self):
        super().__init__('yolo_detector_node')
        self.bridge = CvBridge()
        
        # 1. 加载模型
        # 这里默认下载/使用 yolov8n.pt，实际比赛时换成你们训练的装甲板/车辆权重 (如 best.pt)
        self.get_logger().info("Loading YOLO model...")
        self.model = YOLO('yolov8n.pt') 
        self.get_logger().info("YOLO model loaded onto GPU successfully!")

        # 2. 订阅我们刚才生成的无畸变画面
        # ⚠️ 必须继续使用 qos_profile_sensor_data，否则收不到图
        self.sub = self.create_subscription(
            Image, 
            '/front_camera/undistorted/image', 
            self.image_callback, 
            qos_profile_sensor_data
        )
        
        # 3. 发布画好检测框的画面（用于调试）
        self.debug_pub = self.create_publisher(
            Image, 
            '/yolo/debug_image', 
            qos_profile_sensor_data
        )

    def image_callback(self, msg: Image):
        try:
            # ROS 图像转 OpenCV 格式
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            
            # 执行 YOLO 推理 (conf=0.5 过滤低置信度，verbose=False 关掉终端刷屏)
            results = self.model(cv_image, conf=0.5, verbose=False)
            
            # 提取第一张图的推理结果
            result = results[0]
            
            # --- 在这里你可以把 result.boxes 中的 xyxy (坐标) 发布给装甲板解算模块 ---
            # for box in result.boxes:
            #     print(box.xyxy) 
            
            # 渲染带有预测框的图像
            annotated_frame = result.plot()
            
            # 转换回 ROS 格式并发布
            debug_msg = self.bridge.cv2_to_imgmsg(annotated_frame, encoding="bgr8")
            debug_msg.header = msg.header # 保持时间戳一致，这对后续卡尔曼滤波很重要
            self.debug_pub.publish(debug_msg)
            
        except Exception as e:
            self.get_logger().error(f"YOLO detection failed: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = YoloDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()