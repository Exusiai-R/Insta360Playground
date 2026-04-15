#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import numpy as np
import torch
from rclpy.qos import qos_profile_sensor_data

class PanoramicDepthNode(Node):
    def __init__(self):
        super().__init__('panoramic_depth_node')
        self.bridge = CvBridge()
        
        # 1. 初始化 GPU 推理环境
        self.device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
        self.get_logger().info(f"Loading Depth Model on: {self.device}")
        
        # 2. 加载预训练深度大模型
        # 这里作为工程脚手架，先使用极其稳定且开箱即用的 MiDaS 轻量版
        # 后期算法组可以在这里直接把模型实例替换为 UniK3D 或 MoGe
        self.model = torch.hub.load("intel-isl/MiDaS", "DPT_Large")
        self.model.to(self.device)
        self.model.eval()
        
        # 加载对应的图像预处理变换
        midas_transforms = torch.hub.load("intel-isl/MiDaS", "transforms")
        self.transform = midas_transforms.dpt_transform

        # 3. 订阅与发布 (使用 Sensor Data QoS 保证低延迟)
        self.sub = self.create_subscription(
            Image, 
            '/equirectangular/image', # 订阅你之前跑通的全景拼接图
            self.image_callback, 
            qos_profile_sensor_data
        )
        
        # 发布用于控制的 64x128 极低分辨率灰度深度图
        self.depth_pub = self.create_publisher(Image, '/panoramic/depth_image', qos_profile_sensor_data)
        # 发布用于人类肉眼观测的伪彩色深度图
        self.color_depth_pub = self.create_publisher(Image, '/panoramic/depth_color_vis', qos_profile_sensor_data)

        self.get_logger().info("Panoramic Depth Node is ready!")

    def image_callback(self, msg: Image):
        try:
            # ROS Image 转 OpenCV (BGR)
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            
            # 【新增】：获取输入全景图的原始高度和宽度
            img_h, img_w = cv_image.shape[:2]
            
            # OpenCV 默认是 BGR，大模型推理需要 RGB
            img_rgb = cv2.cvtColor(cv_image, cv2.COLOR_BGR2RGB)

            # 执行预处理并送入 GPU
            input_batch = self.transform(img_rgb).to(self.device)

            # 禁用梯度图，加速推理
            with torch.no_grad():
                prediction = self.model(input_batch)
                
                # 【核心修改】：将输出尺寸改为原始图像的 img_h 和 img_w
                prediction = torch.nn.functional.interpolate(
                    prediction.unsqueeze(1),
                    size=(img_h, img_w),  # <--- 这里改成了动态的原始大小
                    mode="bicubic",
                    align_corners=False,
                ).squeeze()

            # 将张量搬回 CPU 并转为 NumPy
            depth_map = prediction.cpu().numpy()

            # 将深度浮点数归一化到 0-255，便于作为图像发布
            depth_min = depth_map.min()
            depth_max = depth_map.max()
            if depth_max - depth_min > 0:
                depth_norm = (depth_map - depth_min) / (depth_max - depth_min)
            else:
                depth_norm = depth_map
            
            depth_uint8 = (depth_norm * 255).astype(np.uint8)

            # 生成伪彩色热力图 (仅用于可视化，红色近，蓝色远)
            depth_color = cv2.applyColorMap(depth_uint8, cv2.COLORMAP_INFERNO)

            # 发布高分辨率灰度图
            depth_msg = self.bridge.cv2_to_imgmsg(depth_uint8, encoding="mono8")
            depth_msg.header = msg.header
            self.depth_pub.publish(depth_msg)

            # 发布高分辨率伪彩色图
            color_msg = self.bridge.cv2_to_imgmsg(depth_color, encoding="bgr8")
            color_msg.header = msg.header
            self.color_depth_pub.publish(color_msg)

        except Exception as e:
            self.get_logger().error(f"Depth inference failed: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = PanoramicDepthNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()