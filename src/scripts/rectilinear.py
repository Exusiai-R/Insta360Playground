#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import numpy as np
from rclpy.qos import qos_profile_sensor_data
class RectilinearNode(Node):
    def __init__(self):
        super().__init__('rectilinear_node')
        
        self.bridge = CvBridge()
        
        # 提取自 docs/config.png 的相机内参矩阵 K 和 畸变系数 D
        self.K = np.array([
            [305.8511660909695, 0.0, 571.9976412068438],
            [0.0, 304.8739784192282, 578.9734717897188],
            [0.0, 0.0, 1.0]
        ])
        
        # 4个畸变参数，刚好对应 OpenCV 的 fisheye 模型 (k1, k2, k3, k4)
        self.D = np.array([
            [0.0829955798117611],
            [-0.027906274475464777],
            [0.0076202648985968895],
            [-0.0010836351255689319]
        ])
        
        # 初始化映射表的标志位
        self.map_initialized = False
        self.map1 = None
        self.map2 = None
        
        # 订阅与发布
        # 替换掉原来的 qos 定义，直接使用官方推荐的传感器配置
        self.sub = self.create_subscription(
            Image, 
            '/dual_fisheye/image', 
            self.image_callback, 
            qos_profile_sensor_data)  # 修改这里

        self.front_pub = self.create_publisher(
            Image, 
            '/front_camera/undistorted/image', 
            qos_profile_sensor_data)  # 修改这里

        self.back_pub = self.create_publisher(
            Image, 
            '/back_camera/undistorted/image', 
            qos_profile_sensor_data)  # 修改这里
        
        self.get_logger().info("Rectilinear (Perspective) Node Started.")

    def init_undistort_maps(self, img_shape):
        """初始化鱼眼到透视投影的 remap 映射表"""
        dim = (img_shape[1], img_shape[0])
        
        # 核心修改：手动控制虚拟相机的焦距 (Zoom)
        zoom_factor = 1.6  # 🌟 缩放因子：数值越大，画面越放大，视野越小，边缘拉伸越少
        
        new_K = self.K.copy()
        new_K[0, 0] = self.K[0, 0] * zoom_factor  # 放大 X 轴焦距 (Fx)
        new_K[1, 1] = self.K[1, 1] * zoom_factor  # 放大 Y 轴焦距 (Fy)
        
        # 确保画面光学中心完美居中于裁剪后的图像
        new_K[0, 2] = dim[0] / 2.0  # Cx
        new_K[1, 2] = dim[1] / 2.0  # Cy

        # 生成映射矩阵
        self.map1, self.map2 = cv2.fisheye.initUndistortRectifyMap(
            self.K, self.D, np.eye(3), new_K, dim, cv2.CV_16SC2)
            
        self.map_initialized = True
        self.get_logger().info(f"Initialized maps with zoom factor: {zoom_factor}")

    def image_callback(self, msg: Image):
        try:
            # 1. 获取原图并转为 OpenCV 格式
            dual_fisheye_img = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            
            # 2. 从 equirectangular.py 借用的拆分逻辑：分离开前后镜头
            img_width_full = dual_fisheye_img.shape[1]
            midpoint = img_width_full // 2
            
            front_img_full = dual_fisheye_img[:, midpoint:]
            back_img_full = dual_fisheye_img[:, :midpoint]

            front_img = cv2.rotate(front_img_full, cv2.ROTATE_90_COUNTERCLOCKWISE)
            back_img = cv2.rotate(back_img_full, cv2.ROTATE_90_CLOCKWISE)
            
            # 3. 初始化映射表（仅第一帧）
            if not self.map_initialized:
                self.init_undistort_maps(front_img.shape[:2])
                
            # 4. 执行去畸变重映射
            front_undistorted = cv2.remap(front_img, self.map1, self.map2, 
                                          interpolation=cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT)
            back_undistorted = cv2.remap(back_img, self.map1, self.map2, 
                                         interpolation=cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT)
            
            # 5. 发布给 YOLO
            front_msg = self.bridge.cv2_to_imgmsg(front_undistorted, encoding="bgr8")
            front_msg.header = msg.header
            front_msg.header.frame_id = "front_camera_frame"
            
            back_msg = self.bridge.cv2_to_imgmsg(back_undistorted, encoding="bgr8")
            back_msg.header = msg.header
            back_msg.header.frame_id = "back_camera_frame"
            
            self.front_pub.publish(front_msg)
            self.back_pub.publish(back_msg)
            
        except Exception as e:
            self.get_logger().error(f"Error processing images: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = RectilinearNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()