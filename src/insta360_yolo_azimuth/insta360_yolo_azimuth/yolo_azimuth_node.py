import ctypes
import json
import math
import os
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Tuple, Optional

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String


def expand_path(path: str) -> str:
    return os.path.expandvars(os.path.expanduser(path))


class CudaRuntime:
    cudaMemcpyHostToDevice = 1
    cudaMemcpyDeviceToHost = 2

    def __init__(self):
        self.lib = ctypes.CDLL("libcudart.so")
        self.lib.cudaMalloc.argtypes = [ctypes.POINTER(ctypes.c_void_p), ctypes.c_size_t]
        self.lib.cudaMalloc.restype = ctypes.c_int
        self.lib.cudaFree.argtypes = [ctypes.c_void_p]
        self.lib.cudaFree.restype = ctypes.c_int
        self.lib.cudaMemcpyAsync.argtypes = [
            ctypes.c_void_p,
            ctypes.c_void_p,
            ctypes.c_size_t,
            ctypes.c_int,
            ctypes.c_void_p,
        ]
        self.lib.cudaMemcpyAsync.restype = ctypes.c_int
        self.lib.cudaStreamCreate.argtypes = [ctypes.POINTER(ctypes.c_void_p)]
        self.lib.cudaStreamCreate.restype = ctypes.c_int
        self.lib.cudaStreamSynchronize.argtypes = [ctypes.c_void_p]
        self.lib.cudaStreamSynchronize.restype = ctypes.c_int
        self.lib.cudaStreamDestroy.argtypes = [ctypes.c_void_p]
        self.lib.cudaStreamDestroy.restype = ctypes.c_int

    def check(self, code: int, what: str):
        if code != 0:
            raise RuntimeError(f"{what} failed with CUDA error {code}")

    def stream_create(self) -> ctypes.c_void_p:
        stream = ctypes.c_void_p()
        self.check(self.lib.cudaStreamCreate(ctypes.byref(stream)), "cudaStreamCreate")
        return stream

    def stream_destroy(self, stream):
        if stream:
            self.lib.cudaStreamDestroy(stream)

    def malloc(self, nbytes: int) -> ctypes.c_void_p:
        ptr = ctypes.c_void_p()
        self.check(self.lib.cudaMalloc(ctypes.byref(ptr), int(nbytes)), "cudaMalloc")
        return ptr

    def free(self, ptr):
        if ptr:
            self.lib.cudaFree(ptr)

    def memcpy_htod(self, dst, src: np.ndarray, stream):
        self.check(
            self.lib.cudaMemcpyAsync(
                dst,
                ctypes.c_void_p(src.ctypes.data),
                int(src.nbytes),
                self.cudaMemcpyHostToDevice,
                stream,
            ),
            "cudaMemcpyAsync H2D",
        )

    def memcpy_dtoh(self, dst: np.ndarray, src, stream):
        self.check(
            self.lib.cudaMemcpyAsync(
                ctypes.c_void_p(dst.ctypes.data),
                src,
                int(dst.nbytes),
                self.cudaMemcpyDeviceToHost,
                stream,
            ),
            "cudaMemcpyAsync D2H",
        )

    def stream_sync(self, stream):
        self.check(self.lib.cudaStreamSynchronize(stream), "cudaStreamSynchronize")


class TensorRTYolo:
    def __init__(self, onnx_path: str, engine_path: str, input_size: int, build_engine_if_missing: bool, logger):
        import tensorrt as trt

        self.trt = trt
        self.log = logger
        self.input_size = int(input_size)
        self.onnx_path = expand_path(onnx_path)
        self.engine_path = expand_path(engine_path)
        self.build_engine_if_missing = bool(build_engine_if_missing)
        self.cuda = CudaRuntime()
        self.stream = self.cuda.stream_create()
        self.allocations: Dict[str, Tuple[ctypes.c_void_p, int]] = {}

        trt_logger = trt.Logger(trt.Logger.WARNING)
        if not os.path.isfile(self.engine_path):
            if self.build_engine_if_missing:
                self._build_engine(trt_logger)
            else:
                raise FileNotFoundError(
                    f"TensorRT engine/cache not found: {self.engine_path}. "
                    "Set build_engine_if_missing=true only for offline engine generation.")

        with open(self.engine_path, "rb") as f:
            runtime = trt.Runtime(trt_logger)
            self.engine = runtime.deserialize_cuda_engine(f.read())
        if self.engine is None:
            raise RuntimeError(f"Failed to load TensorRT engine: {self.engine_path}")

        self.context = self.engine.create_execution_context()
        self.input_name, self.output_names = self._discover_io()
        self.input_shape = self._resolve_input_shape()
        self.context.set_input_shape(self.input_name, self.input_shape)
        self._allocate_buffers()
        self.log.info(
            f"TensorRT YOLO ready: input={self.input_name}{self.input_shape}, outputs={self.output_names}")

    def close(self):
        for ptr, _size in self.allocations.values():
            self.cuda.free(ptr)
        self.allocations.clear()
        self.cuda.stream_destroy(self.stream)

    def _build_engine(self, trt_logger):
        trt = self.trt
        onnx = Path(self.onnx_path)
        if not onnx.is_file():
            raise FileNotFoundError(f"ONNX model not found: {self.onnx_path}")
        Path(self.engine_path).parent.mkdir(parents=True, exist_ok=True)

        self.log.info(f"Building TensorRT engine from {self.onnx_path}; this may take a while.")
        builder = trt.Builder(trt_logger)
        flags = 1 << int(trt.NetworkDefinitionCreationFlag.EXPLICIT_BATCH)
        network = builder.create_network(flags)
        parser = trt.OnnxParser(network, trt_logger)
        with open(self.onnx_path, "rb") as f:
            if not parser.parse(f.read()):
                errors = [str(parser.get_error(i)) for i in range(parser.num_errors)]
                raise RuntimeError("Failed to parse ONNX:\n" + "\n".join(errors))

        config = builder.create_builder_config()
        config.set_memory_pool_limit(trt.MemoryPoolType.WORKSPACE, 1 << 30)
        if builder.platform_has_fast_fp16:
            config.set_flag(trt.BuilderFlag.FP16)

        serialized = builder.build_serialized_network(network, config)
        if serialized is None:
            raise RuntimeError("TensorRT engine build failed")
        with open(self.engine_path, "wb") as f:
            f.write(serialized)
        self.log.info(f"Wrote TensorRT engine: {self.engine_path}")

    def _discover_io(self):
        trt = self.trt
        input_name = None
        outputs = []
        if hasattr(self.engine, "num_io_tensors"):
            for i in range(self.engine.num_io_tensors):
                name = self.engine.get_tensor_name(i)
                mode = self.engine.get_tensor_mode(name)
                if mode == trt.TensorIOMode.INPUT:
                    input_name = name
                else:
                    outputs.append(name)
        else:
            for i in range(self.engine.num_bindings):
                name = self.engine.get_binding_name(i)
                if self.engine.binding_is_input(i):
                    input_name = name
                else:
                    outputs.append(name)
        if input_name is None or not outputs:
            raise RuntimeError("Could not discover TensorRT input/output tensors")
        return input_name, outputs

    def _tensor_shape(self, name):
        if hasattr(self.engine, "get_tensor_shape"):
            return tuple(int(v) for v in self.engine.get_tensor_shape(name))
        return tuple(int(v) for v in self.engine.get_binding_shape(name))

    def _tensor_dtype(self, name):
        trt = self.trt
        if hasattr(self.engine, "get_tensor_dtype"):
            return trt.nptype(self.engine.get_tensor_dtype(name))
        return trt.nptype(self.engine.get_binding_dtype(name))

    def _resolve_input_shape(self):
        shape = list(self._tensor_shape(self.input_name))
        if len(shape) == 4:
            shape = [1 if v < 0 else v for v in shape]
            if shape[1] in (1, 3):
                shape[0] = 1
                shape[2] = self.input_size
                shape[3] = self.input_size
            else:
                shape[0] = 1
                shape[1] = self.input_size
                shape[2] = self.input_size
        return tuple(shape)

    def _context_shape(self, name):
        if hasattr(self.context, "get_tensor_shape"):
            return tuple(int(v) for v in self.context.get_tensor_shape(name))
        return self._tensor_shape(name)

    def _allocate_buffers(self):
        names = [self.input_name] + self.output_names
        for name in names:
            dtype = self._tensor_dtype(name)
            shape = self.input_shape if name == self.input_name else self._context_shape(name)
            if any(v < 0 for v in shape):
                raise RuntimeError(f"Dynamic output shape not resolved for {name}: {shape}")
            size = int(np.prod(shape) * np.dtype(dtype).itemsize)
            ptr = self.cuda.malloc(size)
            self.allocations[name] = (ptr, size)
            if hasattr(self.context, "set_tensor_address"):
                self.context.set_tensor_address(name, int(ptr.value))

    def preprocess(self, image_bgr: np.ndarray):
        h, w = image_bgr.shape[:2]
        size = self.input_size
        scale = min(size / w, size / h)
        nw = int(round(w * scale))
        nh = int(round(h * scale))
        resized = cv2.resize(image_bgr, (nw, nh), interpolation=cv2.INTER_LINEAR)
        canvas = np.full((size, size, 3), 114, dtype=np.uint8)
        pad_x = (size - nw) // 2
        pad_y = (size - nh) // 2
        canvas[pad_y:pad_y + nh, pad_x:pad_x + nw] = resized
        rgb = cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB)
        blob = rgb.astype(np.float32) / 255.0
        blob = np.transpose(blob, (2, 0, 1))[None, ...]
        return np.ascontiguousarray(blob), scale, pad_x, pad_y

    def infer(self, image_bgr: np.ndarray):
        blob, scale, pad_x, pad_y = self.preprocess(image_bgr)
        inp_ptr, _ = self.allocations[self.input_name]
        self.cuda.memcpy_htod(inp_ptr, blob, self.stream)

        if hasattr(self.context, "execute_async_v3"):
            ok = self.context.execute_async_v3(stream_handle=int(self.stream.value))
        else:
            bindings = []
            for i in range(self.engine.num_bindings):
                name = self.engine.get_binding_name(i)
                bindings.append(int(self.allocations[name][0].value))
            ok = self.context.execute_async_v2(bindings=bindings, stream_handle=int(self.stream.value))
        if not ok:
            raise RuntimeError("TensorRT execution failed")

        outputs = []
        for name in self.output_names:
            dtype = self._tensor_dtype(name)
            shape = self._context_shape(name)
            host = np.empty(shape, dtype=dtype)
            self.cuda.memcpy_dtoh(host, self.allocations[name][0], self.stream)
            outputs.append(host)
        self.cuda.stream_sync(self.stream)
        return outputs, scale, pad_x, pad_y


@dataclass
class Detection:
    camera: str
    class_id: int
    confidence: float
    bbox: Tuple[float, float, float, float]
    azimuth_deg: float
    label: str
    # 原始 22 维装甲板模型的四个角点，已经还原到原图坐标。
    # 普通 YOLO 输出没有角点时保持 None。
    corners: Optional[Tuple[Tuple[float, float], Tuple[float, float], Tuple[float, float], Tuple[float, float]]] = None


def nms_xyxy(boxes, scores, threshold):
    if len(boxes) == 0:
        return []
    boxes = np.asarray(boxes, dtype=np.float32)
    scores = np.asarray(scores, dtype=np.float32)
    order = scores.argsort()[::-1]
    keep = []
    while order.size > 0:
        i = int(order[0])
        keep.append(i)
        if order.size == 1:
            break
        xx1 = np.maximum(boxes[i, 0], boxes[order[1:], 0])
        yy1 = np.maximum(boxes[i, 1], boxes[order[1:], 1])
        xx2 = np.minimum(boxes[i, 2], boxes[order[1:], 2])
        yy2 = np.minimum(boxes[i, 3], boxes[order[1:], 3])
        inter = np.maximum(0.0, xx2 - xx1) * np.maximum(0.0, yy2 - yy1)
        area_i = np.maximum(0.0, boxes[i, 2] - boxes[i, 0]) * np.maximum(0.0, boxes[i, 3] - boxes[i, 1])
        area_o = np.maximum(0.0, boxes[order[1:], 2] - boxes[order[1:], 0]) * np.maximum(0.0, boxes[order[1:], 3] - boxes[order[1:], 1])
        iou = inter / np.maximum(area_i + area_o - inter, 1e-6)
        order = order[1:][iou <= threshold]
    return keep


class YoloAzimuthNode(Node):
    def __init__(self):
        super().__init__("yolo_azimuth")
        self.bridge = CvBridge()
        self.onnx_path = self.declare_parameter("onnx_path", "~/Desktop/Insta360Playground/TRT/yolov5.onnx").value
        self.engine_path = self.declare_parameter("engine_path", "~/Desktop/Insta360Playground/TRT/yolov5.engine").value
        self.input_size = int(self.declare_parameter("input_size", 640).value)
        self.build_engine_if_missing = bool(self.declare_parameter("build_engine_if_missing", False).value)
        self.conf_threshold = float(self.declare_parameter("confidence_threshold", 0.35).value)
        self.nms_threshold = float(self.declare_parameter("nms_threshold", 0.45).value)
        self.max_detections = int(self.declare_parameter("max_detections", 20).value)
        self.min_box_area_ratio = float(self.declare_parameter("min_box_area_ratio", 0.001).value)
        self.max_box_area_ratio = float(self.declare_parameter("max_box_area_ratio", 0.70).value)
        self.log_raw_output_once = bool(self.declare_parameter("log_raw_output_once", True).value)
        self.class_names = list(self.declare_parameter("class_names", []).value or [])
        self.camera_names = list(self.declare_parameter("camera_names", ["front", "right", "back", "left"]).value)
        self.camera_yaws = [float(v) for v in self.declare_parameter("camera_yaws_deg", [0.0, 90.0, 180.0, 270.0]).value]
        self.camera_fovs = [float(v) for v in self.declare_parameter("camera_fovs_deg", [110.0, 110.0, 110.0, 110.0]).value]
        self.image_namespace = str(self.declare_parameter("image_namespace", "/virtual_camera").value).rstrip("/")
        self.azimuth_topic = str(self.declare_parameter("azimuth_topic", "/insta360/yolo/azimuths").value)
        self.dial_topic = str(self.declare_parameter("dial_topic", "/insta360/yolo/dial_image").value)
        self.debug_image_topic = str(self.declare_parameter("debug_image_topic", "/insta360/yolo/debug_image").value)
        self.dial_size = int(self.declare_parameter("dial_size", 640).value)
        self.dial_rate = float(self.declare_parameter("dial_rate", 5.0).value)
        self.debug_image_width = int(self.declare_parameter("debug_image_width", 960).value)
        self.inference_skip = int(self.declare_parameter("inference_skip", 0).value)
        self.draw_debug_boxes = bool(self.declare_parameter("draw_debug_boxes", True).value)

        self.camera_yaws = (self.camera_yaws + [0.0] * len(self.camera_names))[:len(self.camera_names)]
        self.camera_fovs = (self.camera_fovs + [90.0] * len(self.camera_names))[:len(self.camera_names)]
        self.frame_counts = {name: 0 for name in self.camera_names}
        self.latest_detections: List[Detection] = []
        self.latest_images: Dict[str, np.ndarray] = {}
        self.last_publish_time = 0.0
        self.raw_output_logged = False
        self.layout_logged = False

        self.model = TensorRTYolo(
            self.onnx_path,
            self.engine_path,
            self.input_size,
            self.build_engine_if_missing,
            self.get_logger())
        self.pub = self.create_publisher(String, self.azimuth_topic, 10)
        self.dial_pub = self.create_publisher(Image, self.dial_topic, 1)
        self.debug_pub = self.create_publisher(Image, self.debug_image_topic, 1)

        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self._image_subscriptions = []
        for name in self.camera_names:
            topic = f"{self.image_namespace}/{name}/image"
            self._image_subscriptions.append(
                self.create_subscription(Image, topic, lambda msg, n=name: self.image_callback(n, msg), qos)
            )
            self.get_logger().info(f"Subscribing YOLO input: {topic}")

        period = 1.0 / max(self.dial_rate, 0.1)
        self.timer = self.create_timer(period, self.publish_dial)
        self.get_logger().info(
            f"YOLO azimuth publishing {self.azimuth_topic}, {self.dial_topic}, {self.debug_image_topic}")

    def destroy_node(self):
        if hasattr(self, "model"):
            self.model.close()
        super().destroy_node()

    def image_callback(self, camera: str, msg: Image):
        self.frame_counts[camera] += 1
        if self.inference_skip > 0 and (self.frame_counts[camera] % (self.inference_skip + 1)) != 1:
            return
        try:
            image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            self.latest_images[camera] = image
            outputs, scale, pad_x, pad_y = self.model.infer(image)
            detections = self.decode_outputs(camera, image.shape[1], image.shape[0], outputs, scale, pad_x, pad_y)
            self.merge_and_publish(camera, detections, msg.header.stamp)
        except Exception as exc:
            self.get_logger().warn(f"YOLO inference failed on {camera}: {exc}")

    def decode_outputs(self, camera, width, height, outputs, scale, pad_x, pad_y):
        output = max(outputs, key=lambda x: x.size)
        arr = self.normalize_model_output_rows(output)
        boxes, scores, class_ids, corners_list = [], [], [], []
        if self.log_raw_output_once and not self.raw_output_logged:
            preview = arr[: min(5, len(arr))]
            arr_min = float(np.nanmin(arr)) if arr.size else 0.0
            arr_max = float(np.nanmax(arr)) if arr.size else 0.0
            self.get_logger().info(
                f"YOLO raw output: shape={output.shape}, flat_rows={arr.shape}, "
                f"min={arr_min:.4f}, max={arr_max:.4f}, "
                f"first_rows={np.array2string(preview, precision=3, suppress_small=True)}")
            self.raw_output_logged = True

        # 标准 YOLO 检测头通常是 85 列及以上：xywh + obj + classes。
        # 装甲板模型是 22 列：x1 y1 x2 y2 x3 y3 x4 y4 conf color[4] num[9]。
        # 这里优先保留标准 YOLO 的解析；只有 22 维关键点输出才走装甲板解析。
        if arr.shape[1] >= 85:
            for row in arr:
                obj = float(row[4])
                cls_scores = row[5:]
                cls_id = int(np.argmax(cls_scores))
                conf = obj * float(cls_scores[cls_id])
                if conf < self.conf_threshold:
                    continue
                cx, cy, bw, bh = [float(v) for v in row[:4]]
                x1 = cx - bw * 0.5
                y1 = cy - bh * 0.5
                x2 = cx + bw * 0.5
                y2 = cy + bh * 0.5
                boxes.append([x1, y1, x2, y2])
                scores.append(conf)
                class_ids.append(cls_id)
                corners_list.append(None)
        elif arr.shape[1] >= 22:
            boxes, scores, class_ids, corners_list = self.decode_armor_keypoint_rows(arr)
        elif arr.shape[1] >= 6:
            boxes, scores, class_ids = self.decode_topk_rows(arr)
            corners_list = [None] * len(boxes)

        keep = nms_xyxy(boxes, scores, self.nms_threshold)[: self.max_detections]
        camera_idx = self.camera_names.index(camera)
        yaw = self.camera_yaws[camera_idx]
        fov = self.camera_fovs[camera_idx]
        detections = []
        for i in keep:
            x1, y1, x2, y2 = boxes[i]
            x1 = (x1 - pad_x) / max(scale, 1e-6)
            x2 = (x2 - pad_x) / max(scale, 1e-6)
            y1 = (y1 - pad_y) / max(scale, 1e-6)
            y2 = (y2 - pad_y) / max(scale, 1e-6)
            x1 = float(np.clip(x1, 0, width - 1))
            x2 = float(np.clip(x2, 0, width - 1))
            y1 = float(np.clip(y1, 0, height - 1))
            y2 = float(np.clip(y2, 0, height - 1))

            corners = None
            if i < len(corners_list) and corners_list[i] is not None:
                restored = []
                for px, py in corners_list[i]:
                    rx = float(np.clip((float(px) - pad_x) / max(scale, 1e-6), 0, width - 1))
                    ry = float(np.clip((float(py) - pad_y) / max(scale, 1e-6), 0, height - 1))
                    restored.append((rx, ry))
                corners = tuple(restored)
                xs = [p[0] for p in corners]
                ys = [p[1] for p in corners]
                x1, y1, x2, y2 = min(xs), min(ys), max(xs), max(ys)

            area_ratio = ((x2 - x1) * (y2 - y1)) / max(float(width * height), 1.0)
            if area_ratio < self.min_box_area_ratio or area_ratio > self.max_box_area_ratio:
                continue
            center_x = 0.5 * (x1 + x2)
            azimuth = (yaw + ((center_x / max(width, 1)) - 0.5) * fov) % 360.0
            class_id = class_ids[i]
            label = self.class_names[class_id] if 0 <= class_id < len(self.class_names) else str(class_id)
            detections.append(Detection(camera, class_id, float(scores[i]), (x1, y1, x2, y2), azimuth, label, corners))
        return detections

    def normalize_model_output_rows(self, output):
        arr = np.asarray(output)
        arr = np.squeeze(arr)
        if arr.ndim == 0:
            return np.empty((0, 1), dtype=np.float32)
        if arr.ndim == 1:
            return arr.reshape(1, -1)
        if arr.ndim == 2:
            # TensorRT/ONNX 常见输出可能是 [N, C]，也可能是 [C, N]。
            # 当第一维很小、第二维很大时，认为是 [C, N] 并转置。
            if arr.shape[0] <= 128 and arr.shape[1] > arr.shape[0]:
                return arr.T
            return arr
        return arr.reshape(-1, arr.shape[-1])

    def decode_armor_keypoint_rows(self, arr):
        boxes, scores, class_ids, corners_list = [], [], [], []
        for row in arr:
            if row.shape[0] < 9:
                continue
            conf = self.sigmoid(float(row[8]))
            if not np.isfinite(conf) or conf < self.conf_threshold:
                continue

            # 原始 22 维输出：x1,y1,x2,y2,x3,y3,x4,y4,conf,color[4],num[9]
            # 只使用前 8 个角点坐标和第 8 位置信度，后面的颜色/数字分类全部忽略。
            # 点顺序与原 C++ YOLOV5::parse() 对齐：
            # [0,1] -> [6,7] -> [4,5] -> [2,3]
            pts = np.array([
                [float(row[0]), float(row[1])],
                [float(row[6]), float(row[7])],
                [float(row[4]), float(row[5])],
                [float(row[2]), float(row[3])],
            ], dtype=np.float32)
            if not np.all(np.isfinite(pts)):
                continue

            # 如果导出模型输出的是 0~1 归一化坐标，转回 640 输入尺度。
            if float(np.max(np.abs(pts))) <= 2.0:
                pts *= float(self.input_size)

            x1 = float(np.min(pts[:, 0]))
            y1 = float(np.min(pts[:, 1]))
            x2 = float(np.max(pts[:, 0]))
            y2 = float(np.max(pts[:, 1]))
            if x2 <= x1 or y2 <= y1:
                continue
            if x2 < -self.input_size * 0.25 or y2 < -self.input_size * 0.25:
                continue
            if x1 > self.input_size * 1.25 or y1 > self.input_size * 1.25:
                continue
            area = (x2 - x1) * (y2 - y1)
            if area <= 4.0 or area > float(self.input_size * self.input_size) * 0.95:
                continue

            boxes.append([x1, y1, x2, y2])
            scores.append(float(conf))
            class_ids.append(0)  # 只保留“armor”这个泛化类别，忽略颜色和数字。
            corners_list.append(tuple((float(x), float(y)) for x, y in pts))

        if self.log_raw_output_once and not self.layout_logged:
            self.get_logger().info(
                f"YOLO layout selected: armor_keypoints_22, valid={len(boxes)}, threshold={self.conf_threshold:.2f}")
            self.layout_logged = True
        return boxes, scores, class_ids, corners_list

    @staticmethod
    def sigmoid(x: float) -> float:
        if x >= 0.0:
            return 1.0 / (1.0 + math.exp(-x))
        exp_x = math.exp(x)
        return exp_x / (1.0 + exp_x)

    def decode_topk_rows(self, arr):
        candidates = []
        layouts = [
            ("xyxy_score_class", (0, 1, 2, 3), 4, 5, "xyxy"),
            ("xywh_score_class", (0, 1, 2, 3), 4, 5, "xywh"),
            ("class_score_xyxy", (2, 3, 4, 5), 1, 0, "xyxy"),
            ("score_class_xyxy", (2, 3, 4, 5), 0, 1, "xyxy"),
            ("class_score_xywh", (2, 3, 4, 5), 1, 0, "xywh"),
        ]
        for name, box_cols, score_col, class_col, box_mode in layouts:
            if max((*box_cols, score_col, class_col)) >= arr.shape[1]:
                continue
            boxes, scores, class_ids = [], [], []
            valid = 0
            for row in arr:
                score = float(row[score_col])
                if not np.isfinite(score) or score < self.conf_threshold or score > 1.05:
                    continue
                class_value = float(row[class_col])
                if not np.isfinite(class_value) or class_value < -0.5 or class_value > 10000:
                    continue
                vals = [float(row[i]) for i in box_cols]
                if not all(np.isfinite(vals)):
                    continue
                if box_mode == "xywh":
                    cx, cy, bw, bh = vals
                    x1 = cx - bw * 0.5
                    y1 = cy - bh * 0.5
                    x2 = cx + bw * 0.5
                    y2 = cy + bh * 0.5
                else:
                    x1, y1, x2, y2 = vals
                max_coord = max(abs(x1), abs(y1), abs(x2), abs(y2))
                if max_coord <= 2.0:
                    x1 *= self.input_size
                    x2 *= self.input_size
                    y1 *= self.input_size
                    y2 *= self.input_size
                if x2 <= x1 or y2 <= y1:
                    continue
                if x2 < -self.input_size * 0.25 or y2 < -self.input_size * 0.25:
                    continue
                if x1 > self.input_size * 1.25 or y1 > self.input_size * 1.25:
                    continue
                area = (x2 - x1) * (y2 - y1)
                if area <= 4.0 or area > float(self.input_size * self.input_size) * 0.95:
                    continue
                boxes.append([x1, y1, x2, y2])
                scores.append(score)
                class_ids.append(max(0, int(round(class_value))))
                valid += 1
            mean_score = float(np.mean(scores)) if scores else 0.0
            candidates.append((valid, mean_score, name, boxes, scores, class_ids))
        candidates.sort(key=lambda item: (item[0], item[1]), reverse=True)
        if not candidates or candidates[0][0] == 0:
            return [], [], []
        valid, mean_score, name, boxes, scores, class_ids = candidates[0]
        if self.log_raw_output_once and not self.layout_logged:
            self.get_logger().info(
                f"YOLO topk layout selected: {name}, valid={valid}, mean_score={mean_score:.3f}, threshold={self.conf_threshold:.2f}")
            self.layout_logged = True
        return boxes, scores, class_ids

    def merge_and_publish(self, camera, detections, stamp):
        kept = [d for d in self.latest_detections if d.camera != camera]
        kept.extend(detections)
        kept = sorted(kept, key=lambda d: d.confidence, reverse=True)[: self.max_detections]
        self.latest_detections = kept
        payload = {
            "stamp": {"sec": int(stamp.sec), "nanosec": int(stamp.nanosec)},
            "detections": [
                {
                    "camera": d.camera,
                    "class_id": d.class_id,
                    "label": d.label,
                    "confidence": round(d.confidence, 4),
                    "azimuth_deg": round(d.azimuth_deg, 2),
                    "bbox_xyxy": [round(v, 1) for v in d.bbox],
                }
                for d in kept
            ],
        }
        self.pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))

    def publish_dial(self):
        img = self.make_dial(self.latest_detections)
        msg = self.bridge.cv2_to_imgmsg(img, encoding="bgr8")
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "insta360_yolo_dial"
        self.dial_pub.publish(msg)

        debug = self.make_debug_mosaic()
        debug_msg = self.bridge.cv2_to_imgmsg(debug, encoding="bgr8")
        debug_msg.header = msg.header
        debug_msg.header.frame_id = "insta360_yolo_debug"
        self.debug_pub.publish(debug_msg)

    def make_dial(self, detections: List[Detection]):
        size = max(self.dial_size, 240)
        img = np.full((size, size, 3), (18, 20, 22), dtype=np.uint8)
        center = (size // 2, size // 2)
        radius = int(size * 0.39)
        cv2.circle(img, center, radius, (80, 86, 92), 2, cv2.LINE_AA)
        cv2.circle(img, center, 5, (220, 220, 220), -1, cv2.LINE_AA)
        for deg, label in [(0, "N/0"), (90, "90"), (180, "180"), (270, "270")]:
            rad = math.radians(deg - 90)
            p1 = (int(center[0] + math.cos(rad) * (radius - 12)), int(center[1] + math.sin(rad) * (radius - 12)))
            p2 = (int(center[0] + math.cos(rad) * (radius + 8)), int(center[1] + math.sin(rad) * (radius + 8)))
            cv2.line(img, p1, p2, (160, 166, 172), 2, cv2.LINE_AA)
            pt = (int(center[0] + math.cos(rad) * (radius + 34)), int(center[1] + math.sin(rad) * (radius + 34)))
            cv2.putText(img, label, (pt[0] - 18, pt[1] + 6), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (210, 214, 218), 1, cv2.LINE_AA)

        colors = [(50, 220, 120), (40, 180, 255), (255, 170, 40), (210, 80, 255)]
        # The dial is a heading indicator, so keep it visually unambiguous:
        # show only the highest-confidence detection. Full results remain
        # available on /insta360/yolo/azimuths and /insta360/yolo/debug_image.
        for idx, d in enumerate(detections[:1]):
            rad = math.radians(d.azimuth_deg - 90.0)
            color = colors[idx % len(colors)]
            end = (int(center[0] + math.cos(rad) * radius), int(center[1] + math.sin(rad) * radius))
            cv2.line(img, center, end, color, 2, cv2.LINE_AA)
            cv2.circle(img, end, 7, color, -1, cv2.LINE_AA)
            text = f"{d.label} {d.azimuth_deg:.0f}deg {d.confidence:.2f}"
            cv2.putText(img, text, (16, 30 + idx * 24), cv2.FONT_HERSHEY_SIMPLEX, 0.58, color, 1, cv2.LINE_AA)
        return img

    def make_debug_mosaic(self):
        tile_w = max(self.debug_image_width // 2, 160)
        tile_h = tile_w
        tiles = []
        for camera in self.camera_names[:4]:
            frame = self.latest_images.get(camera)
            if frame is None:
                tile = np.full((tile_h, tile_w, 3), (24, 26, 28), dtype=np.uint8)
                cv2.putText(tile, f"waiting {camera}", (18, tile_h // 2),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (180, 180, 180), 2, cv2.LINE_AA)
            else:
                tile = cv2.resize(frame, (tile_w, tile_h), interpolation=cv2.INTER_LINEAR)
                src_h, src_w = frame.shape[:2]
                sx = tile_w / max(src_w, 1)
                sy = tile_h / max(src_h, 1)
                for det in [d for d in self.latest_detections if d.camera == camera]:
                    x1, y1, x2, y2 = det.bbox
                    p1 = (int(x1 * sx), int(y1 * sy))
                    p2 = (int(x2 * sx), int(y2 * sy))
                    color = (50, 220, 120)
                    if det.corners is not None:
                        pts = np.array([[int(px * sx), int(py * sy)] for px, py in det.corners], dtype=np.int32)
                        cv2.polylines(tile, [pts], True, (0, 255, 255), 2, cv2.LINE_AA)
                        for pt in pts:
                            cv2.circle(tile, tuple(pt), 3, (0, 0, 255), -1, cv2.LINE_AA)
                    cv2.rectangle(tile, p1, p2, color, 2, cv2.LINE_AA)
                    label = f"{det.label} {det.confidence:.2f} {det.azimuth_deg:.0f}deg"
                    y = max(p1[1] - 8, 20)
                    cv2.putText(tile, label, (p1[0], y),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2, cv2.LINE_AA)
            cv2.rectangle(tile, (0, 0), (tile_w - 1, tile_h - 1), (80, 86, 92), 1)
            cv2.putText(tile, camera, (12, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.75,
                        (255, 255, 255), 2, cv2.LINE_AA)
            tiles.append(tile)

        while len(tiles) < 4:
            tiles.append(np.full((tile_h, tile_w, 3), (24, 26, 28), dtype=np.uint8))
        top = np.hstack([tiles[0], tiles[1]])
        bottom = np.hstack([tiles[2], tiles[3]])
        mosaic = np.vstack([top, bottom])
        return mosaic


def main():
    rclpy.init()
    node = None
    try:
        node = YoloAzimuthNode()
        rclpy.spin(node)
    except Exception as exc:
        if node is not None:
            node.get_logger().error(f"YOLO azimuth node failed: {exc}")
        else:
            print(f"YOLO azimuth node failed during startup: {exc}", flush=True)
        raise
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
