from ultralytics import YOLO
import cv2
from utils import extract_detections, publish_detections, draw_detections, CameraPredictor
import rclpy
from rclpy.node import Node
from vision_interface.msg import DetectionArray
import time
import os
from pathlib import Path

model = YOLO(os.environ.get(
    "INVC_MODEL", "/home/liuwei/invc_vision/runs/detect/train-9/weights/best.pt"))
rclpy.init()
node = Node("camera_node")
publisher = node.create_publisher(DetectionArray, "detections", 1)#
log_root = Path(os.environ.get("INVC_LOG_DIR", "/home/liuwei/invc_vision/results"))
log_root.mkdir(parents=True, exist_ok=True)
log_path = log_root / time.strftime("frames_%Y%m%d_%H%M%S.log")
log_file = log_path.open("a", encoding="utf-8")
node.get_logger().info(f"帧日志：{log_path}")
frame_id = 0
last_flush = time.monotonic()
camera = os.environ.get("INVC_CAMERA", "4")
cap = cv2.VideoCapture(int(camera) if camera.isdigit() else camera)
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
try:
    if not cap.isOpened():
        node.get_logger().error("无法打开相机")
    else:
        fps_start = time.perf_counter()
        frame_count = 0
        fps = 0.0
        while rclpy.ok():
            start = time.perf_counter()
            ret, frame = cap.read()
            read_end = time.perf_counter()
            timestamp =time.monotonic()  # 获取当前时间戳
            if not ret:
                node.get_logger().error("读取摄像头画面失败，停止采集")
                break
            frame_id += 1
            if frame_id == 1:
                node.get_logger().info(f"实际图像尺寸：{frame.shape[1]}x{frame.shape[0]}")
                if frame.shape[:2] != (480, 640):
                    node.get_logger().error("当前标定对应640x480，请先调整相机模式，避免坐标换算错误")
                    break
            
            results = model.predict(
                frame, predictor=CameraPredictor, device=os.environ.get("INVC_DEVICE", "xpu:0"),
                imgsz=384, conf=0.25, verbose=False)
            predict_end = time.perf_counter()
            inference_ms = results[0].speed["inference"]#模型推理时间
            detections_ = extract_detections(results)
            publish_detections(detections_, publisher, timestamp, frame_id)#
            extract_end = time.perf_counter()
            frame_count += 1
            now = time.perf_counter()
            elapsed_time = now - fps_start
            if elapsed_time >= 0.5:  # 每0.5秒计算一次FPS
                fps = frame_count / elapsed_time
                fps_start = now
                frame_count = 0
            display_frame = frame.copy()
            draw_detections(display_frame, detections_)
            age_ms = (time.monotonic() - timestamp) * 1000
            cv2.putText(display_frame,
                        f"FPS: {fps:.1f} | Infer: {inference_ms:.1f} ms",
                        (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.7,
                        (255, 255, 255),
                        2)
            cv2.putText(display_frame, f"frame:{frame_id} targets:{len(detections_)} | Age:{age_ms:.0f} ms",
                        (10, 55), cv2.FONT_HERSHEY_SIMPLEX,
                        0.55, (255, 255, 255), 1)

            line = (
                f"frame_id={frame_id} timestamp={timestamp:.6f} "
                f"count={len(detections_)} fps={fps:.1f}"
            )
            log_file.write(line + "\n")
            cv2.imshow("frame", display_frame)
            key = cv2.waitKey(1)
            display_end = time.perf_counter()
            if time.monotonic() - last_flush >= 1.0:
                log_file.flush()
                node.get_logger().info(
                    line + f" read_ms={(read_end-start)*1000:.1f}"
                    f" predict_ms={(predict_end-read_end)*1000:.1f}"
                    f" extract_ms={(extract_end-predict_end)*1000:.1f}"
                    f" display_ms={(display_end-extract_end)*1000:.1f}"
                    f" preprocess_ms={results[0].speed['preprocess']:.1f}"
                    f" infer_ms={inference_ms:.1f}"
                    f" postprocess_ms={results[0].speed['postprocess']:.1f}"
                    f" age_ms={age_ms:.1f}")
                last_flush = time.monotonic()
            if key == ord('q'):
                break
except KeyboardInterrupt:
    pass
except Exception as error:
    node.get_logger().error(f"相机节点异常：{error}")
    raise
finally:
    cap.release()
    cv2.destroyAllWindows()
    log_file.close()
    node.get_logger().info(f"相机停止，共处理{frame_id}帧")
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
