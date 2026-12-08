from vision_interface.msg import Detection, DetectionArray
import cv2
from ultralytics.models.yolo.detect.predict import DetectionPredictor


class CameraPredictor(DetectionPredictor):
    def postprocess(self, preds, img, orig_imgs, **kwargs):
        if isinstance(preds, (tuple, list)):
            preds = preds[0]
        if preds.device.type == "xpu":
            preds = preds.cpu()
        return super().postprocess(preds, img, orig_imgs, **kwargs)


def extract_detections(results):
    detections = []  # std::vector<Detection> detections;
    for result in results:
        if result.boxes is None:
            continue
        for box in result.boxes.cpu():
            class_id = int(box.cls.item())  # 类别
            confidence = float(box.conf.item())  # 置信度
            x1, y1, x2, y2 = box.xyxy[0].tolist()
            detection = {
                "class_id": class_id,
                "label": result.names[class_id],
                "confidence": confidence,
                "x": x1,
                "y": y1,
                "width": x2 - x1,
                "height": y2 - y1,
            }
            detections.append(detection)  # push back
    return detections


def publish_detections(detections, publisher, timestamp, frame_id):
    detection_array = DetectionArray()
    detection_array.frame_id = frame_id
    detection_array.timestamp = timestamp  
    for detection in detections:
        detection_msg = Detection()
        detection_msg.label = detection["label"]
        detection_msg.class_id = detection["class_id"]
        detection_msg.confidence = detection["confidence"]
        detection_msg.x = detection["x"]
        detection_msg.y = detection["y"]
        detection_msg.width = detection["width"]
        detection_msg.height = detection["height"]
        detection_array.detections.append(detection_msg)
    publisher.publish(detection_array)


def draw_detections(frame, detections):
    height, width = frame.shape[:2]
    for detection in detections:
        x1 = max(0, min(width - 1, int(detection["x"])))
        y1 = max(0, min(height - 1, int(detection["y"])))
        x2 = max(0, min(width - 1, int(detection["x"] + detection["width"])))
        y2 = max(0, min(height - 1, int(detection["y"] + detection["height"])))
        cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
        text = f"{detection['label']} {detection['confidence']:.0%}"
        cv2.putText(frame, text, (x1, max(80, y1 - 8)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
