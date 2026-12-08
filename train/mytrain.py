from ultralytics import YOLO

if __name__ == "__main__":
    # Load a model
    model = YOLO("models/yolo11n.pt")  
    model.train(
        data="datasets/data/data.yaml",
        device="xpu:0",
        epochs=40,
        imgsz=512,
        batch=2,
        workers=4,
        amp=False,
     )