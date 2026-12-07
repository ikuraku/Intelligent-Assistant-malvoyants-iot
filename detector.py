from ultralytics import RTDETR
from PIL import Image
from .schemas import DetectedObject
from .utils import LABELS_FR, get_position, get_distance

class ObjectDetector:
    def __init__(self, model_path="models/rtdetr-l.pt", conf=0.5):
        self.model = RTDETR(model_path)
        self.conf = conf

   
    def detect(self, image: Image.Image) -> list[DetectedObject]:
        w, h = image.size
        results = self.model(image, conf=self.conf, verbose=False)[0]
        objects = []
        for box in results.boxes:
            x1, y1, x2, y2 = box.xyxy[0].tolist()
            label = self.model.names[int(box.cls[0])]
            objects.append(DetectedObject(
                label=label,
                label_fr=LABELS_FR.get(label, label),
                confidence=round(float(box.conf[0]), 2),
                box=[x1, y1, x2, y2],
                position=get_position(x1, x2, w),
                distance=get_distance(x1, y1, x2, y2, w, h),
            ))
        return objects