from PIL import Image
from ultralytics import YOLOE

from .schemas import DetectedObject
from .utils import get_position, get_distance

# Nom du modèle (en minuscules) -> français. Les autres classes sont ignorées.
CLASSES_FR = {
    "person": "personne", "man": "personne", "woman": "personne",
    "boy": "personne", "girl": "personne",
    "car": "voiture", "bus": "bus", "truck": "camion",
    "motorcycle": "moto", "bicycle": "vélo",
    "traffic light": "feu tricolore", "stop sign": "panneau stop",
    "traffic sign": "panneau", "street light": "lampadaire",
    "door": "porte", "stairs": "escalier", "window": "fenêtre",
    "tree": "arbre", "waste container": "poubelle", "bench": "banc",
    "chair": "chaise", "table": "table", "desk": "bureau",
    "couch": "canapé", "bed": "lit", "dog": "chien", "cat": "chat",
    "bottle": "bouteille", "backpack": "sac à dos",
    "mobile phone": "téléphone",
    "rock": "rocher", "stone": "pierre", "boulder": "gros rocher",
}


class PromptFreeDetector:
    def __init__(self, model_path="models/yoloe-26s-seg-pf.pt", conf=0.2):
        self.model = YOLOE(model_path)
        self.conf = conf

    def detect(self, image: Image.Image) -> list[DetectedObject]:
        w, h = image.size
        results = self.model(image, conf=self.conf, verbose=False)[0]
        objects = []
        for box in results.boxes:
            label = self.model.names[int(box.cls[0])].lower()
            if label not in CLASSES_FR:
                continue
            x1, y1, x2, y2 = box.xyxy[0].tolist()
            objects.append(DetectedObject(
                label=label,
                label_fr=CLASSES_FR[label],
                confidence=round(float(box.conf[0]), 2),
                box=[x1, y1, x2, y2],
                position=get_position(x1, x2, w),
                distance=get_distance(x1, y1, x2, y2, w, h),
            ))
        return objects


class CascadeDetector:
    def __init__(self, primary, fallback):
        self.primary = primary
        self.fallback = fallback

    def detect(self, image: Image.Image) -> list[DetectedObject]:
        objects = self.primary.detect(image)
        if objects:
            return objects
        print("Aucun objet : bascule vers YOLOE prompt-free")
        return self.fallback.detect(image)