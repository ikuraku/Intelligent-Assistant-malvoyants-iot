from PIL import Image
from ultralytics import YOLO


class SidewalkAnalyzer:
    def __init__(self, model_path="models/yolo26n-sem.pt", min_ratio=0.3):
        self.model = YOLO(model_path)
        self.min_ratio = min_ratio
        self.sidewalk_id = next(
            i for i, n in self.model.names.items() if n == "sidewalk"
        )

    def describe(self, image: Image.Image) -> str:
        result = self.model(image, verbose=False)[0]
        class_map = result.semantic_mask.data.cpu().numpy().squeeze()
        h, w = class_map.shape

        # Bas de l'image = sol proche de l'utilisateur
        ground = class_map[int(h * 0.6):, :]
        zones = {
            "à gauche": ground[:, : w // 3],
            "devant vous": ground[:, w // 3 : 2 * w // 3],
            "à droite": ground[:, 2 * w // 3 :],
        }
        found = [
            name for name, zone in zones.items()
            if (zone == self.sidewalk_id).mean() >= self.min_ratio
        ]
        if not found:
            return ""
        return " Trottoir probable : " + ", ".join(found) + "."