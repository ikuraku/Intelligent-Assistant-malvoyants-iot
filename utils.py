LABELS_FR = {
    # Personnes et animaux
    "person": "personne", "dog": "chien", "cat": "chat",
    # Circulation
    "car": "voiture", "bus": "bus", "truck": "camion",
    "motorcycle": "moto", "bicycle": "vélo",
    "traffic light": "feu tricolore", "stop sign": "panneau stop",
    "crosswalk": "passage piéton",
    # Obstacles
    "stairs": "escalier", "door": "porte", "pole": "poteau",
    "pothole": "trou dans le sol", "curb": "bordure de trottoir",
    "traffic cone": "cône de signalisation", "wall": "mur",
    "fence": "clôture", "tree": "arbre", "trash can": "poubelle",
    # Maison
    "chair": "chaise", "bench": "banc", "couch": "canapé",
    "table": "table", "bed": "lit", "window": "fenêtre",
    "sink": "lavabo", "toilet": "toilettes", "refrigerator": "réfrigérateur",
    # Objets personnels
    "bottle": "bouteille", "cup": "tasse", "backpack": "sac à dos",
    "cell phone": "téléphone", "key": "clé", "wallet": "portefeuille",
    "eyeglasses": "lunettes", "potted plant": "plante",
}

def get_position(x1, x2, img_w):
    center = (x1 + x2) / 2 / img_w
    if center < 0.33:
        return "à gauche"
    if center > 0.66:
        return "à droite"
    return "devant vous"

def get_distance(x1, y1, x2, y2, img_w, img_h):
    # Estimation grossière via la surface de la boîte
    ratio = ((x2 - x1) * (y2 - y1)) / (img_w * img_h)
    if ratio > 0.25:
        return "très proche"
    if ratio > 0.08:
        return "proche"
    return "plus loin"

def build_summary(objects):
    if not objects:
        return "Je n'ai reconnu aucun objet. Restez prudent."
    # Les plus proches d'abord
    order = {"très proche": 0, "proche": 1, "plus loin": 2}
    objects = sorted(objects, key=lambda o: order[o.distance])
    parts = [f"{o.label_fr} {o.position}, {o.distance}" for o in objects[:5]]
    return "Attention : " + " ; ".join(parts) + "."