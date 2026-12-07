"""Publication du résultat du modèle : Arduino (page locale + relais Blynk),
puis envoi direct à Blynk en secours. Copie locale de chaque capture."""
import base64
import csv
import io
import logging
import os
import threading
import time
from datetime import datetime
from pathlib import Path
from urllib.parse import urlencode
from urllib.request import Request, urlopen

from PIL import Image

BLYNK_TOKEN = os.getenv("BLYNK_TOKEN", "")                  # Auth Token du device
BLYNK_SERVER = os.getenv("BLYNK_SERVER", "blynk.cloud")     # serveur de votre région
BLYNK_PIN = os.getenv("BLYNK_PIN", "V4")                    # datastream String "Objets"
ARDUINO_URL = os.getenv("ARDUINO_URL", "http://192.168.4.1").rstrip("/")  # adresse de l'ESP32

MAX_BYTES = 1024        # longueur maximale d'une valeur String chez Blynk
MIN_INTERVAL_S = 5      # intervalle minimum entre deux envois à Blynk (quota)
CAPTURES = Path("captures")

log = logging.getLogger("blynk")
_lock = threading.Lock()
_last_blynk = 0.0


def build_parts(image: Image.Image, message: str, now: datetime) -> tuple[str, str]:
    """Retourne ("HH:MM:SS message", miniature WebP en base64).

    Le total "texte|miniature" reste sous 1024 octets (limite d'une String Blynk).
    """
    text = " ".join(message.replace("|", "/").replace(";", ",").split())
    text = text.encode("utf-8")[:200].decode("utf-8", "ignore")
    head = f"{now:%H:%M:%S} {text}"
    room = MAX_BYTES - len(head.encode("utf-8")) - 1     # -1 pour le séparateur '|'

    # On essaie d'abord la meilleure qualité, puis on réduit jusqu'à ce que ça rentre
    for side in (160, 128, 96, 80, 64, 48, 32):
        thumb = image.copy()
        thumb.thumbnail((side, side))
        for quality in (50, 35, 20, 10):
            buf = io.BytesIO()
            thumb.save(buf, "WEBP", quality=quality, method=6)
            b64 = base64.b64encode(buf.getvalue()).decode("ascii")
            if len(b64) <= room:
                return head, b64
    return head, ""      # aucune miniature ne rentre : message seul


def save_local(image: Image.Image, message: str, now: datetime) -> None:
    """Garde l'image en pleine taille et le message sur le PC."""
    CAPTURES.mkdir(exist_ok=True)
    name = f"{now:%Y%m%d_%H%M%S_%f}.jpg"
    image.save(CAPTURES / name, "JPEG", quality=85)
    with open(CAPTURES / "historique.csv", "a", newline="", encoding="utf-8") as f:
        csv.writer(f).writerow([now.isoformat(timespec="seconds"), name, message])


def send_to_arduino(text: str, b64: str, forward: bool) -> str | None:
    """POST /message sur l'ESP32.

    Réponse : "OK" (affiché sur la page ET relayé à Blynk),
              "LOCAL" (affiché sur la page seulement),
              None (Arduino injoignable).
    """
    data = urlencode({"t": text, "img": b64, "fwd": int(forward)}).encode()
    try:
        with urlopen(Request(f"{ARDUINO_URL}/message", data=data), timeout=5) as r:
            return r.read().decode(errors="ignore").strip()
    except OSError as e:
        log.warning("Arduino injoignable (%s) : %s", ARDUINO_URL, e)
        return None


def send_direct_blynk(text: str, b64: str) -> None:
    """Envoi direct à Blynk (secours si l'Arduino n'a pas pu relayer)."""
    if not BLYNK_TOKEN:
        log.warning("BLYNK_TOKEN non défini : rien n'est envoyé à Blynk")
        return
    value = text + ("|" + b64 if b64 else "")
    query = urlencode({"token": BLYNK_TOKEN, BLYNK_PIN: value})
    try:
        with urlopen(f"https://{BLYNK_SERVER}/external/api/update?{query}", timeout=10):
            pass
    except OSError as e:  # inclut les erreurs HTTP et réseau
        detail = e.read().decode(errors="ignore") if hasattr(e, "read") else e
        log.error("Envoi Blynk échoué : %s", detail)


def publish_result(image: Image.Image, message: str) -> None:
    """Appelée après la réponse /detect (BackgroundTasks)."""
    global _last_blynk
    now = datetime.now()

    try:
        save_local(image, message, now)
    except OSError as e:
        log.error("Sauvegarde locale impossible : %s", e)

    text, b64 = build_parts(image, message, now)

    # La page de l'Arduino est toujours mise à jour ; Blynk seulement si le quota le permet
    with _lock:
        due = time.monotonic() - _last_blynk >= MIN_INTERVAL_S
        if due:
            _last_blynk = time.monotonic()

    reply = send_to_arduino(text, b64, forward=due)
    if due and reply != "OK":       # l'Arduino n'a pas pu relayer : envoi direct
        send_direct_blynk(text, b64)
def archive(image: Image.Image, message: str) -> None:
    """Copie locale de la capture (tâche de fond)."""
    try:
        save_local(image, message, datetime.now())
    except OSError as e:
        log.error("Sauvegarde locale impossible : %s", e)


def arduino_payload(image: Image.Image, message: str) -> tuple[str | None, str | None]:
    """Retourne (miniature, valeur V4).

    La miniature est toujours fournie (page de l'Arduino).
    La valeur V4 vaut None si le quota Blynk (MIN_INTERVAL_S) n'est pas écoulé.
    """
    global _last_blynk
    text, b64 = build_parts(image, message, datetime.now())
    with _lock:
        due = time.monotonic() - _last_blynk >= MIN_INTERVAL_S
        if due:
            _last_blynk = time.monotonic()
    blynk = None
    if due:
        blynk = text + ("|" + b64 if b64 else "")
    return (b64 or None), blynk