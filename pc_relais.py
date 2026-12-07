"""Relais PC : surveille l'ESP32, récupère chaque nouvelle capture et l'envoie au modèle.

Chaîne : ESP32 (/status, /image.bmp) -> ce script -> FastAPI /detect
         -> publish_result -> ESP32 POST /message (page + Blynk)

Usage (le serveur FastAPI doit déjà tourner) :
    .\\venv\\Scripts\\python.exe pc_relais.py 192.168.4.1
    .\\venv\\Scripts\\python.exe pc_relais.py 192.168.4.1 http://127.0.0.1:8000/detect

Prérequis : pip install httpx
"""
import sys
import time

import httpx

ESP = "http://" + (sys.argv[1] if len(sys.argv) > 1 else "192.168.4.1")
API = sys.argv[2] if len(sys.argv) > 2 else "http://127.0.0.1:8000/detect"


def main() -> None:
    print(f"ESP32 : {ESP}   |   modèle : {API}")
    print("En attente d'une capture (bouton GPIO19 ou bouton Capturer de la page)...")
    last = 0
    with httpx.Client(timeout=30) as c:
        while True:
            try:
                # /status = distance;niveau;nb_captures;erreur;texte_modele;compteur_modele
                n = int(c.get(f"{ESP}/status", timeout=3).text.split(";")[2])
                if n > 0 and n != last:
                    bmp = c.get(f"{ESP}/image.bmp").content
                    t0 = time.perf_counter()
                    r = c.post(API, files={"file": ("capture.bmp", bmp, "image/bmp")})
                    r.raise_for_status()
                    data = r.json()
                    print(f"Capture n°{n} -> {data['summary']!r}  "
                          f"({data['processing_time_ms']} ms modèle, "
                          f"{(time.perf_counter() - t0) * 1000:.0f} ms total)")
                    last = n
            except Exception as e:
                print("Erreur :", e)
            time.sleep(1)


if __name__ == "__main__":
    main()
