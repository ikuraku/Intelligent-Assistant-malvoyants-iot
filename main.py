import io, time
from fastapi import FastAPI, File, UploadFile, HTTPException, BackgroundTasks
from PIL import Image
from .detector import ObjectDetector
from .schemas import DetectionResponse
from .utils import build_summary
from .fallback_detector import PromptFreeDetector, CascadeDetector
from .ground import SidewalkAnalyzer
from .blynk import publish_result
from .blynk import archive, arduino_payload
sidewalk = SidewalkAnalyzer()

app = FastAPI(title="BlindAssist AI")
detector = CascadeDetector(ObjectDetector(), PromptFreeDetector())       # chargé une seule fois au démarrage


@app.get("/health")
def health():
    return {"status": "ok"}



@app.post("/detect", response_model=DetectionResponse)
async def detect(
    background_tasks: BackgroundTasks,
    file: UploadFile = File(...),
    arduino: bool = False,
):
    if not (file.content_type or "").startswith("image/"):
        raise HTTPException(400, "Le fichier doit être une image")
    start = time.perf_counter()
    image = Image.open(io.BytesIO(await file.read())).convert("RGB")
    objects = detector.detect(image)
    summary = build_summary(objects) + sidewalk.describe(image)

    background_tasks.add_task(archive, image, summary)      # historique local
    thumbnail, blynk = arduino_payload(image, summary) if arduino else (None, None)

    return DetectionResponse(
        objects=objects,
        summary=summary,
        processing_time_ms=round((time.perf_counter() - start) * 1000, 1),
        thumbnail=thumbnail,
        blynk=blynk,
    )
