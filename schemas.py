from typing import Optional
from pydantic import BaseModel

class DetectedObject(BaseModel):
    label: str
    label_fr: str
    confidence: float
    box: list[float]
    position: str
    distance: str

class DetectionResponse(BaseModel):
    objects: list[DetectedObject]
    summary: str
    processing_time_ms: float
    thumbnail: Optional[str] = None   # miniature WebP base64 (page Arduino)
    blynk: Optional[str] = None       # "HH:MM:SS texte|miniature" prêt pour V4, None si quota
