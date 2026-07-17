#!/usr/bin/env python3
"""LocateAnything-3B HTTP 推理服务（FastAPI）。

启动示例：
    conda activate locateanything
    cd /path/to/Embodied
    python tool/locateanything_server.py

或：
    cd /path/to/Embodied && python -m uvicorn tool.locateanything_server:app --host 0.0.0.0 --port 8765
    （需先将 lib/ 加入 PYTHONPATH）
"""

from __future__ import annotations

import base64
import io
import os
import sys
import time
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Literal, Optional

_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(_ROOT / "lib"))
import lib.emb_path  # noqa: F401

from fastapi import FastAPI, Header, HTTPException
from pydantic import BaseModel, Field
from PIL import Image

from tool.detect.detect_by_text import sanitize_boxes
from lib.vision.vlm import LocateAnythingWorker

# =============================================================================
# 服务配置（环境变量可覆盖）
# =============================================================================

MODEL_PATH = os.environ.get("LA_MODEL_PATH", os.path.expanduser("~/models/LocateAnything-3B"))
HOST = os.environ.get("LA_HOST", "0.0.0.0")
PORT = int(os.environ.get("LA_PORT", "8765"))
API_KEY = os.environ.get("LA_API_KEY", "")  # 非空则要求请求头 X-API-Key

_worker: LocateAnythingWorker | None = None


def _check_api_key(x_api_key: Optional[str]) -> None:
    if API_KEY and x_api_key != API_KEY:
        raise HTTPException(status_code=401, detail="Invalid or missing X-API-Key")


def _decode_image(image_base64: str) -> Image.Image:
    try:
        raw = base64.b64decode(image_base64, validate=True)
        return Image.open(io.BytesIO(raw)).convert("RGB")
    except Exception as exc:
        raise HTTPException(status_code=400, detail=f"Invalid image_base64: {exc}") from exc


def _run_detect(
    image: Image.Image,
    text: str,
    mode: str,
    infer_scale: float,
    verbose: bool,
) -> dict:
    assert _worker is not None
    w, h = image.size
    if infer_scale < 1.0:
        nw, nh = max(1, int(w * infer_scale)), max(1, int(h * infer_scale))
        infer_rgb = image.resize((nw, nh), Image.BILINEAR)
    else:
        infer_rgb = image

    result, gpu_ms = _worker.run_mode(infer_rgb, text, mode, verbose=verbose)

    answer = result.get("answer", "")
    boxes = _worker.parse_boxes(answer, infer_rgb.width, infer_rgb.height)
    points = _worker.parse_points(answer, infer_rgb.width, infer_rgb.height)
    boxes = sanitize_boxes(boxes, infer_rgb.width, infer_rgb.height)

    if infer_scale < 1.0:
        sx, sy = w / infer_rgb.width, h / infer_rgb.height
        for box in boxes:
            box["x1"] *= sx
            box["y1"] *= sy
            box["x2"] *= sx
            box["y2"] *= sy
        for pt in points:
            pt["x"] *= sx
            pt["y"] *= sy

    return {"answer": answer, "boxes": boxes, "points": points, "gpu_ms": gpu_ms}


class DetectRequest(BaseModel):
    text: str = Field(..., description="检测目标描述")
    mode: Literal["phrase", "single", "category"] = "phrase"
    infer_scale: float = Field(1.0, ge=0.1, le=1.0)
    verbose: bool = False
    image_base64: str = Field(..., description="JPEG/PNG base64（不含 data: 前缀）")


class DetectResponse(BaseModel):
    answer: str
    boxes: list[dict]
    points: list[dict]
    infer_ms: float
    gpu_ms: Optional[float] = None
    image_width: int
    image_height: int


@asynccontextmanager
async def lifespan(_app: FastAPI):
    global _worker
    print(f"Loading LocateAnything from {MODEL_PATH} ...")
    t0 = time.time()
    _worker = LocateAnythingWorker(MODEL_PATH)
    print(f"Model loaded in {time.time() - t0:.1f}s")
    yield
    _worker = None


app = FastAPI(title="LocateAnything-3B Service", version="1.0", lifespan=lifespan)


@app.get("/health")
def health():
    gpu_name = "unknown"
    try:
        import torch

        if torch.cuda.is_available():
            gpu_name = torch.cuda.get_device_name(0)
    except Exception:
        pass
    return {
        "status": "ok" if _worker is not None else "loading",
        "model_path": MODEL_PATH,
        "gpu": gpu_name,
    }


@app.post("/v1/detect", response_model=DetectResponse)
def detect(
    req: DetectRequest,
    x_api_key: Optional[str] = Header(default=None, alias="X-API-Key"),
):
    _check_api_key(x_api_key)
    if _worker is None:
        raise HTTPException(status_code=503, detail="Model not loaded")

    image = _decode_image(req.image_base64)
    t0 = time.time()
    out = _run_detect(image, req.text, req.mode, req.infer_scale, req.verbose)
    infer_ms = (time.time() - t0) * 1000.0
    return DetectResponse(
        answer=out["answer"],
        boxes=out["boxes"],
        points=out["points"],
        infer_ms=infer_ms,
        gpu_ms=out.get("gpu_ms"),
        image_width=image.width,
        image_height=image.height,
    )


def main() -> None:
    import uvicorn

    print(f"Starting LocateAnything server on {HOST}:{PORT}")
    print(f"Model: {MODEL_PATH}")
    if API_KEY:
        print("API key auth: enabled (X-API-Key header)")
    uvicorn.run(app, host=HOST, port=PORT, log_level="info")


if __name__ == "__main__":
    main()
