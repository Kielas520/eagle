"""LocateAnything 远程 HTTP 客户端（接口与本地 worker 推理部分兼容）。"""

from __future__ import annotations

import base64
import io
import time
from typing import Optional

import httpx
from PIL import Image

from locateanything_worker import LocateAnythingWorker


class LocateAnythingRemoteClient:
    """调用 locateanything_server 的 /v1/detect。"""

    parse_boxes = staticmethod(LocateAnythingWorker.parse_boxes)
    parse_points = staticmethod(LocateAnythingWorker.parse_points)

    def __init__(
        self,
        base_url: str,
        timeout: float = 120.0,
        api_key: Optional[str] = None,
    ):
        self.base_url = base_url.rstrip("/")
        self.timeout = timeout
        self.api_key = api_key or None
        self._timeout = httpx.Timeout(timeout, connect=min(10.0, timeout))
        self._health_timeout = httpx.Timeout(10.0, connect=5.0)
        self._client = httpx.Client(timeout=self._timeout)

    def close(self) -> None:
        self._client.close()

    def health(self) -> dict:
        r = self._client.get(f"{self.base_url}/health", timeout=self._health_timeout)
        r.raise_for_status()
        return r.json()

    def _post_detect(
        self,
        image: Image.Image,
        text: str,
        mode: str,
        infer_scale: float = 1.0,
        verbose: bool = False,
    ) -> dict:
        buf = io.BytesIO()
        image.save(buf, format="JPEG", quality=90)
        payload = {
            "text": text,
            "mode": mode,
            "infer_scale": infer_scale,
            "verbose": verbose,
            "image_base64": base64.b64encode(buf.getvalue()).decode("ascii"),
        }
        headers = {}
        if self.api_key:
            headers["X-API-Key"] = self.api_key
        t0 = time.time()
        r = self._client.post(f"{self.base_url}/v1/detect", json=payload, headers=headers)
        r.raise_for_status()
        data = r.json()
        data["_client_ms"] = (time.time() - t0) * 1000.0
        return data

    def ground_multi(self, image: Image.Image, phrase: str, **kwargs) -> dict:
        data = self._post_detect(
            image,
            phrase,
            "phrase",
            infer_scale=kwargs.get("infer_scale", 1.0),
            verbose=kwargs.get("verbose", False),
        )
        return {"answer": data["answer"], "stats": {"infer_ms": data.get("infer_ms"), "gpu_ms": data.get("gpu_ms")}}

    def ground_single(self, image: Image.Image, phrase: str, **kwargs) -> dict:
        data = self._post_detect(
            image,
            phrase,
            "single",
            infer_scale=kwargs.get("infer_scale", 1.0),
            verbose=kwargs.get("verbose", False),
        )
        return {"answer": data["answer"], "stats": {"infer_ms": data.get("infer_ms"), "gpu_ms": data.get("gpu_ms")}}

    def detect(self, image: Image.Image, categories: list[str], **kwargs) -> dict:
        text = ",".join(categories)
        data = self._post_detect(
            image,
            text,
            "category",
            infer_scale=kwargs.get("infer_scale", 1.0),
            verbose=kwargs.get("verbose", False),
        )
        return {"answer": data["answer"], "stats": {"infer_ms": data.get("infer_ms"), "gpu_ms": data.get("gpu_ms")}}

    def detect_remote(
        self,
        image: Image.Image,
        text: str,
        mode: str,
        infer_scale: float = 1.0,
        verbose: bool = False,
    ) -> tuple[str, list[dict], list[dict], Optional[float]]:
        """与 infer_boxes 相同返回：(answer, boxes, points, gpu_ms)。"""
        data = self._post_detect(image, text, mode, infer_scale, verbose)
        gpu_ms = data.get("gpu_ms")
        return (
            data["answer"],
            data["boxes"],
            data["points"],
            float(gpu_ms) if gpu_ms is not None else None,
        )
