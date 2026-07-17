from __future__ import annotations
# Copyright (c) 2026, NVIDIA CORPORATION.  All rights reserved.
#
# NVIDIA CORPORATION and its licensors retain all intellectual property
# and proprietary rights in and to this software, related documentation
# and any modifications thereto.  Any use, reproduction, disclosure or
# distribution of this software and related documentation without an express
# license agreement from NVIDIA CORPORATION is strictly prohibited.

"""
locateanything_worker.py - A reusable worker for LocateAnything inference.
"""
import os
import re
from typing import Optional, Sequence, Union

# huggingface_hub >= 0.36 validates repo_id in try_to_load_from_cache, which
# rejects local absolute paths. Monkey-patch validate_repo_id to accept them
# before transformers triggers the import.
import huggingface_hub.utils._validators as _hf_validators
_orig_validate_repo_id = _hf_validators.validate_repo_id

def _patched_validate_repo_id(repo_id: str) -> None:
    if isinstance(repo_id, str) and repo_id.startswith("/") and os.path.isdir(repo_id):
        return
    return _orig_validate_repo_id(repo_id)

_hf_validators.validate_repo_id = _patched_validate_repo_id

import torch
from PIL import Image
from transformers import AutoConfig, AutoModel, AutoTokenizer, AutoProcessor


class LocateAnythingWorker:
    """Stateful worker that loads the model once and serves perception queries."""

    def __init__(
        self,
        model_path: str,
        device: str = "cuda",
        dtype=torch.bfloat16,
        use_batch_runtime: bool = False,
        attn: str = "la_flash",
        vision_attn: str = "auto",
        scheduler: str = "pipeline",
        group_size: int = 0,
        strict_attn: bool = False,
        attn_implementation: str = "sdpa",
    ):
        self.device = device
        self.dtype = dtype
        self.use_batch_runtime = use_batch_runtime
        self.scheduler = scheduler
        self.group_size = group_size

        if use_batch_runtime:
            self._init_batch_runtime(
                model_path=model_path,
                attn=attn,
                vision_attn=vision_attn,
                scheduler=scheduler,
                group_size=group_size,
                strict_attn=strict_attn,
            )
            return

        # huggingface_hub >= 0.36 validates repo_id even for local paths — set
        # HF_HUB_OFFLINE so cached_file / try_to_load_from_cache skip the check.
        _prev_offline = os.environ.get("HF_HUB_OFFLINE")
        os.environ["HF_HUB_OFFLINE"] = "1"
        try:
            self.tokenizer = AutoTokenizer.from_pretrained(model_path, trust_remote_code=True, local_files_only=True)
            self.processor = AutoProcessor.from_pretrained(model_path, trust_remote_code=True, local_files_only=True)
            # Non-Hopper GPUs lack magi. Top-level config.json uses magi; if text_config
            # inherits it, decoder layers fall back to flash_attention_2 while
            # Qwen2Model.forward only supports magi/sdpa MTP masks — pin sdpa on both.
            config = AutoConfig.from_pretrained(model_path, trust_remote_code=True, local_files_only=True)
            config._attn_implementation = attn_implementation
            config.text_config._attn_implementation = attn_implementation
            self.model = AutoModel.from_pretrained(
                model_path,
                config=config,
                torch_dtype=dtype,
                trust_remote_code=True,
                local_files_only=True,
            ).to(device).eval()
        finally:
            if _prev_offline is None:
                del os.environ["HF_HUB_OFFLINE"]
            else:
                os.environ["HF_HUB_OFFLINE"] = _prev_offline
        self._ensure_sdpa_runtime(self.model)

    @staticmethod
    def _ensure_sdpa_runtime(model) -> None:
        """Keep Qwen2 mask dispatcher and decoder layers on sdpa for inference."""
        llm = getattr(getattr(model, "language_model", None), "model", None)
        if llm is None:
            return

        impl = getattr(llm, "_attn_implementation", None)
        if impl not in ("magi", "sdpa"):
            llm._attn_implementation = "sdpa"
            if hasattr(llm, "config"):
                llm.config._attn_implementation = "sdpa"

        first_attn = type(llm.layers[0].self_attn).__name__
        if first_attn == "Qwen2SdpaAttention":
            return

        import importlib

        mod = importlib.import_module(type(llm.layers[0].self_attn).__module__)
        sdpa_cls = mod.Qwen2SdpaAttention
        for layer in llm.layers:
            layer.self_attn.__class__ = sdpa_cls
        llm._attn_implementation = "sdpa"
        llm.config._attn_implementation = "sdpa"
        if hasattr(model.config, "text_config"):
            model.config.text_config._attn_implementation = "sdpa"

    def _init_batch_runtime(
        self,
        model_path: str,
        attn: str,
        vision_attn: str,
        scheduler: str,
        group_size: int,
        strict_attn: bool,
    ) -> None:
        """Initialize the optional HF-release batch runtime.

        The batch runtime is shipped with the Hugging Face model repository as
        `batch_utils` and `kernel_utils`. It uses FlashAttention varlen sparse
        range plans for `attn="la_flash"` and does not build a local CUDA
        extension.
        """
        os.environ["LA_FLASH_MODEL"] = model_path
        os.environ["LA_FLASH_ATTN"] = attn
        os.environ["LA_FLASH_VISION_ATTN"] = vision_attn
        os.environ["LA_FLASH_HYBRID_SCHEDULER"] = scheduler
        os.environ["LA_FLASH_HYBRID_GROUP_SIZE"] = str(group_size)
        if strict_attn:
            os.environ["LA_FLASH_STRICT_ATTN"] = "1"

        try:
            from batch_utils import generate_batch_hybrid, get_last_hybrid_stats, load
        except ImportError as exc:
            raise ImportError(
                "Batch inference requires the Hugging Face release files "
                "`batch_utils/` and `kernel_utils/` on PYTHONPATH. Download "
                "nvidia/LocateAnything-3B and run from that directory, or add "
                "the model directory to PYTHONPATH."
            ) from exc

        self._batch_generate = generate_batch_hybrid
        self._batch_stats = get_last_hybrid_stats
        self.tokenizer, self.processor, self.model = load()

    @staticmethod
    def _crop_visual_prompt(
        image: Image.Image,
        box: Sequence[float],
        box_format: str = "normalized_1000",
    ) -> Image.Image:
        if len(box) != 4:
            raise ValueError("visual_prompt_box must contain four coordinates")

        w, h = image.size
        x1, y1, x2, y2 = [float(v) for v in box]
        if box_format == "normalized_1000":
            left = x1 / 1000 * w
            top = y1 / 1000 * h
            right = x2 / 1000 * w
            bottom = y2 / 1000 * h
        elif box_format == "normalized_1":
            left = x1 * w
            top = y1 * h
            right = x2 * w
            bottom = y2 * h
        elif box_format == "pixel":
            left, top, right, bottom = x1, y1, x2, y2
        else:
            raise ValueError("box_format must be 'normalized_1000', 'normalized_1', or 'pixel'")

        left = max(0, min(w - 1, round(left)))
        top = max(0, min(h - 1, round(top)))
        right = max(left + 1, min(w, round(right)))
        bottom = max(top + 1, min(h, round(bottom)))
        return image.crop((left, top, right, bottom)).convert("RGB")

    @staticmethod
    def _replace_visual_prompt_text(
        question: str,
        placeholder: str,
        replace_text: Optional[str],
    ) -> str:
        if replace_text:
            if replace_text not in question:
                raise ValueError(f"replace_text={replace_text!r} was not found in question")
            return question.replace(replace_text, placeholder, 1)

        for marker in ("<visual_prompt>", "{visual_prompt}"):
            if marker in question:
                return question.replace(marker, placeholder, 1)

        return f"{question}\nVisual prompt: {placeholder}"

    def _build_messages(
        self,
        image: Image.Image,
        question: str,
        visual_prompt: Optional[Union[Image.Image, Sequence[Image.Image]]] = None,
        visual_prompt_box: Optional[Sequence[float]] = None,
        visual_prompt_box_format: str = "normalized_1000",
        replace_text: Optional[str] = None,
    ) -> list[dict]:
        visual_prompts = []
        if visual_prompt_box is not None:
            visual_prompts.append(
                self._crop_visual_prompt(image, visual_prompt_box, visual_prompt_box_format)
            )
        if visual_prompt is not None:
            if isinstance(visual_prompt, Image.Image):
                visual_prompts.append(visual_prompt.convert("RGB"))
            else:
                visual_prompts.extend(img.convert("RGB") for img in visual_prompt)

        if visual_prompts:
            question = self._replace_visual_prompt_text(question, "<image-2>", replace_text)

        content = [
            {"type": "image", "image": image},
            {"type": "text", "text": question},
        ]
        content.extend({"type": "image", "image": prompt_image} for prompt_image in visual_prompts)
        return [{"role": "user", "content": content}]

    @torch.no_grad()
    def _predict_standard(
        self,
        image: Image.Image,
        question: str,
        generation_mode: str,
        max_new_tokens: int,
        temperature: float,
        top_p: float,
        top_k: int,
        repetition_penalty: float,
        verbose: bool,
        visual_prompt: Optional[Union[Image.Image, Sequence[Image.Image]]] = None,
        visual_prompt_box: Optional[Sequence[float]] = None,
        visual_prompt_box_format: str = "normalized_1000",
        replace_text: Optional[str] = None,
    ) -> dict:
        messages = self._build_messages(
            image=image,
            question=question,
            visual_prompt=visual_prompt,
            visual_prompt_box=visual_prompt_box,
            visual_prompt_box_format=visual_prompt_box_format,
            replace_text=replace_text,
        )

        text = self.processor.py_apply_chat_template(
            messages, tokenize=False, add_generation_prompt=True
        )
        images, videos = self.processor.process_vision_info(messages)
        inputs = self.processor(
            text=[text], images=images, videos=videos, return_tensors="pt"
        ).to(self.device)

        pixel_values = inputs["pixel_values"].to(self.dtype)
        input_ids = inputs["input_ids"]
        image_grid_hws = inputs.get("image_grid_hws", None)

        top_k_for_generate = None if top_k <= 0 else top_k

        import time

        if torch.cuda.is_available():
            torch.cuda.synchronize()
        t_gen = time.perf_counter()
        response = self.model.generate(
            pixel_values=pixel_values,
            input_ids=input_ids,
            attention_mask=inputs["attention_mask"],
            image_grid_hws=image_grid_hws,
            tokenizer=self.tokenizer,
            max_new_tokens=max_new_tokens,
            use_cache=True,
            generation_mode=generation_mode,
            temperature=temperature,
            do_sample=True,
            top_p=top_p,
            top_k=top_k_for_generate,
            repetition_penalty=repetition_penalty,
            verbose=verbose,
        )
        if torch.cuda.is_available():
            torch.cuda.synchronize()
        generate_ms = (time.perf_counter() - t_gen) * 1000.0

        result = {"answer": response[0] if isinstance(response, tuple) else response}
        if isinstance(response, tuple) and len(response) >= 3:
            result["history"] = response[1]
            result["stats"] = response[2]
        result["gpu_ms"] = generate_ms
        return result

    @torch.no_grad()
    def predict(
        self,
        image: Image.Image,
        question: str,
        generation_mode: str = "hybrid",
        max_new_tokens: int = 2048,
        temperature: float = 0.7,
        top_p: float = 0.9,
        top_k: int = 0,
        repetition_penalty: float = 1.1,
        verbose: bool = True,
        visual_prompt: Optional[Union[Image.Image, Sequence[Image.Image]]] = None,
        visual_prompt_box: Optional[Sequence[float]] = None,
        visual_prompt_box_format: str = "normalized_1000",
        replace_text: Optional[str] = None,
    ) -> dict:
        """
        Run a single perception query.

        Args:
            image: PIL Image (RGB).
            question: The task prompt (see supported prompts below).
            generation_mode: "fast" (MTP) | "slow" (NTP) | "hybrid".
            max_new_tokens: Maximum tokens to generate.
            temperature: Sampling temperature (0 = greedy).
            top_p: Nucleus sampling probability.
            top_k: Top-k sampling cutoff; 0 disables top-k.
            repetition_penalty: Repetition penalty used by the model sampler.
            verbose: If True, return timing statistics.
            visual_prompt: Optional cropped/reference image prompt. It is inserted
                as image-2 and can replace `replace_text`, `<visual_prompt>`, or
                `{visual_prompt}` in the question.
            visual_prompt_box: Optional box cropped from `image` and used as the
                visual prompt. By default coordinates are normalized to 0-1000.
            visual_prompt_box_format: "normalized_1000", "normalized_1", or "pixel".
            replace_text: Exact text in `question` to replace with image-2.

        Returns:
            dict with keys: "answer", "stats" (optional), "history" (optional).
        """
        has_visual_prompt = visual_prompt is not None or visual_prompt_box is not None
        if self.use_batch_runtime and not has_visual_prompt:
            return self.predict_batch(
                [(image, question)],
                generation_mode=generation_mode,
                max_new_tokens=max_new_tokens,
                temperature=temperature,
                top_p=top_p,
                top_k=top_k,
                repetition_penalty=repetition_penalty,
                verbose=verbose,
            )[0]

        return self._predict_standard(
            image=image,
            question=question,
            generation_mode=generation_mode,
            max_new_tokens=max_new_tokens,
            temperature=temperature,
            top_p=top_p,
            top_k=top_k,
            repetition_penalty=repetition_penalty,
            verbose=verbose,
            visual_prompt=visual_prompt,
            visual_prompt_box=visual_prompt_box,
            visual_prompt_box_format=visual_prompt_box_format,
            replace_text=replace_text,
        )

    @torch.no_grad()
    def predict_batch(
        self,
        requests: list[Union[tuple[Image.Image, str], dict]],
        generation_mode: str = "hybrid",
        max_new_tokens: int = 2048,
        temperature: float = 0.7,
        top_p: float = 0.9,
        top_k: int = 0,
        repetition_penalty: float = 1.1,
        scheduler: Optional[str] = None,
        group_size: Optional[int] = None,
        verbose: bool = True,
    ) -> list[dict]:
        """Run a batch of `(image, question)` perception queries.

        When `use_batch_runtime=True`, this uses the released `batch_utils`
        hybrid scheduler. Otherwise it falls back to serial calls to
        `predict()` for compatibility.
        """
        rows = []
        has_visual_prompt = False
        for item in requests:
            if isinstance(item, dict):
                image = item["image"]
                question = item.get("question", item.get("prompt"))
                if question is None:
                    raise ValueError("batch request dict must contain `question` or `prompt`")
                visual_prompt = item.get("visual_prompt", item.get("visual_prompt_image"))
                visual_prompt_box = item.get("visual_prompt_box")
                visual_prompt_box_format = item.get("visual_prompt_box_format", "normalized_1000")
                replace_text = item.get("replace_text")
            else:
                if len(item) == 2:
                    image, question = item
                    visual_prompt = None
                    visual_prompt_box = None
                    visual_prompt_box_format = "normalized_1000"
                    replace_text = None
                elif len(item) == 3:
                    image, question, visual_prompt = item
                    visual_prompt_box = None
                    visual_prompt_box_format = "normalized_1000"
                    replace_text = None
                else:
                    raise ValueError("batch tuple requests must be (image, question) or (image, question, visual_prompt)")

            has_visual_prompt = has_visual_prompt or visual_prompt is not None or visual_prompt_box is not None
            rows.append(
                {
                    "image": image,
                    "question": question,
                    "visual_prompt": visual_prompt,
                    "visual_prompt_box": visual_prompt_box,
                    "visual_prompt_box_format": visual_prompt_box_format,
                    "replace_text": replace_text,
                }
            )

        if not self.use_batch_runtime or has_visual_prompt:
            return [
                self._predict_standard(
                    image=row["image"],
                    question=row["question"],
                    generation_mode=generation_mode,
                    max_new_tokens=max_new_tokens,
                    temperature=temperature,
                    top_p=top_p,
                    top_k=top_k,
                    repetition_penalty=repetition_penalty,
                    verbose=verbose,
                    visual_prompt=row["visual_prompt"],
                    visual_prompt_box=row["visual_prompt_box"],
                    visual_prompt_box_format=row["visual_prompt_box_format"],
                    replace_text=row["replace_text"],
                )
                for row in rows
            ]

        if generation_mode != "hybrid":
            raise ValueError("batch runtime currently supports generation_mode='hybrid'")

        answers = self._batch_generate(
            [(row["image"], row["question"]) for row in rows],
            temperature=temperature,
            top_p=None if top_p < 0 else top_p,
            top_k=None if top_k <= 0 else top_k,
            repetition_penalty=repetition_penalty,
            max_new_tokens=max_new_tokens,
            scheduler=self.scheduler if scheduler is None else scheduler,
            group_size=self.group_size if group_size is None else group_size,
        )
        stats = self._batch_stats() if verbose else None
        results = []
        for answer in answers:
            row = {"answer": answer}
            if stats is not None:
                row["stats"] = stats
            results.append(row)
        return results

    # ---- Convenience methods for each task ----

    def detect(self, image: Image.Image, categories: list[str], **kwargs) -> dict:
        """Object detection / document layout analysis."""
        cats = "</c>".join(categories)
        prompt = f"Locate all the instances that matches the following description: {cats}."
        return self.predict(image, prompt, **kwargs)

    def detect_visual_prompt(
        self,
        image: Image.Image,
        visual_prompt: Optional[Image.Image] = None,
        visual_prompt_box: Optional[Sequence[float]] = None,
        visual_prompt_box_format: str = "normalized_1000",
        **kwargs,
    ) -> dict:
        """Detect objects matching a visual prompt image.

        `visual_prompt_box` is cropped from `image`; by default its coordinates
        use the model's normalized 0-1000 box format. Alternatively, pass an
        explicit cropped/reference `visual_prompt` image.
        """
        if visual_prompt is None and visual_prompt_box is None:
            raise ValueError("detect_visual_prompt requires visual_prompt or visual_prompt_box")

        prompt = "Detect all the objects in the image that belong to the category set: <visual_prompt>."
        return self.predict(
            image,
            prompt,
            visual_prompt=visual_prompt,
            visual_prompt_box=visual_prompt_box,
            visual_prompt_box_format=visual_prompt_box_format,
            **kwargs,
        )

    def detect_batch(self, requests: list[tuple[Image.Image, Union[list[str], str]]], **kwargs) -> list[dict]:
        """Batch object detection.

        Args:
            requests: list of `(image, categories)` pairs. `categories` can be
                either a list of labels or a pre-joined `"</c>"` string.
        """
        pairs = []
        for image, categories in requests:
            cats = categories if isinstance(categories, str) else "</c>".join(categories)
            prompt = f"Locate all the instances that matches the following description: {cats}."
            pairs.append((image, prompt))
        return self.predict_batch(pairs, **kwargs)

    def ground_single(self, image: Image.Image, phrase: str, **kwargs) -> dict:
        """Phrase grounding — single instance."""
        prompt = f"Locate a single instance that matches the following description: {phrase}."
        return self.predict(image, prompt, **kwargs)

    def ground_multi(self, image: Image.Image, phrase: str, **kwargs) -> dict:
        """Phrase grounding — multiple instances."""
        prompt = f"Locate all the instances that match the following description: {phrase}."
        return self.predict(image, prompt, **kwargs)

    @staticmethod
    def parse_gpu_ms(result: dict) -> Optional[float]:
        """从 predict() 返回中解析模型 generate 阶段 GPU 耗时（毫秒）。"""
        if result.get("gpu_ms") is not None:
            return float(result["gpu_ms"])
        stats = result.get("stats")
        if stats is None:
            return None
        if isinstance(stats, dict):
            if stats.get("gpu_ms") is not None:
                return float(stats["gpu_ms"])
            for key in ("generate_time_s", "generate_time"):
                if stats.get(key) is not None:
                    return float(stats[key]) * 1000.0
        if isinstance(stats, str):
            match = re.search(r"generate_time\(s\)=([\d.]+)", stats)
            if match:
                return float(match.group(1)) * 1000.0
        return None

    def run_mode(
        self,
        image: Image.Image,
        text: str,
        mode: str,
        verbose: bool = False,
    ) -> tuple[dict, Optional[float]]:
        """按 detect 模式推理，并返回 (result, gpu_ms)。"""
        import contextlib
        import io
        import sys

        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            if mode == "category":
                categories = [c.strip() for c in text.split(",") if c.strip()]
                result = self.detect(image, categories, verbose=True)
            elif mode == "single":
                result = self.ground_single(image, text, verbose=True)
            else:
                result = self.ground_multi(image, text, verbose=True)

        if verbose:
            captured = buf.getvalue()
            if captured:
                sys.stdout.write(captured)

        return result, self.parse_gpu_ms(result)

    def ground_text(self, image: Image.Image, phrase: str, **kwargs) -> dict:
        """Text grounding."""
        prompt = f"Please locate the text referred as {phrase}."
        return self.predict(image, prompt, **kwargs)

    def detect_text(self, image: Image.Image, **kwargs) -> dict:
        """Scene text detection."""
        prompt = "Detect all the text in box format."
        return self.predict(image, prompt, **kwargs)

    def ground_gui(self, image: Image.Image, phrase: str, output_type: str = "box", **kwargs) -> dict:
        """GUI grounding (box or point)."""
        if output_type == "point":
            prompt = f"Point to: {phrase}."
        else:
            prompt = f"Locate the region that matches the following description: {phrase}."
        return self.predict(image, prompt, **kwargs)

    def point(self, image: Image.Image, phrase: str, **kwargs) -> dict:
        """Pointing."""
        prompt = f"Point to: {phrase}."
        return self.predict(image, prompt, **kwargs)

    # ---- Utility: parse model output ----

    @staticmethod
    def parse_boxes(answer: str, image_width: int, image_height: int) -> list[dict]:
        """Parse model output into pixel-coordinate bounding boxes.

        Coordinates in model output are normalized integers in [0, 1000].
        """
        boxes = []
        for m in re.finditer(r"<box><(\d+)><(\d+)><(\d+)><(\d+)></box>", answer):
            x1, y1, x2, y2 = [int(g) for g in m.groups()]
            boxes.append({
                "x1": x1 / 1000 * image_width,
                "y1": y1 / 1000 * image_height,
                "x2": x2 / 1000 * image_width,
                "y2": y2 / 1000 * image_height,
            })
        return boxes

    @staticmethod
    def parse_points(answer: str, image_width: int, image_height: int) -> list[dict]:
        """Parse model output into pixel-coordinate points."""
        points = []
        for m in re.finditer(r"<box><(\d+)><(\d+)></box>", answer):
            x, y = int(m.group(1)), int(m.group(2))
            points.append({
                "x": x / 1000 * image_width,
                "y": y / 1000 * image_height,
            })
        return points


# --------------- Usage Example ---------------
if __name__ == "__main__":
    worker = LocateAnythingWorker("nvidia/LocateAnything-3B")
    img = Image.open("example.jpg").convert("RGB")

    # Object Detection
    result = worker.detect(img, ["person", "car", "bicycle"])
    print("Detection:", result["answer"])

    # Phrase Grounding (multiple)
    result = worker.ground_multi(img, "people wearing red shirts")
    print("Grounding:", result["answer"])

    # Scene Text Detection
    result = worker.detect_text(img)
    print("Text Detection:", result["answer"])

    # Pointing
    result = worker.point(img, "the traffic light")
    print("Pointing:", result["answer"])

    # GUI Grounding (point)
    result = worker.ground_gui(img, "the search button", output_type="point")
    print("GUI Point:", result["answer"])

    # Parse structured output
    w, h = img.size
    boxes = LocateAnythingWorker.parse_boxes(result["answer"], w, h)
    print("Parsed boxes:", boxes)

    # Optional batch runtime from the Hugging Face release. Run from the
    # downloaded model directory, or add that directory to PYTHONPATH.
    batch_worker = LocateAnythingWorker(
        "nvidia/LocateAnything-3B",
        use_batch_runtime=True,
        attn="la_flash",
        scheduler="pipeline",
    )
    batch_results = batch_worker.detect_batch([
        (img, ["person", "car"]),
        (img, ["traffic light"]),
    ])
    print("Batch Detection:", [row["answer"] for row in batch_results])

"""LocateAnything 远程 HTTP 客户端（接口与本地 worker 推理部分兼容）。"""

from __future__ import annotations
import base64
import io
import time
from typing import Optional

import httpx
from PIL import Image

from lib.vision.vlm import LocateAnythingWorker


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
