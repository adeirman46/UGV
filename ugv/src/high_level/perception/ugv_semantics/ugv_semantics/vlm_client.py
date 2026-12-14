"""Ask a VLM about one image; get back a validated terrain table. No ROS.

Two backends behind one call, `client.assess(rgb)`:

  OpenAICompatClient    vLLM's OpenAI-compatible server (the `vlm` compose
                        service). The production path: JSON is enforced during
                        decoding by the schema, batching and CUDA graphs are
                        vLLM's problem, and the model lives in its own process,
                        so a VLM crash does not take a ROS node with it.

  TransformersClient    The model in-process through Hugging Face transformers.
                        For testing on a machine with no server, and as the
                        fallback the plan calls for. Slower, and the JSON is
                        only requested, not enforced — parse_assessment() is
                        what keeps a bad answer out.

Both return a VlmResult and never raise for a bad answer or a dead server: the
semantic loop is allowed to be slow or wrong, never to stop the vehicle's node.
"""

from __future__ import annotations

import base64
import io
import json
import time
import urllib.error
import urllib.request
from dataclasses import dataclass
from typing import List, Optional

import numpy as np

from .terrain_schema import (SCHEMA, Assessment, parse_assessment,
                             system_prompt, user_prompt, DEFAULT_VEHICLE)


@dataclass
class VlmResult:
    assessment: Optional[Assessment]
    raw: str
    latency_s: float
    error: str = ""

    @property
    def ok(self) -> bool:
        return self.assessment is not None


def _resize_max_side(rgb: np.ndarray, max_side: int):
    from PIL import Image
    img = Image.fromarray(rgb)
    w, h = img.size
    scale = max_side / float(max(w, h))
    if scale < 1.0:
        img = img.resize((max(1, round(w * scale)), max(1, round(h * scale))), Image.BILINEAR)
    return img


def encode_jpeg_b64(rgb: np.ndarray, max_side: int = 640, quality: int = 85) -> str:
    """Downscaled JPEG, base64. 640 px on the long side is ~250 vision tokens for
    Qwen3-VL-family models: prefill stays well under a second, and terrain does
    not need more pixels than that to be told apart."""
    buf = io.BytesIO()
    _resize_max_side(rgb, max_side).save(buf, format="JPEG", quality=quality)
    return base64.b64encode(buf.getvalue()).decode("ascii")


class OpenAICompatClient:
    def __init__(self, base_url: str = "http://127.0.0.1:8000/v1", model: str = "ugv-vlm",
                 timeout_s: float = 30.0, max_tokens: int = 400, temperature: float = 0.0,
                 image_max_side: int = 640, enforce_schema: bool = True,
                 vehicle: str = DEFAULT_VEHICLE, api_key: str = "EMPTY") -> None:
        self.base_url = base_url.rstrip("/")
        self.model = model
        self.timeout_s = timeout_s
        self.max_tokens = max_tokens
        self.temperature = temperature
        self.image_max_side = image_max_side
        self.enforce_schema = enforce_schema
        self.system = system_prompt(vehicle)
        self.api_key = api_key

    def _post(self, path: str, body: dict) -> dict:
        req = urllib.request.Request(
            self.base_url + path, data=json.dumps(body).encode("utf-8"),
            headers={"Content-Type": "application/json",
                     "Authorization": f"Bearer {self.api_key}"}, method="POST")
        with urllib.request.urlopen(req, timeout=self.timeout_s) as resp:
            return json.loads(resp.read().decode("utf-8"))

    def models(self) -> List[str]:
        """Served model names; empty if the server is not answering."""
        try:
            with urllib.request.urlopen(self.base_url + "/models", timeout=5.0) as resp:
                return [m["id"] for m in json.loads(resp.read().decode("utf-8")).get("data", [])]
        except Exception:
            return []

    def request_body(self, rgb: np.ndarray, context: str = "") -> dict:
        image_url = "data:image/jpeg;base64," + encode_jpeg_b64(rgb, self.image_max_side)
        body = {
            "model": self.model,
            "messages": [
                {"role": "system", "content": self.system},
                # Media BEFORE text: the order Cosmos-Reason2 was trained on.
                {"role": "user", "content": [
                    {"type": "image_url", "image_url": {"url": image_url}},
                    {"type": "text", "text": self.user_text(context)},
                ]},
            ],
            "max_tokens": self.max_tokens,
            "temperature": self.temperature,
        }
        if self.enforce_schema:
            # Constrained decoding from the FIRST token. That also means no
            # <think> preamble: a reasoning model goes straight to the table,
            # which is what keeps an 8B model near a few seconds per answer on
            # the Spark's 273 GB/s of memory bandwidth.
            body["response_format"] = {
                "type": "json_schema",
                "json_schema": {"name": "terrain_assessment", "schema": SCHEMA, "strict": True},
            }
        return body

    def user_text(self, context: str = "") -> str:
        """The user prompt as sent (vlm_node shows it on /ugv/semantics/vlm_debug)."""
        return user_prompt(context)

    def assess(self, rgb: np.ndarray, context: str = "") -> VlmResult:
        t0 = time.monotonic()
        try:
            reply = self._post("/chat/completions", self.request_body(rgb, context))
            text = reply["choices"][0]["message"].get("content") or ""
        except urllib.error.HTTPError as exc:
            detail = exc.read().decode("utf-8", "replace")[:300]
            return VlmResult(None, "", time.monotonic() - t0, f"HTTP {exc.code}: {detail}")
        except urllib.error.URLError as exc:
            if isinstance(exc.reason, ConnectionRefusedError):
                # Nothing listening yet: after a boot vLLM loads the model for several minutes (2026-12-13:
                # the raw "Connection refused" read as a broken VLM).
                return VlmResult(None, "", time.monotonic() - t0,
                                 f"the VLM server is not up yet at {self.base_url} (after a boot it loads the model "
                                 "for a few minutes; SAM 3.1 keeps the fixed labels meanwhile). "
                                 "Log: ~/.cache/ugv/vlm_serve.log")
            return VlmResult(None, "", time.monotonic() - t0, f"{type(exc).__name__}: {exc}")
        except Exception as exc:  # timeout, bad JSON envelope
            return VlmResult(None, "", time.monotonic() - t0, f"{type(exc).__name__}: {exc}")
        latency = time.monotonic() - t0
        try:
            return VlmResult(parse_assessment(text), text, latency)
        except ValueError as exc:
            return VlmResult(None, text, latency, f"unparseable answer: {exc}")


class TransformersClient:
    """The model in this process. Loaded on first use, which takes a while."""

    def __init__(self, model_id: str = "nvidia/Cosmos-Reason2-8B", device: str = "cuda",
                 dtype: str = "bfloat16", max_new_tokens: int = 400,
                 image_max_side: int = 640, vehicle: str = DEFAULT_VEHICLE) -> None:
        self.model_id = model_id
        self.device = device
        self.dtype = dtype
        self.max_new_tokens = max_new_tokens
        self.image_max_side = image_max_side
        self.system = system_prompt(vehicle)
        self._model = None
        self._processor = None

    def _load(self) -> None:
        import torch
        import transformers
        dtype = getattr(torch, self.dtype)
        # AutoModelForImageTextToText resolves Qwen3-VL and Cosmos-Reason2 (a
        # Qwen3-VL post-train) alike, so the class is not hard-coded here.
        self._model = transformers.AutoModelForImageTextToText.from_pretrained(
            self.model_id, dtype=dtype, device_map=self.device, attn_implementation="sdpa")
        self._model.eval()
        self._processor = transformers.AutoProcessor.from_pretrained(self.model_id)

    def assess(self, rgb: np.ndarray, context: str = "") -> VlmResult:
        t0 = time.monotonic()
        try:
            if self._model is None:
                self._load()
            import torch
            image = _resize_max_side(rgb, self.image_max_side)
            messages = [
                {"role": "system", "content": [{"type": "text", "text": self.system}]},
                {"role": "user", "content": [
                    {"type": "image", "image": image},
                    {"type": "text", "text": user_prompt(context)},
                ]},
            ]
            inputs = self._processor.apply_chat_template(
                messages, tokenize=True, add_generation_prompt=True,
                return_dict=True, return_tensors="pt").to(self._model.device)
            with torch.inference_mode():
                out = self._model.generate(**inputs, max_new_tokens=self.max_new_tokens,
                                           do_sample=False)
            new = out[:, inputs["input_ids"].shape[1]:]
            text = self._processor.batch_decode(new, skip_special_tokens=True)[0]
        except Exception as exc:
            return VlmResult(None, "", time.monotonic() - t0, f"{type(exc).__name__}: {exc}")
        latency = time.monotonic() - t0
        try:
            return VlmResult(parse_assessment(text), text, latency)
        except ValueError as exc:
            return VlmResult(None, text, latency, f"unparseable answer: {exc}")


def make_client(backend: str, **kw):
    if backend == "openai":
        return OpenAICompatClient(**{k: v for k, v in kw.items() if k in (
            "base_url", "model", "timeout_s", "max_tokens", "temperature",
            "image_max_side", "enforce_schema", "vehicle")})
    if backend == "transformers":
        return TransformersClient(**{k: v for k, v in kw.items() if k in (
            "model_id", "device", "dtype", "max_new_tokens", "image_max_side", "vehicle")})
    raise ValueError(f"unknown VLM backend {backend!r}: openai | transformers")
