"""DeepSeek (OpenAI-compatible) multimodal client and JSON extraction."""

from __future__ import annotations

import base64
import json
import os
import time
import urllib.error
import urllib.request
from dataclasses import dataclass


class LLMError(Exception):
    pass


@dataclass
class LLMResponse:
    text: str
    prompt_tokens: int
    completion_tokens: int
    latency_s: float


def _image_mime(path: str) -> str:
    ext = os.path.splitext(path)[1].lower()
    if ext == ".png":
        return "image/png"
    return "image/jpeg"


def extract_json(text: str) -> dict:
    """Return the first JSON object in text, tolerating reasoning prefixes."""
    if not text or not text.strip():
        raise LLMError("empty model output")
    try:
        direct = json.loads(text)
        if isinstance(direct, dict):
            return direct
    except Exception:
        pass

    n = len(text)
    for start, ch in enumerate(text):
        if ch != "{":
            continue
        depth = 0
        in_str = False
        escaped = False
        for i in range(start, n):
            c = text[i]
            if in_str:
                if escaped:
                    escaped = False
                elif c == "\\":
                    escaped = True
                elif c == '"':
                    in_str = False
            else:
                if c == '"':
                    in_str = True
                elif c == "{":
                    depth += 1
                elif c == "}":
                    depth -= 1
                    if depth == 0:
                        try:
                            obj = json.loads(text[start : i + 1])
                            if isinstance(obj, dict):
                                return obj
                        except Exception:
                            pass
                        break
    raise LLMError("no JSON object in model output")


class DeepSeekClient:
    def __init__(
        self,
        api_key: str,
        base_url: str = "https://api.deepseek.com/v1",
        model: str = "deepseek-flash",
        timeout_s: int = 120,
        max_retries: int = 2,
    ):
        if not api_key:
            raise LLMError("missing DeepSeek API key")
        self.api_key = api_key
        self.base_url = base_url
        self.model = model
        self.timeout_s = timeout_s
        self.max_retries = max_retries

    def complete(
        self,
        messages: list[dict],
        image_path: str | None = None,
        image_paths: list[str] | None = None,
        max_tokens: int = 1200,
        temperature: float = 0.2,
    ) -> LLMResponse:
        msgs = [dict(m) for m in messages]
        paths: list[str] = []
        if image_paths:
            paths.extend(image_paths)
        elif image_path:
            paths.append(image_path)
        if paths:
            urls = []
            for p in paths:
                with open(p, "rb") as f:
                    b64 = base64.b64encode(f.read()).decode()
                urls.append(
                    f"data:{_image_mime(p)};base64,{b64}"
                )
            for m in reversed(msgs):
                if m.get("role") == "user":
                    text = m.get("content", "")
                    if not isinstance(text, str):
                        text = ""
                    m["content"] = [
                        {"type": "text", "text": text}
                    ] + [
                        {"type": "image_url", "image_url": {"url": u}}
                        for u in urls
                    ]
                    break

        payload = {
            "model": self.model,
            "messages": msgs,
            "max_tokens": max_tokens,
            "temperature": temperature,
        }
        data = json.dumps(payload).encode()
        url = self.base_url.rstrip("/") + "/chat/completions"
        headers = {
            "Authorization": f"Bearer {self.api_key}",
            "Content-Type": "application/json",
        }
        body = None
        last_err: Exception | None = None
        t0 = time.time()
        for attempt in range(self.max_retries + 1):
            req = urllib.request.Request(url, data=data, headers=headers)
            try:
                with urllib.request.urlopen(req, timeout=self.timeout_s) as r:
                    body = json.loads(r.read().decode())
                break
            except urllib.error.HTTPError as e:
                last_err = e
                if e.code in (429, 500, 502, 503, 504) and attempt < self.max_retries:
                    time.sleep(min(2 ** attempt, 4))
                    continue
                raise LLMError(f"DeepSeek HTTP {e.code}") from e
            except (urllib.error.URLError, OSError) as e:
                last_err = e
                if attempt < self.max_retries:
                    time.sleep(min(2 ** attempt, 4))
                    continue
                raise LLMError(f"DeepSeek request failed: {e}") from e
        latency = time.time() - t0
        if body is None:
            raise LLMError(f"DeepSeek request failed: {last_err}")

        choices = body.get("choices") or []
        if not choices:
            raise LLMError("DeepSeek returned no choices")
        text = choices[0].get("message", {}).get("content") or ""
        usage = body.get("usage") or {}
        return LLMResponse(
            text=text,
            prompt_tokens=int(usage.get("prompt_tokens", 0)),
            completion_tokens=int(usage.get("completion_tokens", 0)),
            latency_s=latency,
        )
