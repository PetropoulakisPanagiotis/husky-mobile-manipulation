"""Reusable, ROS-independent vision-language inference engine."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Union

from PIL import Image, ImageOps

ImageInput = Union[Image.Image, str, Path]


@dataclass(frozen=True)
class HskyVLMConfig:
    """Small CPU-first configuration for SmolVLM image-to-text inference."""

    model_id: str = "HuggingFaceTB/SmolVLM-500M-Instruct"
    device: str = "cpu"
    cpu_threads: int = 4
    max_new_tokens: int = 128
    max_image_side: int = 640
    processor_longest_edge: int = 512

    def __post_init__(self) -> None:
        if not self.model_id.strip():
            raise ValueError("model_id cannot be empty")
        if self.device not in ("cpu", "cuda"):
            raise ValueError("device must be 'cpu' or 'cuda'")
        if self.cpu_threads < 1:
            raise ValueError("cpu_threads must be >= 1")
        if not 1 <= self.max_new_tokens <= 2048:
            raise ValueError("max_new_tokens must be in [1, 2048]")
        if self.max_image_side < 64:
            raise ValueError("max_image_side must be >= 64")
        if self.processor_longest_edge < 64:
            raise ValueError("processor_longest_edge must be >= 64")


class HskyVLMEngine:
    """Load a VLM once, then answer questions about disk or PIL images.

    This class has *no ROS imports*. It can be reused from normal Python code,
    ROS 2 nodes, tests, or a future remote inference service.

    Image descriptions are unverified model observations, not safety evidence.
    """

    def __init__(self, config: HskyVLMConfig | None = None) -> None:
        self.config = config or HskyVLMConfig()

        # Import large inference dependencies only when creating an engine.
        # ROS 2 nodes can start and report meaningful errors before loading.
        try:
            import torch
            from transformers import AutoModelForImageTextToText, AutoProcessor
        except ImportError as exc:
            raise RuntimeError(
                "Missing VLM dependencies. Install requirements-cpu.txt "
                "and a compatible CPU PyTorch wheel."
            ) from exc

        if self.config.device == "cuda" and not torch.cuda.is_available():
            raise RuntimeError("CUDA was requested but torch.cuda.is_available() is False")

        if self.config.device == "cpu":
            torch.set_num_threads(self.config.cpu_threads)

        self._torch = torch
        self.processor = AutoProcessor.from_pretrained(
            self.config.model_id,
            size={"longest_edge": self.config.processor_longest_edge},
        )
        self.model = AutoModelForImageTextToText.from_pretrained(
            self.config.model_id,
            dtype=torch.float32 if self.config.device == "cpu" else torch.float16,
            attn_implementation="eager" if self.config.device == "cpu" else "sdpa",
        ).to(self.config.device)
        self.model.eval()

    def generate(self, image: ImageInput, prompt: str) -> str:
        """Return model-generated text for a PIL image or a file path.

        Raises ValueError for an empty prompt, FileNotFoundError for a missing
        file, and propagates any model/processor inference errors.
        """
        if not isinstance(prompt, str) or not prompt.strip():
            raise ValueError("prompt must be a non-empty string")

        rgb_image = self._prepare_image(image)

        messages = [
            {
                "role": "user",
                "content": [
                    {"type": "image"},
                    {"type": "text", "text": prompt.strip()},
                ],
            }
        ]
        chat_prompt = self.processor.apply_chat_template(
            messages,
            add_generation_prompt=True,
            tokenize=False,
        )
        inputs = self.processor(
            text=chat_prompt,
            images=[rgb_image],
            return_tensors="pt",
        )
        inputs = {key: tensor.to(self.config.device) for key, tensor in inputs.items()}

        with self._torch.inference_mode():
            generated = self.model.generate(
                **inputs,
                max_new_tokens=self.config.max_new_tokens,
                do_sample=False,
            )

        # Decode only newly generated tokens, not the image/prompt prefix.
        prefix_length = inputs["input_ids"].shape[-1]
        answer = self.processor.decode(
            generated[0][prefix_length:],
            skip_special_tokens=True,
        )
        return answer.strip()

    def generate_from_path(self, image_path: str | Path, prompt: str) -> str:
        """Convenience wrapper around generate() for filesystem images."""
        return self.generate(image_path, prompt)

    def _prepare_image(self, image: ImageInput) -> Image.Image:
        if isinstance(image, (str, Path)):
            path = Path(image).expanduser()
            if not path.is_file():
                raise FileNotFoundError(f"Image not found: {path}")
            with Image.open(path) as source:
                prepared = ImageOps.exif_transpose(source).convert("RGB")
        elif isinstance(image, Image.Image):
            prepared = ImageOps.exif_transpose(image).convert("RGB")
        else:
            raise TypeError("image must be a PIL.Image.Image or a file path")

        prepared.thumbnail(
            (self.config.max_image_side, self.config.max_image_side),
            Image.Resampling.LANCZOS,
        )
        return prepared
