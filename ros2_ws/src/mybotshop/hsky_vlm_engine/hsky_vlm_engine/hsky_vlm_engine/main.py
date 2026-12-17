"""Offline disk-image demo: `ros2 run hsky_vlm_engine image_demo --image ...`."""

from __future__ import annotations

import argparse
import logging
from pathlib import Path

from PIL import Image

from .engine import HskyVLMConfig, HskyVLMEngine

PROMPT = (
    "Describe the visible contents of this image from a construction robot. "
    "Identify possible tools, materials, or containers. "
    "Distinguish clearly visible objects from uncertain guesses. "
    "Do not infer mass, hidden contents, or payload safety from appearance."
)


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Run the Hsky SmolVLM engine on an image saved to disk"
    )
    parser.add_argument(
        "--image", type=Path, default=Path("test_image.jpg"),
        help="Path to the image (default: ./test_image.jpg)",
    )
    parser.add_argument("--cpu-threads", type=int, default=4)
    parser.add_argument("--max-new-tokens", type=int, default=128)
    parser.add_argument("--prompt", default=PROMPT, help="First question about the image")
    parser.add_argument("--interactive", action="store_true", help="Ask more questions about the same image")
    args = parser.parse_args()
    if not args.prompt.strip():
        parser.error("--prompt cannot be empty")

    logging.basicConfig(level=logging.INFO, format="%(levelname)s: %(message)s")
    logger = logging.getLogger("hsky_vlm_demo")

    try:
        # Decode once before loading the model. Follow-up questions use the same frame.
        with Image.open(args.image.expanduser()) as source:
            image = source.copy()

        config = HskyVLMConfig(
            cpu_threads=args.cpu_threads,
            max_new_tokens=args.max_new_tokens,
        )
        logger.info("Loading model %s on %s", config.model_id, config.device)
        vlm = HskyVLMEngine(config)
        prompt = args.prompt
        while True:
            response = vlm.generate(image, prompt)
            print("\n=== HSKY VLM RESPONSE ===")
            print(response or "[No generated text]")
            if not args.interactive:
                break
            try:
                prompt = input("\nNext prompt (Enter/q to quit): ").strip()
            except (EOFError, KeyboardInterrupt):
                break
            if prompt.lower() in {"", "q", "quit", "exit"}:
                break

    except (OSError, ValueError, RuntimeError) as exc:
        logger.error("VLM demo failed: %s", exc)
        raise SystemExit(1) from exc


if __name__ == "__main__":
    main()
