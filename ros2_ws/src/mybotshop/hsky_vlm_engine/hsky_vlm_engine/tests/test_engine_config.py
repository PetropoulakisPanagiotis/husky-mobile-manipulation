import unittest
from contextlib import nullcontext
from types import SimpleNamespace
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

from PIL import Image

from hsky_vlm_engine import HskyVLMConfig, HskyVLMEngine
from hsky_vlm_engine.main import main


class TestEngineConfig(unittest.TestCase):
    def test_interactive_demo_reuses_one_image_and_engine(self):
        with TemporaryDirectory() as directory:
            path = Path(directory) / "basket.png"
            Image.new("RGB", (80, 80)).save(path)
            argv = ["image_demo", "--image", str(path), "--prompt", "First?", "--interactive"]
            with patch("sys.argv", argv), patch("builtins.input", side_effect=["Next?", "q"]), \
                    patch("hsky_vlm_engine.main.HskyVLMEngine") as engine:
                engine.return_value.generate.return_value = "box"
                main()
            engine.assert_called_once()
            first, second = engine.return_value.generate.call_args_list
            self.assertIs(first.args[0], second.args[0])
            self.assertEqual((first.args[1], second.args[1]), ("First?", "Next?"))

    def test_default_model_and_device(self):
        config = HskyVLMConfig()
        self.assertEqual(config.device, "cpu")
        self.assertEqual(config.model_id, "HuggingFaceTB/SmolVLM-500M-Instruct")

    def test_invalid_config_rejected(self):
        for kwargs in (
            {"device": "rocm"},
            {"cpu_threads": 0},
            {"max_new_tokens": 0},
            {"max_image_side": 32},
        ):
            with self.subTest(kwargs=kwargs):
                with self.assertRaises(ValueError):
                    HskyVLMConfig(**kwargs)

    def test_prepare_image_without_model_download(self):
        # Image preprocessing should work without loading a model.
        engine = object.__new__(HskyVLMEngine)
        engine.config = HskyVLMConfig(max_image_side=200)
        with TemporaryDirectory() as directory:
            image_path = Path(directory) / "test.jpg"
            Image.new("RGB", (1000, 800), "white").save(image_path)
            output = engine._prepare_image(image_path)
            self.assertEqual(output.mode, "RGB")
            self.assertLessEqual(max(output.size), 200)

    def test_generate_with_fake_backend(self):
        """Exercise prompt -> processor -> model -> decoded text offline."""
        class FakeTensor:
            shape = (1, 3)

            def to(self, device):
                self.device = device
                return self

        class FakeProcessor:
            def apply_chat_template(self, messages, **kwargs):
                self.messages = messages
                return "templated prompt"

            def __call__(self, **kwargs):
                self.kwargs = kwargs
                return {"input_ids": FakeTensor(), "pixel_values": FakeTensor()}

            def decode(self, tokens, **kwargs):
                return "  metal toolbox  " if tokens == [4, 5] else "unexpected"

        class FakeModel:
            def generate(self, **kwargs):
                self.kwargs = kwargs
                return [[1, 2, 3, 4, 5]]

        engine = object.__new__(HskyVLMEngine)
        engine.config = HskyVLMConfig()
        engine.processor = FakeProcessor()
        engine.model = FakeModel()
        engine._torch = SimpleNamespace(inference_mode=nullcontext)
        response = engine.generate(Image.new("RGB", (80, 80)), "What is visible?")
        self.assertEqual(response, "metal toolbox")
        self.assertEqual(engine.model.kwargs["max_new_tokens"], 128)
        self.assertEqual(engine.processor.messages[0]["content"][1]["text"],
                         "What is visible?")
        with self.assertRaises(ValueError):
            engine.generate(Image.new("RGB", (80, 80)), " ")

    def test_missing_image_rejected(self):
        engine = object.__new__(HskyVLMEngine)
        engine.config = HskyVLMConfig()
        with self.assertRaises(FileNotFoundError):
            engine._prepare_image("/nonexistent/image_for_test.png")


if __name__ == "__main__":
    unittest.main()
