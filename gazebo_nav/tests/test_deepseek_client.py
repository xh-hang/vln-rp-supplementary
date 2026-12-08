import io
import json
import os
import tempfile
import unittest
from unittest.mock import patch

from navcore.deepseek_client import DeepSeekClient, LLMError, extract_json


class FakeResp(io.BytesIO):
    def __enter__(self):
        return self

    def __exit__(self, *a):
        return False


class TestDeepSeekClient(unittest.TestCase):
    def test_extract_json_from_reasoning(self):
        text = '思考...\n{"action":"goto","node_id":3}\n结束'
        self.assertEqual(extract_json(text)["node_id"], 3)

    def test_extract_json_raises(self):
        with self.assertRaises(LLMError):
            extract_json("no json here")
        with self.assertRaises(LLMError):
            extract_json("")

    @patch("urllib.request.urlopen")
    def test_complete_posts_image_data_url(self, urlopen):
        payload = {
            "choices": [{"message": {"content": '{"action":"stop"}'}}],
            "usage": {"prompt_tokens": 10, "completion_tokens": 5},
        }
        urlopen.return_value = FakeResp(json.dumps(payload).encode())
        with tempfile.NamedTemporaryFile(suffix=".png", delete=False) as f:
            f.write(b"\x89PNG fake")
            path = f.name
        try:
            c = DeepSeekClient(api_key="k")
            r = c.complete(
                [{"role": "user", "content": "hi"}], image_path=path
            )
            self.assertEqual(extract_json(r.text)["action"], "stop")
            req = urlopen.call_args[0][0]
            body = req.data.decode()
            self.assertIn("data:image/png;base64,", body)
        finally:
            os.unlink(path)

    @patch("urllib.request.urlopen")
    def test_retry_on_500(self, urlopen):
        class Err(io.BytesIO):
            def __enter__(self):
                raise IOError("500")

            def __exit__(self, *a):
                return False

        ok = FakeResp(
            json.dumps(
                {"choices": [{"message": {"content": "{}"}}], "usage": {}}
            ).encode()
        )
        urlopen.side_effect = [Err(), ok]
        c = DeepSeekClient(api_key="k", max_retries=2)
        self.assertEqual(
            c.complete([{"role": "user", "content": "hi"}]).text, "{}"
        )
        self.assertEqual(urlopen.call_count, 2)


if __name__ == "__main__":
    unittest.main()
