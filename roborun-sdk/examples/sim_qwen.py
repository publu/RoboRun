"""Offline local OpenAI chat endpoint for local Qwen3-VL weights."""

import base64
import io
from importlib import import_module
import json
import argparse
import time
from http.server import BaseHTTPRequestHandler, HTTPServer

from PIL import Image

MODEL = "Qwen/Qwen3-VL-2B-Instruct"


class Chat(BaseHTTPRequestHandler):
    def reply(self, code, **value):
        data = json.dumps(value).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if self.path == "/v1/models" and self.headers.get("Host") == "127.0.0.1:18080" and not self.headers.get("Origin"):
            self.reply(200, data=[dict(id=MODEL)])
        else:
            self.reply(404, error="Unknown route")

    def do_POST(self):
        processor, model = self.server.processor, self.server.model
        try:
            if (self.headers.get_all("Host") != ["127.0.0.1:18080"]
                    or self.headers.get_all("Origin") or self.headers.get_all("Transfer-Encoding")
                    or len(self.headers.get_all("Content-Length", [])) != 1):
                raise ValueError("local clients only")
            size = int(self.headers["Content-Length"])
            if self.path != "/v1/chat/completions" or not 0 < size <= 4000000:
                raise ValueError("invalid request")
            req = json.loads(self.rfile.read(size))
            if req["model"] != MODEL or req.get("stream"):
                raise ValueError("unsupported model or stream")
            messages = []
            for msg in req["messages"]:
                content = msg["content"]
                if isinstance(content, str):
                    content = [dict(type="text", text=content)]
                parts = []
                for item in content:
                    if item["type"] == "text":
                        parts.append(dict(type="text", text=item["text"]))
                    elif item["type"] == "image_url":
                        prefix, data = item["image_url"]["url"].split(",", 1)
                        if prefix != "data:image/jpeg;base64":
                            raise ValueError("inline JPEG only")
                        image = Image.open(
                            io.BytesIO(base64.b64decode(data, validate=True))
                        )
                        if image.width * image.height > 1000000:
                            raise ValueError("oversize")
                        parts.append(dict(type="image", image=image.convert("RGB")))
                    else:
                        raise ValueError("unknown content")
                messages.append(dict(role=msg["role"], content=parts))
            # Start a JSON object for structured requests. The model still supplies
            # all fields and the station independently validates the full object.
            prefix = ""
            if any("response_instructions" in part.get("text", "")
                   for msg in messages for part in msg["content"]):
                prefix = "{"
                messages.append(dict(role="assistant", content=[dict(type="text", text=prefix)]))
            inputs = processor.apply_chat_template(
                messages,
                tokenize=True,
                add_generation_prompt=not prefix,
                continue_final_message=bool(prefix),
                return_dict=True,
                return_tensors="pt",
            )
            n = inputs.input_ids.shape[1]
            if n > 4096:
                raise ValueError("context too large")
            result = model.generate(
                **inputs,
                do_sample=False,
                max_new_tokens=min(512, req.get("max_tokens", 256)),
            )
            answer = prefix + processor.decode(result[0, n:], skip_special_tokens=True)
        except Exception as exc:
            self.log_error("Inference failed %s", type(exc).__name__)
            return self.reply(400, error="Invalid request or inference failure")
        self.reply(
            200,
            model=MODEL,
            object="chat.completion",
            created=int(time.time()),
            id=f"chatcmpl-local-{time.time_ns()}",
            choices=[
                dict(
                    index=0,
                    message=dict(role="assistant", content=answer),
                    finish_reason="stop"
                    if result[0, -1].item() in model.generation_config.eos_token_id
                    else "length",
                )
            ],
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("weights", help="Local Qwen3-VL snapshot directory")
    weights = parser.parse_args().weights
    torch = import_module("torch")
    transformers = import_module("transformers")
    torch.set_num_threads(12)
    processor = transformers.AutoProcessor.from_pretrained(weights, local_files_only=True)
    model = transformers.Qwen3VLForConditionalGeneration.from_pretrained(
        weights, local_files_only=True, dtype=torch.bfloat16
    ).eval()
    print("Local inference", MODEL, model.device, flush=True)
    with HTTPServer(("127.0.0.1", 18080), Chat) as server:
        server.processor, server.model = processor, model
        # HTTPServer runs handlers on this same thread.
        with torch.inference_mode():
            server.serve_forever()


if __name__ == "__main__":
    main()
