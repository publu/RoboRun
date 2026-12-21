"""Read local model catalogs only. No proxy, redirects, credentials, or inference."""

from concurrent.futures import ThreadPoolExecutor
from http.client import HTTPConnection, HTTPException
import json
import re
import socket
import threading
import time


_PORTS = {
    11434: ("ollama", "Ollama", "/api/tags"),
    8000: ("openai", "vLLM / OpenAI compatible", "/v1/models"),
    1234: ("lmstudio", "LM Studio / llama.cpp", "/v1/models"),
}


def _probe(port):
    kind, label, path = _PORTS[port]
    row = dict(kind=kind, label=label, port=port, protocol="openai", models=[], reachable=False,
               endpoint=f"http://127.0.0.1:{port}/v1/chat/completions")
    conn = HTTPConnection("127.0.0.1", port, timeout=.4)
    # Bound the whole response even for a peer trickling individual bytes.
    def expire(sock):
        try:
            sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass

    timer = None
    deadline = time.monotonic() + .4
    try:
        conn.connect()
        timer = threading.Timer(max(0, deadline - time.monotonic()), expire, (conn.sock,))
        timer.start()
        conn.request("GET", path, headers={"Accept": "application/json"})
        with conn.getresponse() as response:
            if response.status != 200:
                return row
            payload = response.read(1_048_577)
            if len(payload) > 1_048_576:
                return row
            data = json.loads(payload)
        items = data["models" if kind == "ollama" else "data"]
        if isinstance(items, list):
            ids = [item.get("name" if kind == "ollama" else "id")
                   for item in items if isinstance(item, dict)]
            row.update(reachable=True, models=list(dict.fromkeys(
                m for m in ids if isinstance(m, str) and re.fullmatch(r"[\w./:-]{1,160}", m)))[:100])
    except (HTTPException, OSError, TypeError, KeyError, ValueError, RecursionError):
        pass
    finally:
        if timer is not None:
            timer.cancel()
        conn.close()
    return row


class LocalModels:
    """Coalesce repeated dialog polls without holding the station's control lock."""

    def __init__(self):
        self.lock = threading.Lock()
        self.expires = 0
        self.servers = None

    def read(self, *, force=False):
        with self.lock:
            if force or self.servers is None or time.monotonic() >= self.expires:
                with ThreadPoolExecutor(max_workers=len(_PORTS)) as pool:
                    self.servers = list(pool.map(_probe, _PORTS))
                self.expires = time.monotonic() + 1
            return dict(ok=True, servers=self.servers)
