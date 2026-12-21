"""Per-profile dashboard prompt templates. No planner credentials or execution paths."""

import hashlib
import json
import os
from pathlib import Path
import re
import tempfile
import threading
import unicodedata
import uuid


LIMITS = dict(name=80, description=320, instruction=2048)
CUSTOM_ID = re.compile(r"[0-9a-f]{32}")
MAX_CUSTOM = 50
_WRITE_LOCK = threading.Lock()


def _text(value, key):
    if not isinstance(value, str) or len(value) > LIMITS[key]:
        raise ValueError
    if any(c in "<>" or (unicodedata.category(c).startswith("C")
                         and not (key == "instruction" and c == "\n")) for c in value):
        raise ValueError
    value = value.strip()
    if not value and key != "description":
        raise ValueError
    return value


def _validated(body):
    if not isinstance(body, dict) or set(body) - {"id"} != {*LIMITS, "kind"}:
        raise ValueError
    if body["kind"] not in ("task", "describe"):
        raise ValueError
    if "id" in body and not CUSTOM_ID.fullmatch(body["id"]):
        raise ValueError
    return dict(id=body["id"] if "id" in body else uuid.uuid4().hex, kind=body["kind"],
                **{key: _text(body[key], key) for key in LIMITS})


def builtins(world):
    """Only offer runnable prompts. Training artifacts are not executable skills."""
    if not world.names:
        return []
    result = [dict(id="inspect", kind="describe", name="Inspect workspace",
                   description="Describe the selected camera view.",
                   instruction="Describe the visible workspace and any obstacles. Do not propose motion.")]
    prompts = {
        "lift_left": "Raise the left tool by 10 mm.",
        "forward": "Drive forward 10 cm.",
        "turn": "Turn counterclockwise 15 degrees.",
        "reach": "Extend the arm by 10 mm.",
        "rotate": "Rotate the base 5 degrees.",
        "grip": "Set the gripper opening to 50 mm.",
    }
    for side in ("left", "right"):
        prompts[side + "_move_cartesian"] = f"Raise the {side} tool by 10 mm, keeping orientation."
        prompts[side + "_gripper"] = f"Set the {side} gripper to 1 radian."
    for name, tool in world.tools.items():
        if not re.fullmatch(r"[a-zA-Z0-9_-]{1,100}", name):
            continue
        action = getattr(world, "actions", {}).get(name, name)
        prompt = prompts.get(action)
        if not prompt:
            continue
        result.append(dict(id="tool-" + name, kind="task", name=tool.get("label") or name.replace("_", " ").title(),
                           description=prompt, instruction=f"{prompt} Use {name} for a single proposal."))
    return result


class Skills:
    def __init__(self, profile):
        key = hashlib.sha256(profile.encode()).hexdigest()[:16]
        self.file = Path.home() / ".local/share/roborun" / f"skills-{key}.json"

    def read(self):
        try:
            with self.file.open("rb") as stream:
                rows = json.loads(stream.read(1024 * 1024))
        except FileNotFoundError:
            return []
        if (not isinstance(rows, list) or len(rows) > MAX_CUSTOM
                or any(not isinstance(row, dict) or "id" not in row for row in rows)
                or len({row["id"] for row in rows}) != len(rows)):
            raise ValueError
        return [_validated(row) for row in rows]

    def change(self, *, body=None, delete=None):
        root = self.file.parent
        root.mkdir(mode=0o700, parents=True, exist_ok=True)
        with _WRITE_LOCK, self.file.with_suffix(".lock").open("a") as lock:
            if os.name == "posix":
                import fcntl
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            rows = {row["id"]: row for row in self.read()}
            if delete is not None:
                if not CUSTOM_ID.fullmatch(delete) or delete not in rows:
                    raise ValueError
                del rows[delete]
                result = dict(deleted=delete)
            else:
                skill = _validated(body)
                if "id" in body and skill["id"] not in rows:
                    raise ValueError
                rows[skill["id"]] = skill
                if len(rows) > MAX_CUSTOM:
                    raise ValueError
                result = dict(skill=skill)
            with tempfile.NamedTemporaryFile(dir=root, delete=False) as temp:
                try:
                    temp.write(json.dumps(list(rows.values()), ensure_ascii=False).encode())
                    temp.close()
                    os.replace(temp.name, self.file)
                finally:
                    Path(temp.name).unlink(missing_ok=True)
            return dict(ok=True, custom=list(rows.values()), **result)
