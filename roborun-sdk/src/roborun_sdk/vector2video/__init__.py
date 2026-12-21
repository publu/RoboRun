"""Offline trajectory and independently reusable video artifacts."""

import json
from pathlib import Path
from .diff import compare
from .render import render, validate


class Rollout(dict):
    def save(self, out):
        folder = Path(out)
        folder.mkdir(parents=True, exist_ok=True)
        for name, data in [
            ("rollout", self),
            ("imagined", self["imagined"]),
            (
                "planned",
                dict(
                    self["trajectory"],
                    simulated=True, physical_accuracy_eligible=False,
                    **{
                        k: self[k]
                        for k in (
                            "cameras",
                            "camera_digest",
                            "vector_digest",
                            "model_digest",
                            "calibration_id",
                            "observation_digest",
                            "trajectory_digest",
                            "vector_id",
                            "instance",
                            "provenance_digest",
                            *(("provenance",) if "provenance" in self else ()),
                        )
                    },
                ),
            ),
        ]:
            (folder / (name + ".json")).write_text(json.dumps(data, allow_nan=False))
        for role, data in self.videos.items():
            (folder / (role + ".json")).write_text(
                json.dumps(self["views"][role], allow_nan=False)
            )
            (folder / (role + ".mp4")).write_bytes(data)


def synthesize(plan, *, model, observation, views, fps=20):
    from .kinematics import build, SyntheticModel

    validate(views, fps)
    r = Rollout(
        build(
            plan,
            SyntheticModel(model) if isinstance(model, dict) else model,
            observation,
        )
    )
    r.update(simulated=True, physical_accuracy_eligible=False)
    r["diff"] = compare(r, None)
    r.videos = render(r, views, fps)
    return r


def _cli(args):
    try:
        plan, model, obs = [
            json.loads(Path(p).read_bytes())
            for p in (args.plan, args.model, args.observation)
        ]
        synthesize(
            plan, model=model, observation=obs, views=["top", "front", "right"]
        ).save(args.out)
        return 0
    except ImportError:
        raise SystemExit("Install roborun-sdk[render]")
    except (ValueError, KeyError, TypeError, OSError):
        raise SystemExit("Invalid or infeasible offline input")


def add_parser(sub):
    p = sub.add_parser("vector2video", help="render a local offline trajectory")
    p.add_argument("plan")
    for name in ("model", "observation", "out"):
        p.add_argument("--" + name, required=True)
    p.set_defaults(func=_cli)
