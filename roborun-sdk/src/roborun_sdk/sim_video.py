"""Attach simulation provenance without re-encoding dataset video."""

from pathlib import Path
from tempfile import TemporaryDirectory

TAGS = {"simulated": "true", "physical_accuracy_eligible": "false"}
COMMENT = "simulated=true physical_accuracy_eligible=false"


def tag_videos(dataset_root):
    import av

    paths = list((Path(dataset_root) / "videos").rglob("*.mp4"))
    if not paths:
        raise ValueError("Missing simulation video")
    for path in paths:
        with TemporaryDirectory(dir=path.parent) as tmp:
            output = Path(tmp) / path.name
            with av.open(str(path)) as source:
                if all(
                    source.metadata.get(k) == v for k, v in TAGS.items()
                ) and COMMENT in source.metadata.get("comment", ""):
                    continue
                # The MP4 muxer's default iTunes metadata drops arbitrary keys.
                with av.open(
                    str(output), "w", options={"movflags": "use_metadata_tags"}
                ) as dest:
                    dest.metadata.update(
                        {
                            k: v
                            for k, v in source.metadata.items()
                            if k
                            not in (
                                "major_brand",
                                "minor_version",
                                "compatible_brands",
                                "encoder",
                            )
                        }
                    )
                    dest.metadata.update(TAGS)
                    dest.metadata["comment"] = (
                        source.metadata.get("comment", "") + " " + COMMENT
                    ).strip()
                    streams = {
                        s.index: dest.add_stream_from_template(s)
                        for s in source.streams
                    }
                    for packet in source.demux():
                        if packet.size:
                            packet.stream = streams[packet.stream.index]
                            dest.mux(packet)
            with av.open(str(output)) as check:
                if (
                    not check.streams.video
                    or any(check.metadata.get(k) != v for k, v in TAGS.items())
                    or COMMENT not in check.metadata.get("comment", "")
                ):
                    raise ValueError("Simulation video provenance missing after remux")
            output.replace(path)
