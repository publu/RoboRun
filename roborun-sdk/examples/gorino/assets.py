"""Fetch a checksum-pinned upstream geometry bundle, retaining its own license and notice."""
import hashlib
import io
from pathlib import Path
import tarfile
import urllib.request

URL = 'https://github.com/mimicverse/onboard/releases/download/v0.5.0/m3.2-mjcf.tar.gz'
SHA256 = 'd7fd4a0c9370ed8babfe84659e7efee5c32a17285462fc869afc3add35db6473'
RUNTIME_FILES = {
    'simulation-motion-runtime.tar.gz': 'e941ca5b7d6de89c382b135c3f1f209f5eb81db44a3c994d4350525892927eb7',
    'bipedal_walk.onnx': 'd8452647fdd173f9fecff89b02cdfbf81958a680181c285811cc6e5e41cdee4b',
    'head-actuators.json': '3521fb2f574217330420cb73eef5e1144ed6da84089eeee505c46f6f052e0786',
}


def fetch_runtime(destination):
    """Add the pinned policy and settled poses, retaining upstream model licenses."""
    destination = Path(destination)
    fetch(destination)
    for name, expected in RUNTIME_FILES.items():
        url = URL.rsplit('/', 1)[0] + '/' + name
        if name == 'head-actuators.json':
            url = 'https://raw.githubusercontent.com/mimicverse/onboard/1367328427e57abab3beafa603c24723a41ec045/simulation/inputs/head-actuators.json'
        with urllib.request.urlopen(url, timeout=60) as response:
            content = response.read(8_000_001)
        if hashlib.sha256(content).hexdigest() != expected:
            raise ValueError(f'Runtime checksum mismatch: {name}')
        if name.endswith('.tar.gz'):
            with tarfile.open(fileobj=io.BytesIO(content), mode='r:gz') as archive:
                for member in archive.getmembers():
                    if not (destination / member.name).resolve().is_relative_to(destination.resolve()) or not (member.isfile() or member.isdir()):
                        raise ValueError('Unsafe runtime archive member')
                archive.extractall(destination, filter='data')
        else:
            (destination / name).write_bytes(content)
    return destination


def fetch(destination):
    destination = Path(destination).resolve()
    with urllib.request.urlopen(URL, timeout=30) as response:
        content = response.read(2_000_001)
    if hashlib.sha256(content).hexdigest() != SHA256:
        raise ValueError('M3.2 model checksum mismatch')
    destination.mkdir(parents=True, exist_ok=True)
    with tarfile.open(fileobj=io.BytesIO(content), mode='r:gz') as archive:
        # No links or traversal; Python 3.10 also supported.
        for member in archive.getmembers():
            path = (destination / member.name).resolve()
            if not path.is_relative_to(destination) or not (member.isfile() or member.isdir()):
                raise ValueError('Unsafe geometry archive member')
        archive.extractall(destination, filter='data')
    return destination / 'm3.2-mjcf' / 'robot.xml'


if __name__ == '__main__':
    import argparse
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('destination')
    p.add_argument('--runtime', action='store_true', help='Also fetch policy and settled pose for dynamics')
    args = p.parse_args()
    print(fetch_runtime(args.destination) if args.runtime else fetch(args.destination))
