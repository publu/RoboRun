"""Fetch a checksum-pinned upstream geometry bundle, retaining its own license and notice."""
import hashlib
import io
from pathlib import Path
import tarfile
import urllib.request

URL = 'https://github.com/mimicverse/onboard/releases/download/v0.5.0/m3.2-mjcf.tar.gz'
SHA256 = 'd7fd4a0c9370ed8babfe84659e7efee5c32a17285462fc869afc3add35db6473'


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
    print(fetch(p.parse_args().destination))
