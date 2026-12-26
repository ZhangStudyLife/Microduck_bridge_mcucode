"""Fetch locked build inputs for both Keil and GNU Arm."""

import hashlib
import io
import json
import zipfile
from pathlib import Path
from urllib.request import urlopen

LOCK = Path(__file__).with_name("dependencies.json")
BASE = Path("build/ci-deps")


def fetch(url, expected):
    with urlopen(url, timeout=90) as r:
        raw = r.read()
    if hashlib.sha256(raw).hexdigest() != expected:
        raise ValueError("Source digest mismatch: " + url)
    return raw


def main():
    pins = json.loads(LOCK.read_text())
    for project, info in pins["archives"].items():
        target = BASE / project
        url = "https://codeload.github.com/" + info["repo"] + "/zip/" + info["rev"]
        source = fetch(url, info["sha256"])
        with zipfile.ZipFile(io.BytesIO(source)) as z:
            for entry in z.namelist():
                name = entry.partition("/")[2]
                if entry.endswith("/") or not name.startswith(tuple(info["include"])):
                    continue
                path = target / name
                if not path.resolve().is_relative_to(target.resolve()):
                    raise ValueError(name)
                path.parent.mkdir(exist_ok=True, parents=True)
                path.write_bytes(z.read(entry))
        del source
        print("verified", project, info["rev"], flush=True)


if __name__ == "__main__":
    main()
