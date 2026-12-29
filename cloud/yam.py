"""Fetch only the linear 4310 and its meshes in the Linux image builder."""

from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
from pathlib import Path
import subprocess

REVISION = "0b8773ab17a2472e819ac366cd9f73d4df352435"
URL = f"https://raw.githubusercontent.com/google-deepmind/mujoco_menagerie/{REVISION}/i2rt_yam"
# Git blob IDs from the pinned tree. Keep the upstream license with the model.
FILES = {
    "LICENSE": "12db7704f0a71570309c12f351dd656a8dec3b63",
    "yam_linear_4310.xml": "e741b3df8a0271459dca6f53e15f898260f0ff9b",
    "assets/linear_4310/d405_wrist_linear_4310.stl": "147b9af8b95c50cc10f36e07659dca46612e0b1e",
    "assets/linear_4310/gripper.stl": "4eb296bec95a128de5dc3d52c3750db7b01bb956",
    "assets/linear_4310/tip_left.stl": "745e8b6f73b87c67918fefde86557b5c3548ebaa",
    "assets/linear_4310/tip_right.stl": "0ec1224df779136c1b5bfb53af1267f45e832f12",
    "assets/model2.stl": "d597a051d6dfd2e9b71b2652cada1eb4fdac96f0",
    "assets/model2__2.stl": "2d180f05b010e5151797fd1e80c371fc8488239b",
    "assets/model2__3.stl": "89c512c0f53733a6956a988c496db1b83830940d",
    "assets/model2__4.stl": "7186d0fa1b8c22fd43dbf9ee551d14f107f909f3",
    "assets/model2__5.stl": "afd1996e7a6ff1fc44a4c44c1af0de6ad1cefa7b",
    "assets/model2__6.stl": "71fc6c2f8b58f4d6c663992c8e96b612c0f4ed22",
    "assets/model2__7.stl": "1aef9c141dcc6135568c61c9c86ea9178e024b0c",
    "assets/model2__8.stl": "ad2475d4f51d59cd6fd8f4975ea53f2ea6321dad",
    "assets/model2__9.stl": "e6287e0473db5b240be759fd44a63cdac8ae4536",
    "assets/model2__10.stl": "b065de193333a5cf1d7221404fb6d6af5eae7e24",
    "assets/model2__11.stl": "736495bc495a17404eec1a3ae5190905f744775a",
}


def install(directory: Path):
    def fetch(name):
        data = subprocess.check_output([
            "curl", "-fsS", "--max-time", "30", "--max-filesize", "1048576", f"{URL}/{name}",
        ])
        blob = f"blob {len(data)}\0".encode() + data
        if hashlib.sha1(blob, usedforsecurity=False).hexdigest() != FILES[name]:
            raise ValueError(f"Upstream file mismatch for {name}")
        target = directory / name
        target.parent.mkdir(exist_ok=True, parents=True)
        target.write_bytes(data)
        return name, hashlib.sha256(data).hexdigest()

    with ThreadPoolExecutor(max_workers=4) as pool:
        manifest = {"revision": REVISION, "sha256": dict(pool.map(fetch, FILES))}
    (directory / "source.json").write_text(json.dumps(manifest))


if __name__ == "__main__":
    install(Path("/opt/yam"))
