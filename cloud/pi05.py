"""Run the public YAM checkpoint in the same worker as the native simulator."""

import copy
import hashlib
import json
import os
from pathlib import Path
import sys


MODEL = "robocurve/pi0.5-yam"
REVISION = "ee17bb361e95eeba57853a2840480f5a1fc81a84"
OPENPI = "15a9616a00943ada6c20a0f158e3adb39df2ccac"
STATS = "assets/yam-bimanual-merged/norm_stats.json"
STATS_SHA256 = "16daf28cec63d4829f01d7858bfed079ad18e183ce826a268f66c6669f323863"
INVENTORY_SHA256 = "fb287aa0c633b3b805e61fd0899c04ef507186f405490084bdc564e35643c230"
CAMERAS = ("base_0_rgb", "left_wrist_0_rgb", "right_wrist_0_rgb")
VIEWS = ("overhead", "left", "right")
FIXED_KERNELS = "--xla_gpu_autotune_level=0"


def _select_kernels(fixed):
    # XLA reads these process-wide settings on initialization. Never claim a
    # matched control when the host has already chosen an autotuning level.
    flags = os.environ.get("XLA_FLAGS", "")
    if "xla_gpu_autotune_level" in flags:
        raise ValueError("Expected the original compiler settings")
    if fixed:
        if "jax" in sys.modules:
            raise RuntimeError("Select kernels before importing JAX")
        os.environ["XLA_FLAGS"] = (flags+" "+FIXED_KERNELS).strip()


def configure(image):
    # Inference uses the OpenPI model and client imports directly. Avoid the
    # training loader, which imports a separate LeRobot checkout.
    return (
        image.apt_install("git")
        .run_commands(
            "git init -q /opt/openpi && cd /opt/openpi"
            f" && git fetch --depth=1 https://github.com/Physical-Intelligence/openpi.git {OPENPI}"
            f" && test \"$(git rev-parse FETCH_HEAD)\" = {OPENPI}"
            " && git checkout FETCH_HEAD -- src packages/openpi-client LICENSE"
        )
        .pip_install(
            "jax[cuda12]==0.5.3", "nvidia-cuda-nvcc-cu12==12.6.85", "torch==2.7.1",
            "orbax-checkpoint==0.11.13", "flax==0.10.2", "optax==0.2.4", "chex==0.1.90",
            "ml-dtypes==0.4.1", "tensorstore==0.1.74", "numpy==1.26.4", "scipy==1.15.3",
            "augmax==0.4.1", "einops==0.8.1", "jaxtyping==0.2.36", "beartype==0.19.0",
            "numpydantic==1.6.9", "pydantic==2.11.5", "pillow==11.2.1", "pyarrow==20.0.0",
            "huggingface-hub==0.32.3", "transformers==4.53.2", "sentencepiece==0.2.0",
            "safetensors==0.5.3", "tokenizers==0.21.1", "fsspec==2025.3.0", "tqdm-loggable==0.2",
        )
        .env({"PYTHONPATH": "/opt/openpi/src:/opt/openpi/packages/openpi-client/src",
              "XLA_PYTHON_CLIENT_PREALLOCATE": "false", "DO_NOT_TRACK": "1"})
        .run_commands("python -c 'from openpi.models import pi0, pi0_config, tokenizer; "
                      "from openpi.policies import policy; from openpi.shared import normalize'")
    )


def _verify(root: Path):
    # Match the Hub revision's sorted (name, size, object ID) inventory.
    # Large files use LFS SHA-256. The smaller metadata files use Git blob IDs.
    entries = []
    for folder in ("params", "assets"):
        for path in (root / folder).rglob("*"):
            if path.is_symlink():
                raise ValueError("Unexpected checkpoint link")
            if path.is_file():
                size = path.stat().st_size
                if size < 100_000:
                    oid = hashlib.sha1(f"blob {size}\0".encode() + path.read_bytes()).hexdigest()
                else:
                    with path.open("rb") as stream:
                        oid = hashlib.file_digest(stream, "sha256").hexdigest()
                entries.append((path.relative_to(root).as_posix(), size, oid))
    inventory = json.dumps(sorted(entries), separators=(",", ":")).encode()
    if hashlib.sha256(inventory).hexdigest() != INVENTORY_SHA256:
        raise ValueError("Checkpoint inventory mismatch")
    if hashlib.sha256((root / STATS).read_bytes()).hexdigest() != STATS_SHA256:
        raise ValueError("Checkpoint normalization mismatch")


def _checkpoint(cache: Path, stage):
    from huggingface_hub import snapshot_download
    from huggingface_hub.utils import disable_progress_bars

    root = cache / REVISION
    ready = root / ".verified"
    if not ready.exists():
        stage("pi05-download")
        disable_progress_bars()
        try:
            snapshot_download(MODEL, revision=REVISION, token=False, local_dir=root,
                              allow_patterns=["params/*", STATS], max_workers=4)
        except Exception:
            # Hub errors may include transient signed download links.
            raise RuntimeError("YAM checkpoint download failed") from None
    stage("pi05-verify")
    _verify(root)
    if not ready.exists():
        ready.touch()
    return root


def _tokenizer(cache: Path):
    # OpenPI looks up this public SentencePiece vocabulary under big_vision.
    # Pin the GCS object generation and verify its published content checksum.
    from urllib.request import urlopen

    os.environ["OPENPI_DATA_HOME"] = str(cache)
    vocab = cache / "big_vision" / "paligemma_tokenizer.model"
    if not vocab.exists():
        vocab.parent.mkdir(parents=True, exist_ok=True)
        url = "https://storage.googleapis.com/big_vision/paligemma_tokenizer.model?generation=1711547605575873"
        with urlopen(url, timeout=60) as response:
            data = response.read(4_264_024)
    else:
        data = vocab.read_bytes()
    checksum = hashlib.md5(data, usedforsecurity=False).hexdigest()
    if len(data) != 4_264_023 or checksum != "1420adc9856720a559e8a87284b195e2":
        raise ValueError("Tokenizer checksum mismatch")
    if not vocab.exists():
        vocab.write_bytes(data)


def _digest(*arrays):
    """Hash typed arrays in C order, retaining each array's dimensions."""
    import numpy as np

    digest = hashlib.sha256()
    for value in arrays:
        array = np.asarray(value)
        if array.dtype.hasobject:
            raise ValueError("Expected a numeric inference tensor")
        header = json.dumps([array.dtype.name, array.dtype.str, array.shape], separators=(",", ":"))
        digest.update(header.encode("ascii") + b"\n")
        digest.update(array.tobytes(order="C"))
    return digest.hexdigest()


def _traced_policy(policy, trace):
    # Intercept the pinned OpenPI call after Observation.from_dict has
    # scaled the pixels. Keep the shared policy and JIT sampler untouched.
    def sample(rng, obs, **kwargs):
        if (obs.token_ar_mask is not None or obs.token_loss_mask is not None
                or set(obs.images) != set(CAMERAS) or set(obs.image_masks) != set(CAMERAS)
                or set(kwargs) != {"noise", "num_steps"} or kwargs["num_steps"] != 10):
            raise ValueError("Unexpected YAM sampler inputs")
        for name, camera in zip(VIEWS, CAMERAS, strict=True):
            trace["processed_" + name] = _digest(obs.images[camera])
        trace.update(masks=_digest(*(obs.image_masks[c] for c in CAMERAS)),
                     state=_digest(obs.state), tokens=_digest(obs.tokenized_prompt),
                     token_mask=_digest(obs.tokenized_prompt_mask), noise=_digest(kwargs["noise"]))
        normalized = policy._sample_actions(rng, obs, **kwargs)
        trace["normalized"] = _digest(normalized)
        return normalized

    traced = copy.copy(policy)
    traced._sample_actions = sample
    return traced


class Yam:
    def __init__(self, cache: Path, stage=lambda name: None, *, fixed_kernels=False):
        stage("pi05-import")
        _select_kernels(fixed_kernels)
        import jax
        from openpi import transforms
        from openpi.models import model, pi0_config, tokenizer
        from openpi.policies import policy
        from openpi.shared import normalize

        stage("pi05-gpu")
        if jax.default_backend() != "gpu":
            raise RuntimeError("YAM inference requires the GPU worker")
        root = _checkpoint(cache, stage)
        stage("pi05-tokenizer")
        _tokenizer(cache)
        # Match robocurve/inspect-robots examples/pi05/serve_pi05_yam.py.
        config = pi0_config.Pi0Config(pi05=True, action_horizon=16)
        text = tokenizer.PaligemmaTokenizer(config.max_token_len)
        stage("pi05-normalize")
        stats = normalize.load((root / STATS).parent)
        stage("pi05-restore")
        weights = model.restore_params(root / "params", dtype=jax.numpy.bfloat16)
        stage("pi05-policy")
        self.policy = policy.Policy(
            config.load(weights),
            transforms=[
                transforms.Normalize(stats, use_quantiles=True),
                transforms.ResizeImages(224, 224),
                transforms.TokenizePrompt(text, discrete_state_input=config.discrete_state_input),
                transforms.PadStatesAndActions(config.action_dim),
            ],
            output_transforms=[transforms.Unnormalize(stats, use_quantiles=True)],
            sample_kwargs={"num_steps": 10},
        )
        self.reset(0)

    def reset(self, seed: int):
        import jax

        self.key = jax.random.key(seed)

    def infer(self, images, state, prompt, *, trace=None):
        import jax
        import numpy as np

        if len(images) != 3 or any(im.shape != (360, 640, 3) or im.dtype != np.uint8 for im in images):
            raise ValueError("Expected three 360 by 640 RGB frames")
        if state.shape != (14,) or state.dtype != np.float32 or not np.isfinite(state).all():
            raise ValueError("Invalid YAM joint state")
        if not isinstance(prompt, str) or not prompt.strip():
            raise ValueError("Missing instruction")
        obs = {"image": dict(zip(CAMERAS, images, strict=True)),
               "image_mask": dict.fromkeys(CAMERAS, np.True_), "state": state, "prompt": prompt}
        # Supply the same noise as OpenPI's sampler, with a resettable stream
        # so that compilation and prior episodes cannot affect comparisons.
        self.key, key = jax.random.split(self.key)
        noise = jax.random.normal(key, (1, 16, 32))
        policy = self.policy
        if trace is not None:
            for name, image in zip(VIEWS, images, strict=True):
                trace["raw_" + name] = _digest(image)
            trace.update(raw_state=_digest(state), prompt=hashlib.sha256(prompt.encode("utf-8")).hexdigest())
            policy = _traced_policy(policy, trace)
        actions = policy.infer(obs, noise=noise)["actions"]
        if actions.shape != (16, 32) or not np.isfinite(actions).all():
            raise ValueError("Invalid YAM action chunk")
        targets = np.ascontiguousarray(actions[:, :14], dtype=np.float32)
        if trace is not None:
            trace["targets"] = _digest(targets)
        return targets
