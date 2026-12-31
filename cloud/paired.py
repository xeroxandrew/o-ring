"""Fixed-kernel YAM inference on live C++ observations with one shared base checkpoint."""

import json
from pathlib import Path
import re

from cloud import adapt, episodes, pi05, policy, ten


def _source(root, pins, key, summary, parent=None):
    if not re.fullmatch("art_[a-f0-9]{32}", key):
        raise ValueError("Unexpected training artifact")
    ten.validate(pins)
    if parent is None:
        adapt.validate(summary, pins, summary["commit"])
    else:
        from cloud import approach
        approach.validate(summary, pins, summary["commit"], parent)
    directory = root / "adapters" / key
    report = directory / "summary.json"
    path = directory / "expert.safetensors"
    if (directory.is_symlink() or report.is_symlink() or path.is_symlink()
            or report.stat().st_size > 65536 or adapt.digest(json.loads(report.read_bytes())) != adapt.digest(summary)):
        raise ValueError("Training report differs from the approved update")
    return path


class _Client:
    """Shallow copies share immutable weights. Each episode resets its own noise stream."""

    def __init__(self, prepare, predict):
        self.prepare = prepare
        self.predict = predict

    def reset(self, seed):
        import jax

        self.key = jax.random.key(seed)
        self.trace = []
        self.commands = []
        self.first_chunk = None

    def infer(self, images, state, prompt):
        import jax
        import numpy as np

        if (prompt != policy.PROMPTS["ring"] or len(images) != 3
                or any(x.shape != episodes.SHAPE or x.dtype != np.uint8 for x in images)
                or state.shape != (14,) or state.dtype != np.float32 or not np.isfinite(state).all()):
            raise ValueError("Unexpected live YAM observation")
        raw = pi05._digest(*images, state, prompt.encode("utf8"))
        obs = self.prepare(dict(image=dict(zip(pi05.CAMERAS, images, strict=True)),
                                image_mask=dict.fromkeys(pi05.CAMERAS, np.True_), state=state, prompt=prompt))
        inputs = pi05._digest(*(obs.images[c] for c in pi05.CAMERAS),
                              *(obs.image_masks[c] for c in pi05.CAMERAS),
                              obs.state, obs.tokenized_prompt, obs.tokenized_prompt_mask)
        # Keep the noise draws aligned with pi05.Yam regardless of request order.
        self.key, draw = jax.random.split(self.key)
        noise = jax.random.normal(draw, (1, 16, 32))
        targets = self.predict(obs, jax.random.fold_in(draw, 0), noise)
        if self.first_chunk is None:
            self.first_chunk = targets
        self.commands.extend(targets[:4])
        self.trace.append(dict(observation=raw, inputs=inputs, noise=pi05._digest(noise),
                               targets=pi05._digest(targets)))
        return targets


def models(root: Path, pins: dict, key: str, summary: dict, mark, parent=None, prior_key=None):
    mark("pair-provenance")
    path = _source(root, pins, key, summary, parent)
    mark("pair-imports")
    pi05._select_kernels(True)
    import flax.nnx as nnx
    import jax
    import jax.numpy as jnp
    import torch
    from openpi import transforms
    from openpi.models import model, pi0_config, tokenizer
    from openpi.shared import normalize

    if jax.default_backend() != "gpu" or len(jax.devices()) != 1:
        raise ValueError("Expected one GPU for the paired policies")
    torch.set_num_threads(1)
    torch.use_deterministic_algorithms(True)
    mark("pair-checkpoint")
    cache = root / "checkpoints"
    checkpoint = cache / pi05.REVISION
    pi05._verify(checkpoint)
    if not (cache / "big_vision" / "paligemma_tokenizer.model").is_file():
        raise ValueError("Missing cached YAM tokenizer")
    pi05._tokenizer(cache)
    stock = pi0_config.Pi0Config(pi05=True, action_horizon=16)
    config = pi0_config.Pi0Config(pi05=True, action_horizon=16, action_expert_variant=adapt.VARIANT)
    stats = normalize.load((checkpoint / pi05.STATS).parent)
    text = tokenizer.PaligemmaTokenizer(config.max_token_len)
    # No target actions are available to the policy during live inference.
    transform = transforms.compose([
        transforms.Normalize(stats, use_quantiles=True),
        transforms.ResizeImages(224, 224),
        transforms.TokenizePrompt(text, discrete_state_input=config.discrete_state_input),
        transforms.PadStatesAndActions(config.action_dim),
    ])
    decode = transforms.Unnormalize(stats, use_quantiles=True)

    def prepare(observation):
        data = jax.tree.map(lambda x: jnp.asarray(x)[None, ...], transform(observation))
        return model.Observation.from_dict(data)

    mark("pair-weights")
    params = model.restore_params(checkpoint / "params", dtype=jnp.bfloat16)
    stock_graph, base = nnx.split(stock.load(params))
    graph, frozen, template = adapt._partition(config, base)
    if adapt._frozen_hash(frozen) != summary["frozen_before"]:
        raise ValueError("Different pretrained weights")
    mark("pair-adapter")
    factors = adapt._restore(path, template, summary)

    @jax.jit
    def pretrained(_, fixed, obs, rng, noise):
        return nnx.merge(stock_graph, fixed).sample_actions(rng, obs, num_steps=10, noise=noise)

    @jax.jit
    def adapted(adapter, fixed, obs, rng, noise):
        return nnx.merge(graph, adapter, fixed).sample_actions(rng, obs, num_steps=10, noise=noise)

    def client(sample, adapter, fixed):
        def predict(obs, rng, noise):
            batch = [(obs, None, None, rng, noise)]
            return adapt._predict(sample, adapter, fixed, batch, decode)[0]
        return _Client(prepare, predict)

    if prior_key is not None:
        if parent is None or prior_key == key or parent["frozen_before"] != summary["frozen_before"]:
            raise ValueError("Expected two adapters on the same checkpoint")
        prior = adapt._restore(_source(root, pins, prior_key, parent), template, parent)
        return dict(one=client(adapted, prior, frozen), continued=client(adapted, factors, frozen))
    return dict(pretrained=client(pretrained, None, base), adapted=client(adapted, factors, frozen))
