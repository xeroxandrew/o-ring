"""One private action-expert update, followed by fixed-noise inference."""

import hashlib
import json
import math
import re

from cloud import episodes, pi05, ten


VARIANT = "gemma_300m_lora"
RANK = 32
PARAMETERS = 22_118_400
RATE = 1e-4
SEED = 6001
COUNT = 10


def digest(value):
    data = json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()
    return hashlib.sha256(data).hexdigest()


def protocol(pins):
    return dict(version=1, checkpoint=pi05.REVISION, openpi=pi05.OPENPI, lerobot=episodes.REVISION,
                normalization=pi05.STATS_SHA256, split=digest(pins), variant=VARIANT, rank=RANK,
                kernels=pi05.FIXED_KERNELS, order="A1 B1 A2 B2 A3 B3 A4 B4 A5 B5",
                frames=list(ten.FRAMES), horizon=16, sampling_steps=10, seed=SEED, rate=RATE)


def validate(report, pins, commit, previous=None):
    """Check both the worker response and its persisted copy before accepting an update."""
    if (report["commit"] != commit or report["protocol"] != protocol(pins)
            or report["updates"] != int(previous is None) or report["parameters"] != PARAMETERS
            or report["frozen_before"] != report["frozen_after"]):
        raise ValueError("Unverified model or inputs")
    for key in ("adapter", "frozen_before", "samples", "initial", "final", "reloaded"):
        if not re.fullmatch("[a-f0-9]{64}", report[key]):
            raise ValueError("Missing verification digest")
    if (report["initial"] == report["final"] or report["final"] != report["reloaded"]
            or not PARAMETERS*4 < report["adapter_bytes"] <= PARAMETERS*4+65536
            or not 0 < report["changed_predictions"] <= COUNT
            or len(report["example_norms"]) != COUNT or any(not 0 < x < math.inf for x in report["example_norms"])
            or not 0 < report["gradient_norm"] < math.inf
            or not 0 < report["update_norm"] < math.inf):
        raise ValueError("No measurable update or reload mismatch")
    for key in ("before", "after"):
        if len(report[key]) != COUNT or any(not 0 <= x < math.inf for x in report[key]):
            raise ValueError("Expected ten finite per-example losses")
    if previous is None:
        if report["stock"] != report["initial"] or report["changed_factors"] != 5:
            raise ValueError("Unexpected adapter initialization or update")
    else:
        if previous["updates"] != 1 or report.get("parent") != digest(previous):
            raise ValueError("Unexpected reload source")
        for key in ("samples", "frozen_before", "adapter", "adapter_bytes", "protocol", "before",
                    "after", "final", "initial", "changed_predictions", "gradient_norm", "update_norm",
                    "stock", "example_norms", "changed_factors"):
            if report[key] != previous[key]:
                raise ValueError("Different fresh-worker result")


def _file_hash(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def _frozen_hash(state):
    """Hash the actual restored weights one leaf at a time, without copying a model to disk."""
    import jax
    import numpy as np

    result = hashlib.sha256()
    for path, x in jax.tree_util.tree_flatten_with_path(state)[0]:
        result.update(str((jax.tree_util.keystr(path), x.shape, str(x.dtype))).encode())
        result.update(np.ascontiguousarray(x).view(np.uint8))
    return result.hexdigest()


def _batch(rows, root, config, *, count=COUNT, seed=SEED):
    import jax
    import jax.numpy as jnp
    import numpy as np
    from openpi import transforms
    from openpi.models import model, tokenizer
    from openpi.shared import normalize

    stats = normalize.load((root / pi05.STATS).parent)
    text = tokenizer.PaligemmaTokenizer(config.max_token_len)
    prepare = transforms.compose([
        transforms.Normalize(stats, use_quantiles=True, strict=True),
        transforms.ResizeImages(224, 224),
        transforms.TokenizePrompt(text, discrete_state_input=config.discrete_state_input),
        transforms.PadStatesAndActions(config.action_dim),
    ])
    decode = transforms.Unnormalize(stats, use_quantiles=True)
    batch, checks = [], []
    for i, sample in enumerate(rows):
        inputs = prepare(sample)
        data = jax.tree.map(lambda x: jnp.asarray(x)[None, ...], inputs)
        actions = data.pop("actions")
        obs = model.Observation.from_dict(data)
        rng = jax.random.fold_in(jax.random.key(seed), i)
        flow, sampler, draw = jax.random.split(rng, 3)
        noise = jax.random.normal(draw, (1, 16, 32))
        if (actions.shape != (1, 16, 32) or obs.state.shape != (1, 32)
                or not np.isfinite(np.asarray(actions)).all()
                or not np.isfinite(np.asarray(obs.state)).all() or np.any(np.asarray(actions[..., 14:]))):
            raise ValueError("Invalid transformed batch")
        checks.append(pi05._digest(*[obs.images[c] for c in pi05.CAMERAS],
                                   obs.state, obs.tokenized_prompt, obs.tokenized_prompt_mask, actions))
        batch.append((obs, actions, flow, sampler, noise))
    if len(batch) != count or len(set(checks)) != count:
        raise ValueError("Missing or repeated example")
    return batch, decode, digest(checks)


def _partition(config, base):
    """Only the ten scanned low-rank leaves may enter the optimizer."""
    import flax.nnx as nnx
    from flax.traverse_util import flatten_dict, unflatten_dict
    import jax
    import jax.numpy as jnp

    def adapter(path, _):
        return str(path[-1]).endswith(("lora_a", "lora_b"))

    graph, factors, fixed = nnx.split(nnx.eval_shape(config.create, jax.random.key(0)), adapter, ...)
    expected = flatten_dict(fixed.to_pure_dict())
    restored = flatten_dict(base.to_pure_dict())
    if expected.keys() != restored.keys() or any(restored[p].shape != x.shape for p, x in expected.items()):
        raise ValueError("LoRA variant does not match YAM")
    fixed.replace_by_pure_dict(base.to_pure_dict())
    specs = flatten_dict(factors.to_pure_dict())
    if (len(specs) != 10 or sum(math.prod(x.shape) for x in specs.values()) != PARAMETERS
            or any("llm" not in p or not any(k.endswith("_1") for k in p)
                   or x.shape[0] != 18 or x.shape[-1 if p[-1].endswith("lora_a") else -2] != RANK
                   for p, x in specs.items())):
        raise ValueError("Unexpected action expert layout")
    initial = {}
    for i, (p, spec) in enumerate(sorted(specs.items())):
        if p[-1].endswith("lora_a"):
            initial[p] = .01 * jax.random.normal(jax.random.fold_in(jax.random.key(SEED+1), i), spec.shape)
        else:
            initial[p] = jnp.zeros(spec.shape, dtype=jnp.float32)
    factors.replace_by_pure_dict(unflatten_dict(initial))
    return graph, fixed, factors


def _tensors(factors):
    from flax.traverse_util import flatten_dict
    import numpy as np

    values = flatten_dict(factors.to_pure_dict(), sep="/")
    return {name: np.ascontiguousarray(x) for name, x in values.items()}


def _restore(path, template, report):
    from flax.traverse_util import unflatten_dict
    import jax
    import numpy as np
    from safetensors.numpy import load_file

    if path.stat().st_size != report["adapter_bytes"] or _file_hash(path) != report["adapter"]:
        raise ValueError("Changed checkpoint bytes")
    data = load_file(str(path))
    spec = _tensors(template)
    if (data.keys() != spec.keys() or any(
            x.shape != spec[k].shape or x.dtype != np.float32 or not np.isfinite(x).all()
            for k, x in data.items())):
        raise ValueError("Unexpected adapter tensor")
    state = jax.tree.map(lambda x: x, template)
    state.replace_by_pure_dict(unflatten_dict(jax.device_put(data), sep="/"))
    return state


def _predict(sample, factors, frozen, batch, decode):
    import numpy as np

    predictions = []
    for obs, _, _, key, noise in batch:
        norm = np.asarray(sample(factors, frozen, obs, key, noise))
        if norm.shape != (1, 16, 32) or not np.isfinite(norm).all():
            raise ValueError("Invalid sampled action")
        out = decode(dict(state=np.asarray(obs.state[0]), actions=norm[0]))
        targets = np.ascontiguousarray(out["actions"][:, :14], dtype=np.float32)
        if targets.shape != (16, 14) or not np.isfinite(targets).all():
            raise ValueError("Invalid YAM target")
        predictions.append(targets)
    return np.stack(predictions)

def _update(graph, frozen, factors, batch, mark):
    import flax.nnx as nnx
    import jax
    import jax.numpy as jnp
    import numpy as np
    import optax

    # Disable augmentation so the same per-example time and noise can be
    # reused for the loss check. Only argument zero is differentiated.
    def loss(adapter, fixed, obs, actions, flow):
        net = nnx.merge(graph, adapter, fixed)
        return jnp.mean(net.compute_loss(flow, obs, actions, train=False))

    step = jax.jit(jax.value_and_grad(loss, argnums=0))
    mark("gradients")
    before, norms = [], []
    total = jax.tree.map(jnp.zeros_like, factors)
    for obs, actions, flow, _, _ in batch:
        value, grad = step(factors, frozen, obs, actions, flow)
        before.append(float(value))
        norms.append(float(optax.global_norm(grad)))
        total = jax.tree.map(jnp.add, total, grad)
    if not all(0 < v < math.inf for v in norms):
        raise ValueError("Missing example gradient")
    mark("optimizer")
    grad = jax.tree.map(lambda x: x / COUNT, total)
    optimizer = optax.adam(RATE)
    updates, _ = optimizer.update(grad, optimizer.init(factors), factors)
    trained = optax.apply_updates(factors, updates)
    old, new = _tensors(factors), _tensors(trained)
    changed = [k for k in old if not np.array_equal(old[k], new[k])]
    if (len(changed) != 5 or any(not k.endswith("lora_b") for k in changed)
            or any(not np.isfinite(x).all() for x in new.values())):
        raise ValueError("Invalid first update")
    mark("loss-after")
    after = [float(step(trained, frozen, obs, actions, flow)[0]) for obs, actions, flow, _, _ in batch]
    return trained, dict(before=before, after=after, example_norms=norms, changed_factors=len(changed),
                         gradient_norm=float(optax.global_norm(grad)), update_norm=float(optax.global_norm(updates)))


def run(root, key, commit, pins, mark, reload_from=None):
    """Run on one network-isolated worker. The reload path never takes a gradient."""
    mark("runtime")
    pi05._select_kernels(True)
    import flax.nnx as nnx
    import jax
    import numpy as np
    import torch
    from openpi.models import model, pi0_config
    from safetensors.numpy import save_file

    if jax.default_backend() != "gpu" or len(jax.devices()) != 1:
        raise ValueError("Expected a single GPU")
    torch.set_num_threads(1)
    torch.use_deterministic_algorithms(True)
    mark("private-batch")
    rows = ten.samples(pins)
    cache = root / "checkpoints"
    checkpoint = cache / pi05.REVISION
    mark("checkpoint")
    pi05._verify(checkpoint)
    pi05._tokenizer(cache)
    stock = pi0_config.Pi0Config(pi05=True, action_horizon=16)
    config = pi0_config.Pi0Config(pi05=True, action_horizon=16, action_expert_variant=VARIANT)
    mark("transforms")
    batch, decode, inputs = _batch(rows, checkpoint, config)
    mark("weights")
    params = model.restore_params(checkpoint / "params", dtype=jax.numpy.bfloat16)
    stock_graph, base = nnx.split(stock.load(params))
    mark("expert-layout")
    graph, frozen, factors = _partition(config, base)
    mark("weights-before")
    original = _frozen_hash(frozen)

    @jax.jit
    def infer(adapter, fixed, obs, rng, noise):
        return nnx.merge(graph, adapter, fixed).sample_actions(rng, obs, num_steps=10, noise=noise)

    directory = root / "adapters" / key
    directory.mkdir(parents=True, exist_ok=False)
    previous = None
    if reload_from is None:
        mark("stock-inference")

        @jax.jit
        def pretrained(_, fixed, obs, rng, noise):
            return nnx.merge(stock_graph, fixed).sample_actions(rng, obs, num_steps=10, noise=noise)

        reference = _predict(pretrained, None, base, batch, decode)
        mark("initial-inference")
        initial = _predict(infer, factors, frozen, batch, decode)
        if pi05._digest(reference) != pi05._digest(initial):
            raise ValueError("Initial adapter changes pretrained targets")
        trained, metrics = _update(graph, frozen, factors, batch, mark)
        mark("trained-inference")
        final = _predict(infer, trained, frozen, batch, decode)
        mark("save")
        path = directory / "expert.safetensors"
        save_file(_tensors(trained), str(path))
        metrics.update(stock=pi05._digest(reference), initial=pi05._digest(initial), final=pi05._digest(final),
                       adapter_bytes=path.stat().st_size, adapter=_file_hash(path),
                       changed_predictions=int(np.any(initial != final, axis=(1, 2)).sum()))
    else:
        mark("parent")
        source = root / "adapters" / reload_from
        previous = json.loads((source / "summary.json").read_text())
        validate(previous, pins, previous["commit"])
        if previous["samples"] != inputs or previous["frozen_before"] != original:
            raise ValueError("Different data or base model")
        path = source / "expert.safetensors"
        metrics = dict(previous, parent=digest(previous))

    mark("load-adapter")
    restored = _restore(path, factors, metrics)
    mark("reload-inference")
    result = _predict(infer, restored, frozen, batch, decode)
    mark("weights-after")
    metrics.update(commit=commit, protocol=protocol(pins), parameters=PARAMETERS,
                   updates=int(previous is None), samples=inputs, frozen_before=original,
                   frozen_after=_frozen_hash(frozen), reloaded=pi05._digest(result))
    mark("verify")
    validate(metrics, pins, commit, previous)
    (directory / "summary.json").write_text(json.dumps(metrics, sort_keys=True, allow_nan=False))
    return metrics
