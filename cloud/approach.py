"""Continue the verified action expert on the approach to the ring."""

import json
import math
import re

from cloud import adapt, paired, pi05, ten


WINDOWS = len(ten.APPROACH_FRAMES) * adapt.COUNT
CHECK_FRAMES = (0, 4, 8)
CHECKS = [frame * adapt.COUNT + i for frame in CHECK_FRAMES for i in range(adapt.COUNT)]
TRAIN_SEED = 6101
CHECK_SEED = 6102
UPDATES = 48


def protocol(pins):
    return dict(adapt.protocol(pins), version=2, frames=list(ten.APPROACH_FRAMES),
                optimizer="fresh-adam", passes=ten.PASSES, batch=adapt.COUNT, windows=WINDOWS,
                schedule=adapt.digest(ten.schedule()), seed=TRAIN_SEED, check_seed=CHECK_SEED,
                check_frames=list(CHECK_FRAMES))


def validate(report, pins, commit, parent, previous=None):
    """Pin the original update, all ten demonstrations and the loaded factors."""
    adapt.validate(parent, pins, parent["commit"])
    if (report["commit"] != commit or report["protocol"] != protocol(pins)
            or report["origin"] != adapt.digest(parent) or report["parameters"] != adapt.PARAMETERS
            or report["updates"] != (UPDATES if previous is None else 0)
            or report["frozen_before"] != parent["frozen_before"] or report["frozen_after"] != report["frozen_before"]
            or report["original_predictions"] != parent["final"]):
        raise ValueError("Different inputs or weights")
    for field in ("samples", "targets", "adapter", "initial", "final", "reloaded"):
        if not re.fullmatch("[a-f0-9]{64}", report[field]):
            raise ValueError("Invalid approach digest")
    if (not adapt.PARAMETERS*4 < report["adapter_bytes"] <= adapt.PARAMETERS*4 + 65536
            or report["adapter"] == parent["adapter"] or report["changed_factors"] != 10
            or report["final"] != report["reloaded"] or report["final"] == report["initial"]
            or not 0 < report["changed_predictions"] <= len(CHECKS)):
        raise ValueError("Missing update or different predictions after reload")
    for key in ("before", "after"):
        values = report[key]
        if len(values) != WINDOWS or not all(0 <= x < math.inf for x in values):
            raise ValueError("Incomplete fixed-draw losses")
    for key in ("gradient_norm", "update_norm", "training_loss"):
        if len(report[key]) != UPDATES or not all(0 < x < math.inf for x in report[key]):
            raise ValueError("Missing or invalid optimization step")
    for model in ("pretrained", "one_step", "continued"):
        for plate in ten.PLATES:
            for n in ("1", "4", "16"):
                errors = report["errors"][model][plate][n]
                for field in ("arm_rad", "clip"):
                    if not 0 <= errors[field] <= errors[field+"_max"] < math.inf:
                        raise ValueError("Invalid decoded action error")
    if previous is not None:
        validate(previous, pins, previous["commit"], parent)
        expected = dict(previous, parent=adapt.digest(previous), commit=commit, updates=0)
        if report != expected:
            raise ValueError("Independent approach reload mismatch")
    elif "parent" in report:
        raise ValueError("Training report cannot be a reload")


def _errors(predicted, targets):
    """Keep the two normalized clip openings separate from the twelve angles."""
    import numpy as np

    if predicted.shape != targets.shape or targets.shape != (len(CHECKS), 16, 14):
        raise ValueError("Incomplete approach predictions")
    diff = np.abs(predicted.astype(np.float64) - targets)
    if not np.isfinite(diff).all():
        raise ValueError("Invalid target difference")
    scores = {}
    for i, plate in enumerate(ten.PLATES):
        scores[plate] = {}
        for n in (1, 4, 16):
            prefix = diff[i::2, :n, :]
            arms = np.delete(prefix, [6, 13], axis=2)
            clips = prefix[:, :, [6, 13]]
            scores[plate][str(n)] = dict(arm_rad=float(arms.mean()), arm_rad_max=float(arms.max()),
                                         clip=float(clips.mean()), clip_max=float(clips.max()))
    return scores


def _train(graph, frozen, factors, batch, mark):
    import flax.nnx as nnx
    import jax
    import jax.numpy as jnp
    import numpy as np
    import optax

    # The parent contains only weights. Start Adam once and retain both moments
    # for all four passes. The frozen checkpoint is never an optimizer argument.
    optimizer = optax.adam(adapt.RATE)
    state = optimizer.init(factors)

    def loss(adapter, fixed, obs, actions, flow):
        net = nnx.merge(graph, adapter, fixed)
        return jnp.mean(net.compute_loss(flow, obs, actions, train=False))

    evaluate = jax.jit(loss)
    gradient = jax.jit(jax.value_and_grad(loss))

    @jax.jit
    def apply(adapter, state, total):
        mean = jax.tree.map(lambda x: x / adapt.COUNT, total)
        updates, state = optimizer.update(mean, state, adapter)
        return (optax.apply_updates(adapter, updates), state,
                optax.global_norm(mean), optax.global_norm(updates))

    def measure(adapter):
        return [float(evaluate(adapter, frozen, obs, actions, flow)) for obs, actions, flow, _, _ in batch]

    mark("approach-before")
    metrics = dict(before=measure(factors), training_loss=[], gradient_norm=[], update_norm=[])
    trained = factors
    key = jax.random.key(TRAIN_SEED)
    for step, indices in enumerate(ten.schedule()):
        mark(f"approach-step-{step+1}")
        total = jax.tree.map(jnp.zeros_like, trained)
        losses = []
        for j, index in enumerate(indices):
            obs, actions, *_ = batch[index]
            flow = jax.random.fold_in(key, step*adapt.COUNT + j)
            value, grad = gradient(trained, frozen, obs, actions, flow)
            total = jax.tree.map(jnp.add, total, grad)
            losses.append(float(value))
        trained, state, norm, delta = apply(trained, state, total)
        values = (sum(losses)/adapt.COUNT, float(norm), float(delta))
        if len(losses) != adapt.COUNT or not all(0 < v < math.inf for v in values):
            raise ValueError("Invalid approach update")
        for field, value in zip(("training_loss", "gradient_norm", "update_norm"), values, strict=True):
            metrics[field].append(value)
    mark("approach-after")
    old, new = adapt._tensors(factors), adapt._tensors(trained)
    if not all(np.isfinite(x).all() for x in new.values()):
        raise ValueError("Nonfinite adapter")
    metrics["changed_factors"] = sum(not np.array_equal(old[k], x) for k, x in new.items())
    metrics["after"] = measure(trained)
    return trained, metrics


def run(root, key, commit, source, mark, reload_from=None):
    mark("approach-parent")
    pins, parent = source["pins"], source["summary"]
    original_path = paired._source(root, pins, source["key"], parent)
    pi05._select_kernels(True)
    import flax.nnx as nnx
    import jax
    import numpy as np
    import torch
    from openpi.models import model, pi0_config
    from safetensors.numpy import save_file

    if jax.default_backend() != "gpu" or len(jax.devices()) != 1:
        raise ValueError("Expected one GPU")
    torch.set_num_threads(1)
    torch.use_deterministic_algorithms(True)
    mark("approach-checkpoint")
    cache = root / "checkpoints"
    checkpoint = cache / pi05.REVISION
    pi05._verify(checkpoint)
    pi05._tokenizer(cache)
    stock = pi0_config.Pi0Config(pi05=True, action_horizon=16)
    config = pi0_config.Pi0Config(pi05=True, action_horizon=16, action_expert_variant=adapt.VARIANT)
    mark("approach-windows")
    rows = ten.approach_samples(pins)
    targets = np.stack([rows[i]["actions"] for i in CHECKS])
    batch, decode, samples = adapt._batch(rows, checkpoint, config, count=WINDOWS, seed=CHECK_SEED)
    del rows
    probes = [batch[i] for i in CHECKS]
    mark("approach-weights")
    params = model.restore_params(checkpoint / "params", dtype=jax.numpy.bfloat16)
    stock_graph, base = nnx.split(stock.load(params))
    graph, frozen, template = adapt._partition(config, base)
    original = adapt._frozen_hash(frozen)
    if original != parent["frozen_before"]:
        raise ValueError("Changed base weights")

    @jax.jit
    def infer(adapter, fixed, obs, rng, noise):
        return nnx.merge(graph, adapter, fixed).sample_actions(rng, obs, num_steps=10, noise=noise)

    directory = root / "adapters" / key
    directory.mkdir(parents=True, exist_ok=False)
    previous = None
    if reload_from is None:
        mark("approach-original")
        factors = adapt._restore(original_path, template, parent)
        legacy, _, digest = adapt._batch(ten.samples(pins), checkpoint, config)
        if digest != parent["samples"]:
            raise ValueError("Changed original ten windows")
        reproduced = pi05._digest(adapt._predict(infer, factors, frozen, legacy, decode))
        if reproduced != parent["final"]:
            raise ValueError("Original adapter predictions changed")

        @jax.jit
        def pretrained(_, fixed, obs, rng, noise):
            return nnx.merge(stock_graph, fixed).sample_actions(rng, obs, num_steps=10, noise=noise)

        mark("approach-baselines")
        reference = adapt._predict(pretrained, None, base, probes, decode)
        initial = adapt._predict(infer, factors, frozen, probes, decode)
        trained, metrics = _train(graph, frozen, factors, batch, mark)
        mark("approach-predictions")
        final = adapt._predict(infer, trained, frozen, probes, decode)
        errors = dict(pretrained=_errors(reference, targets), one_step=_errors(initial, targets),
                      continued=_errors(final, targets))
        mark("approach-save")
        path = directory / "expert.safetensors"
        save_file(adapt._tensors(trained), str(path))
        metrics.update(origin=adapt.digest(parent), protocol=protocol(pins), parameters=adapt.PARAMETERS,
                       original_predictions=reproduced, errors=errors, initial=pi05._digest(initial),
                       final=pi05._digest(final), adapter_bytes=path.stat().st_size, adapter=adapt._file_hash(path),
                       changed_predictions=int(np.any(initial != final, axis=(1, 2)).sum()))
    else:
        mark("approach-independent")
        previous = reload_from["summary"]
        path = paired._source(root, pins, reload_from["key"], previous, parent)
        metrics = dict(previous, parent=adapt.digest(previous))

    mark("approach-reload")
    restored = adapt._restore(path, template, metrics)
    result = adapt._predict(infer, restored, frozen, probes, decode)
    if _errors(result, targets) != metrics["errors"]["continued"]:
        raise ValueError("Reload changed decoded errors")
    metrics.update(commit=commit, updates=UPDATES if previous is None else 0, samples=samples,
                   targets=pi05._digest(targets), frozen_before=original, frozen_after=adapt._frozen_hash(frozen),
                   reloaded=pi05._digest(result))
    mark("approach-verify")
    validate(metrics, pins, commit, parent, previous)
    (directory / "summary.json").write_text(json.dumps(metrics, sort_keys=True, allow_nan=False))
    return metrics
