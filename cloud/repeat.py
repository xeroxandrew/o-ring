"""First prediction on native resets. Keep the two JAX runtimes separate."""
import contextlib
import json
import os
from pathlib import Path
import subprocess
import sys
import time

from cloud.pi05 import Yam, _digest
from cloud.policy import CASES, PIXELS, PROMPTS, _receive

FLAG = "--xla_gpu_autotune_level=0"
CACHE = Path("/artifacts/checkpoints")


def predict(model, seed, images, state):
    """Confirm tracing does not change the model's ordinary inference result."""
    if seed not in (0, 1):
        raise ValueError("Unexpected seed")
    model.reset(seed)
    hashes = {}
    actions = model.infer(images, state.copy(), PROMPTS["ring"], trace=hashes)
    model.reset(seed)
    started = time.perf_counter()
    plain = model.infer(images, state.copy(), PROMPTS["ring"])
    elapsed = time.perf_counter()-started
    return dict(hashes=hashes, actions=actions.tolist(), repeat_equal=_digest(plain)==hashes["targets"],
                warm_ms=elapsed*1000)


def serve():
    """The child sets compiler flags before JAX starts. Send measurement rows only."""
    import numpy as np

    output = sys.stdout
    with contextlib.redirect_stdout(sys.stderr):
        model = Yam(CACHE)
        stream = sys.stdin.buffer
        for _ in CASES["pi05repeat"]:
            seed = _receive(stream, 1)[0]
            state = np.frombuffer(_receive(stream, 56), "<f4")
            images = [np.frombuffer(_receive(stream, PIXELS), np.uint8).reshape(360,640,3) for _ in range(3)]
            row = predict(model, seed, images, state)
            print(json.dumps(row, allow_nan=False), file=output, flush=True)


class Probe:
    """One client per native process. The normal policy lock serializes requests."""
    def __init__(self, batch, index):
        self.batch = batch
        self.index = index

    def reset(self, seed):
        self.seed = seed

    def infer(self, images, state, prompt):
        import numpy as np

        if prompt != PROMPTS["ring"] or self.index in self.batch.inputs:
            raise ValueError("Expected one ring prediction")
        child = self.batch.child
        child.stdin.write(bytes([self.seed]) + state.tobytes() + b"".join(x.tobytes() for x in images))
        child.stdin.flush()
        line = child.stdout.readline(32768)
        if not line.endswith(b"\n"):
            raise ValueError("Missing first prediction")
        row = json.loads(line)
        actions = np.asarray(row["actions"], dtype="<f4")
        if _digest(actions) != row["hashes"]["targets"]:
            raise ValueError("Prediction changed in transit")
        self.batch.inputs[self.index] = (self.seed, images, state)
        self.batch.results[self.index] = {"fixed": row}
        return actions


class Batch:
    def __init__(self):
        self.inputs = {}
        self.results = {}

    @contextlib.contextmanager
    def sample(self):
        flags = os.environ.get("XLA_FLAGS", "")
        if "xla_gpu_autotune_level" in flags:
            raise ValueError("Expected the original compiler settings")
        env = dict(os.environ, XLA_FLAGS=(flags+" "+FLAG).strip())
        with subprocess.Popen([sys.executable, "-B", "-m", "cloud.repeat"], env=env,
                              stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL) as child:
            self.child = child
            try:
                yield
                child.stdin.close()
                if child.wait(timeout=60) or len(self.inputs) != len(CASES["pi05repeat"]):
                    raise ValueError("Incomplete first-command comparison")
            finally:
                if child.poll() is None:
                    child.kill()

    def control(self, mark):
        # The first process has exited. Reuse exactly the same observations
        # in arrival order, without holding two copies of the weights on GPU.
        model = Yam(CACHE, stage=mark)
        mark("default-inference")
        for index, inputs in self.inputs.items():
            self.results[index]["default"] = predict(model, *inputs)
        self.inputs.clear()


if __name__ == "__main__":
    serve()
