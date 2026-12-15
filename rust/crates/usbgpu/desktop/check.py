"""Run the Rust ONNX worker against a Python ONNX Runtime oracle."""
import argparse
import json
import math
import os
import shutil
from pathlib import Path
from queue import Empty, Queue
import subprocess
import tempfile
import threading
import time

import numpy as np
import onnxruntime as ort
import psutil

HERE = Path(__file__).resolve().parent
MIB = 1024**2
DTYPES = {"tensor(float)": "float32", "tensor(float16)": "float16", "tensor(uint8)": "uint8"}


def build():
    cmd = ["cargo", "build", "--release", "--locked", "-j2", "--message-format=json-render-diagnostics"]
    messages = subprocess.check_output(cmd, cwd=HERE, encoding="utf-8")
    return next(m["executable"] for m in map(json.loads, messages.splitlines()) if m.get("executable"))


def runtime(provider):
    capi = Path(ort.__file__).resolve().parent / "capi"
    if os.name == "nt":
        dll = capi / "onnxruntime.dll"
        bins = [capi, *(capi.parent.parent / "nvidia").glob("*/bin")]
        os.environ["PATH"] = os.pathsep.join([*map(str, bins), os.environ["PATH"]])
        if provider == "cuda":
            ort.preload_dlls()
    else:
        dll = next(capi.glob("libonnxruntime.so*"), None)
    if not dll or not dll.is_file():
        raise RuntimeError("ONNX Runtime shared library missing from Python wheel")
    return dll


def reference(model, provider):
    ep = "CUDAExecutionProvider" if provider == "cuda" else "CPUExecutionProvider"
    if ep not in ort.get_available_providers():
        raise RuntimeError(f"{ep} unavailable")
    options = ort.SessionOptions()
    options.intra_op_num_threads = 2
    session = ort.InferenceSession(str(model), sess_options=options, providers=[ep])
    if session.get_providers()[0] != ep:
        raise RuntimeError(f"unexpected provider fallback: {session.get_providers()}")
    session.disable_fallback()
    return session


def gpu_snapshot(provider):
    # WDDM may not expose per-process VRAM. Label device-wide samples separately.
    if provider != "cuda" or not shutil.which("nvidia-smi"):
        return None
    try:
        result = subprocess.check_output(
            ["nvidia-smi", "--query-gpu=index,name,memory.used", "--format=csv,noheader,nounits"],
            timeout=5, encoding="utf-8")
        return result.strip().splitlines()
    except (OSError, subprocess.SubprocessError):
        return None


def layout(nodes):
    ports = []
    size = 0
    for node in nodes:
        if node.type not in DTYPES or any(type(d) is not int or d < 1 for d in node.shape):
            raise ValueError(f"unsupported tensor {node.name} {node.type} {node.shape}")
        dtype = DTYPES[node.type]
        length = math.prod(node.shape) * np.dtype(dtype).itemsize
        size += length
        if size > 128 * MIB:
            raise ValueError("tensor batch exceeds 128 MiB")
        ports.append(dict(name=node.name, shape=node.shape, dtype=dtype, bytes=length))
    return ports


def cases(session, inputs, outputs):
    rng = np.random.default_rng(824)
    state = {}
    for _ in range(3):
        feed = {}
        for p in inputs:
            name, shape, dtype = p["name"], p["shape"], p["dtype"]
            if name in state:
                data = state[name]
            elif name.startswith("state_"):
                data = np.zeros(shape, dtype=dtype)
            elif dtype == "uint8":
                data = rng.integers(0, 256, shape, dtype=np.uint8)
            else:
                data = rng.uniform(-0.25, 0.25, shape).astype(dtype)
            feed[name] = data
        expected = session.run(None, feed)
        for p, data in zip(outputs, expected, strict=True):
            if p["name"].startswith("next_state_"):
                state[p["name"][5:]] = data
        yield b"".join(x.tobytes() for x in feed.values()), expected


class Worker:
    def __init__(self, cmd, path, provider):
        self.cmd = [*cmd, path, provider]
        self.path = path
        self.lines = Queue(maxsize=8)

    def __enter__(self):
        self.path.write_bytes(b"")
        self.child = subprocess.Popen(self.cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        self.reader = threading.Thread(target=self.read_lines, daemon=True)
        self.reader.start()
        return self

    def read_lines(self):
        for line in self.child.stdout:
            self.lines.put(line)
        self.lines.put(None)

    def __exit__(self, *_):
        if self.child.poll() is None:
            self.child.kill()
        self.child.wait(timeout=10)
        self.reader.join(timeout=2)
        self.child.stdin.close()
        self.child.stdout.close()

    def receive(self, timeout, allow_error=False):
        try:
            line = self.lines.get(timeout=timeout)
        except Empty as exc:
            raise TimeoutError("Rust worker did not reply") from exc
        if not line:
            raise RuntimeError(f"unexpected worker exit {self.child.poll()}")
        msg = json.loads(line)
        if isinstance(msg, dict) and "error" in msg and not allow_error:
            raise RuntimeError(msg["error"])
        return msg

    def send(self, cmd):
        self.child.stdin.write(cmd)
        self.child.stdin.flush()

    def start(self, inputs, outputs):
        for percent in (0, 20, 92):
            msg = self.receive(240)
            if msg["progress"] != percent:
                raise RuntimeError(f"invalid loading progress {msg}")
            print(json.dumps({"progress": percent, "stage": msg["stage"]}), flush=True)
        if msg["inputs"] != inputs or msg["outputs"] != outputs:
            raise RuntimeError("Rust and Python tensor layouts differ")
        self.proc = psutil.Process(self.child.pid)

    def frame(self, shared, packed, timeout, warm=False):
        start = time.perf_counter_ns()
        shared.seek(0)
        if shared.write(packed) != len(packed):
            raise IOError("incomplete shared file write")
        self.send(b"r")
        if warm:
            msg = self.receive(timeout)
            if msg["progress"] != 100:
                raise RuntimeError("warm-up did not complete")
            print(json.dumps(msg), flush=True)
        run_ms = self.receive(timeout)["run_us"] / 1000
        result = shared.read()
        return result, run_ms, (time.perf_counter_ns() - start) / 1e6


def compare(raw, expected, outputs, stats):
    offset = 0
    for p, ref in zip(outputs, expected, strict=True):
        stop = offset + p["bytes"]
        got = np.frombuffer(raw[offset:stop], dtype=p["dtype"]).reshape(p["shape"])
        if ref.shape != got.shape or ref.dtype != got.dtype:
            raise ValueError(f"reference layout changed for {p['name']}")
        delta = np.abs(got.astype(np.float64) - ref)
        if not np.isfinite(delta).all():
            raise ValueError(f"non-finite output {p['name']}")
        row = stats.setdefault(p["name"], [0., 0., 0])
        row[0] = max(row[0], float(delta.max()))
        row[1] += float(delta.sum())
        row[2] += delta.size
        offset = stop
    if offset != len(raw):
        raise ValueError("unexpected output length")


def exercise(cmd, path, args, inputs, outputs, frames):
    def worker():
        return Worker(cmd, path, args.provider)

    # Simulate a hung child without any delay hook in the inference implementation.
    with worker() as w:
        w.start(inputs, outputs)
        w.proc.suspend()
        w.send(b"r")
        try:
            w.receive(0.25)
        except TimeoutError:
            pass  # __exit__ kills and reaps the suspended child
        else:
            raise RuntimeError("missing timeout")
    stats = {}
    with worker() as w:
        w.start(inputs, outputs)
        with path.open("r+b", buffering=0) as shared:
            packed, expected = frames[0]
            raw, _, _ = w.frame(shared, packed, 120, warm=True)
            compare(raw, expected, outputs, stats)
        w.send(b"?")
        if "error" not in w.receive(5, allow_error=True) or w.child.wait(timeout=5) == 0:
            raise RuntimeError("invalid command was not rejected")

    run, roundtrip, rss = [], [], []
    start = time.perf_counter()
    with worker() as w:
        w.start(inputs, outputs)
        load_ms = (time.perf_counter() - start) * 1000
        with path.open("r+b", buffering=0) as shared:
            for i in range(6):
                packed, expected = frames[i % len(frames)]
                raw, _, _ = w.frame(shared, packed, 120, warm=i == 0)
                compare(raw, expected, outputs, stats)
            w.send(b"z")
            shared.seek(0)
            if w.receive(5) != 1 or any(shared.read()):
                raise RuntimeError("reset failed")
            gpu_start = gpu_snapshot(args.provider)
            for i in range(args.frames + 1):
                packed, expected = frames[i % len(frames)]
                raw, ms, total = w.frame(shared, packed, args.timeout)
                compare(raw, expected, outputs, stats)
                rss.append(w.proc.memory_info().rss / MIB)
                if i:
                    run.append(ms)
                    roundtrip.append(total)
            gpu_end = gpu_snapshot(args.provider)
        w.send(b"q")
        if w.child.wait(timeout=5):
            raise RuntimeError("unclean shutdown")

    def latency(samples):
        return dict(zip(("p50", "p95", "p99"), np.percentile(samples, [50, 95, 99]).tolist()))

    errors = {name: dict(max_abs_diff=mx, mean_abs_diff=s / n) for name, (mx, s, n) in stats.items()}
    growth = rss[-1] - rss[0]
    passed = growth <= args.rss_mib and all(x[0] <= args.atol for x in stats.values())
    print(json.dumps(dict(passed=passed, provider=args.provider, ort=ort.__version__, frames=args.frames,
                          timeout_restart=True, error_restart=True, reset=True, load_ms=load_ms,
                          run_ms=latency(run), roundtrip_ms=latency(roundtrip),
                          gpu_device_index_name_used_mib=dict(start=gpu_start, end=gpu_end),
                          rss_mib=dict(start=rss[0], end=rss[-1], peak=max(rss), growth=growth),
                          atol=args.atol, rss_limit_mib=args.rss_mib, outputs=errors), allow_nan=False))
    return 0 if passed else 1


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("model", type=Path)
    parser.add_argument("--provider", choices=["cuda", "cpu"], default="cuda")
    parser.add_argument("--frames", type=int, default=300)
    parser.add_argument("--timeout", type=float, default=10.)
    parser.add_argument("--atol", type=float, default=1e-3)
    parser.add_argument("--rss-mib", type=float, default=64.)
    args = parser.parse_args()
    if not 1 <= args.frames <= 100000 or not 0 < args.timeout <= 240:
        parser.error("invalid frame count or timeout")
    if not all(math.isfinite(x) and x >= 0 for x in [args.atol, args.rss_mib]):
        parser.error("tolerances must be finite and nonnegative")
    model = args.model.resolve(strict=True)
    dll = runtime(args.provider)
    exe = build()
    session = reference(model, args.provider)
    inputs, outputs = layout(session.get_inputs()), layout(session.get_outputs())
    frames = list(cases(session, inputs, outputs))
    del session
    with tempfile.TemporaryDirectory(prefix="orca-scratch-usbgpu-") as folder:
        return exercise([exe, dll, model], Path(folder) / "shared.bin", args, inputs, outputs, frames)


if __name__ == "__main__":
    raise SystemExit(main())
