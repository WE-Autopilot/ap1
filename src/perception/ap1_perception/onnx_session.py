"""ONNX Runtime sessions shared by every perception model (YOLO, road segmentation).

The same code runs on CPU and GPU. Which one is used depends on the installed
onnxruntime package (onnxruntime vs onnxruntime-gpu) and the `device` argument:

- "cuda": CUDA through onnxruntime.
- "cpu": CPU only.
- "auto": CUDA if the installed onnxruntime supports it, otherwise CPU.
"""
from pathlib import Path

import onnxruntime as ort

CPU_PROVIDER = "CPUExecutionProvider"
CUDA_PROVIDER = "CUDAExecutionProvider"

_LFS_POINTER = b"version https://git-lfs.github.com/spec/v1"


def select_providers(device: str) -> list[str]:
    """Map a device name ("auto", "cuda", "cpu") to ONNX Runtime providers, fastest first."""
    available = ort.get_available_providers()
    if device == "cpu":
        return [CPU_PROVIDER]
    if device == "cuda":
        if CUDA_PROVIDER not in available:
            raise RuntimeError(
                f"device='cuda' requested but onnxruntime has no CUDA support "
                f"(available providers: {available}). Use the GPU image, or device='cpu'."
            )
        return [CUDA_PROVIDER, CPU_PROVIDER]
    if device == "auto":
        return [p for p in (CUDA_PROVIDER,) if p in available] + [CPU_PROVIDER]
    raise ValueError(f"Unknown device '{device}', expected 'auto', 'cuda' or 'cpu'")


def _session_options(threads: int) -> ort.SessionOptions:
    """CPU threading: a few threads that sleep while idle, so a node shares the CPU fairly.

    onnxruntime's default is one thread per core, busy-waiting ("spinning") between
    jobs. That keeps several cores at 100% even while idle, starves the other nodes
    and makes laptops throttle.
    """
    if threads < 1:
        raise ValueError(f"threads must be >= 1, got {threads}")
    opts = ort.SessionOptions()
    opts.intra_op_num_threads = threads  # threads that split one operation's maths between them
    opts.inter_op_num_threads = 1        # run the model's operations one after another
    opts.add_session_config_entry("session.intra_op.allow_spinning", "0")  # sleep, don't spin
    return opts


def create_session(model_path, device: str = "auto", threads: int = 4) -> ort.InferenceSession:
    """Open an .onnx model on the providers `device` selects, using `threads` CPU threads.

    Fails early on a missing file or an unfetched Git LFS pointer, and when CUDA
    is requested but silently falls back to CPU.
    """
    opts = _session_options(threads)
    model_path = Path(model_path)
    if not model_path.is_file():
        raise FileNotFoundError(f"Model not found at '{model_path}'")
    with open(model_path, "rb") as f:
        if f.read(len(_LFS_POINTER)) == _LFS_POINTER:
            raise RuntimeError(
                f"'{model_path}' is a Git LFS pointer, not the model. "
                f"Run 'git lfs pull' in the repo, then rebuild."
            )

    session = ort.InferenceSession(
        str(model_path),
        sess_options=opts,
        providers=select_providers(device),
    )
    # onnxruntime silently falls back (CUDA -> CPU) if CUDA's libraries fail to load
    if device == "cuda" and CUDA_PROVIDER not in session.get_providers():
        raise RuntimeError(
            f"device='cuda' requested but the {CUDA_PROVIDER} failed to load "
            f"(check the onnxruntime log above for the missing library)."
        )
    return session
