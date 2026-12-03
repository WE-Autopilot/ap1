"""Unit tests for the shared onnxruntime session helper. No model or GPU needed."""
import pytest

from ap1_perception import onnx_session
from ap1_perception.onnx_session import CPU_PROVIDER, CUDA_PROVIDER


# onnxruntime's real providers depend on the image (CPU or GPU), so fake them
@pytest.fixture
def cuda_available(monkeypatch):
    monkeypatch.setattr(onnx_session.ort, 'get_available_providers', lambda: [CUDA_PROVIDER, CPU_PROVIDER])


@pytest.fixture
def cuda_missing(monkeypatch):
    monkeypatch.setattr(onnx_session.ort, 'get_available_providers', lambda: [CPU_PROVIDER])


def test_cpu_never_uses_gpu(cuda_available):
    assert onnx_session.select_providers('cpu') == [CPU_PROVIDER]


def test_cuda_with_cuda(cuda_available):
    assert onnx_session.select_providers('cuda') == [CUDA_PROVIDER, CPU_PROVIDER]


def test_cuda_without_cuda_fails(cuda_missing):
    with pytest.raises(RuntimeError):
        onnx_session.select_providers('cuda')


def test_auto_uses_cuda(cuda_available):
    assert onnx_session.select_providers('auto') == [CUDA_PROVIDER, CPU_PROVIDER]


def test_auto_falls_back_to_cpu(cuda_missing):
    assert onnx_session.select_providers('auto') == [CPU_PROVIDER]


def test_unknown_device_fails():
    with pytest.raises(ValueError):
        onnx_session.select_providers('tensorrt')


def test_session_options_limit_threads_and_spinning():
    opts = onnx_session._session_options(threads=3)
    assert opts.intra_op_num_threads == 3
    assert opts.inter_op_num_threads == 1
    assert opts.get_session_config_entry('session.intra_op.allow_spinning') == '0'


def test_missing_model_fails(tmp_path):
    with pytest.raises(FileNotFoundError):
        onnx_session.create_session(tmp_path / 'missing.onnx')


def test_lfs_pointer_fails(tmp_path):
    pointer = tmp_path / 'model.onnx'
    pointer.write_bytes(b'version https://git-lfs.github.com/spec/v1\noid sha256:abc\nsize 1\n')
    with pytest.raises(RuntimeError, match='Git LFS pointer'):
        onnx_session.create_session(pointer)
