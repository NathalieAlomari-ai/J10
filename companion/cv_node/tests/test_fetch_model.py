"""fetch_model's unpacking and checksum, with hand-made archives: no network."""

import hashlib
import io
import zipfile

import pytest

from cv_node.fetch_model import DEFAULT_MODEL, MODELS, ModelSource, unpack
from cv_node.config import CVNodeConfig


def zipped(files):
    buf = io.BytesIO()
    with zipfile.ZipFile(buf, "w") as z:
        for name, data in files.items():
            z.writestr(name, data)
    return buf.getvalue()


def source(data, zipped_=True):
    return ModelSource("https://example.invalid/m", hashlib.sha256(data).hexdigest(),
                       "m.tflite", "m_labels.txt", zipped_)


def test_a_zip_gives_the_model_and_its_labelmap():
    data = zipped({"detect.tflite": b"MODEL", "labelmap.txt": b"???\nperson\n"})
    assert unpack(source(data), data) == {"m.tflite": b"MODEL", "m_labels.txt": b"???\nperson\n"}


def test_a_tflite_with_metadata_keeps_its_bytes_and_gives_the_embedded_labels():
    # TFLite metadata is a zip appended to the model: the file is both.
    data = b"FLATBUFFER-MODEL" + zipped({"labelmap.txt": b"person\nbicycle\n"})
    assert unpack(source(data, zipped_=False), data) == {"m.tflite": data, "m_labels.txt": b"person\nbicycle\n"}


def test_a_wrong_checksum_is_refused():
    data = zipped({"detect.tflite": b"MODEL", "labelmap.txt": b"person\n"})
    with pytest.raises(ValueError, match="checksum"):
        unpack(source(data), data + b"tampered")


def test_the_default_model_is_where_the_node_looks():
    m = MODELS[DEFAULT_MODEL]
    config = CVNodeConfig()
    assert config.detect_model_path == f"models/{m.model_file}"
    assert config.detect_labels_path == f"models/{m.labels_file}"


def test_a_separate_labels_file_is_checked_too():
    model, labels = b"MODEL", b"person\nbicycle\n"
    src = ModelSource("https://example.invalid/m", hashlib.sha256(model).hexdigest(), "m.tflite",
                      "m_labels.txt", False, "https://example.invalid/l", hashlib.sha256(labels).hexdigest())
    assert unpack(src, model, labels) == {"m.tflite": model, "m_labels.txt": labels}
    with pytest.raises(ValueError, match="checksum"):
        unpack(src, model, labels + b"x")
