"""``j10-fetch-model``: downloads a detection model into ``models/``.

Model weights are deliberately not in the repo (see the top-level ``.gitignore``), so this
is the one-time step that puts them where ``CVNodeConfig`` looks. Standard library only —
it has to work on a freshly imaged Pi before anything else is installed.

Two models, both TensorFlow's own, both ending in the same ``TFLite_Detection_PostProcess``
output that ``detection.parse_ssd_outputs`` reads, so switching is only a matter of which
files ``J10_CV_DETECT_MODEL_PATH`` / ``J10_CV_DETECT_LABELS_PATH`` point at:

- ``ssd_mobilenet_v1`` -> ``detect.tflite`` + ``labelmap.txt``: the original. 300x300,
  fast, but weak: on JN-10 it scored clothes on a hanger 0.49 and real people 0.51-0.70.
- ``efficientdet_lite0`` -> ``efficientdet_lite0.tflite`` + ``efficientdet_lite0_labels.txt``:
  320x320, about 2-3x the compute, noticeably better at telling people from things
  (COCO mAP ~25 vs ~18-21). TensorFlow's Raspberry Pi example model.

Every download is checked against a SHA-256 pinned here.
"""

from __future__ import annotations

import argparse
import hashlib
import io
import sys
import urllib.request
import zipfile
from dataclasses import dataclass
from pathlib import Path


@dataclass(frozen=True)
class ModelSource:
    url: str
    sha256: str
    model_file: str
    labels_file: str
    # True: ``url`` is a zip holding detect.tflite + labelmap.txt. False: ``url`` is the
    # .tflite itself, with its labelmap embedded (TFLite metadata is a zip appended to it).
    zipped: bool


MODELS = {
    "ssd_mobilenet_v1": ModelSource(
        url="https://storage.googleapis.com/download.tensorflow.org/models/tflite/"
            "coco_ssd_mobilenet_v1_1.0_quant_2018_06_29.zip",
        sha256="a809cd290b4d6a2e8a9d5dad076e0bd695b8091974e0eed1052b480b2f21b6dc",
        model_file="detect.tflite",
        labels_file="labelmap.txt",
        zipped=True,
    ),
    "efficientdet_lite0": ModelSource(
        url="https://storage.googleapis.com/download.tensorflow.org/models/tflite/task_library/"
            "object_detection/rpi/lite-model_efficientdet_lite0_detection_metadata_1.tflite",
        sha256="2e04c53bfeac0ac2a30c057c7e2a777594ce39baaac35a92f74fb1e8c4fc4e0b",
        model_file="efficientdet_lite0.tflite",
        labels_file="efficientdet_lite0_labels.txt",
        zipped=False,
    ),
}
DEFAULT_MODEL = "efficientdet_lite0"
_DEFAULT_DEST = Path(__file__).resolve().parent.parent / "models"


def unpack(source: ModelSource, data: bytes) -> dict[str, bytes]:
    """The downloaded bytes as {file name: contents}, after checking the hash."""
    digest = hashlib.sha256(data).hexdigest()
    if digest != source.sha256:
        raise ValueError(f"checksum mismatch for {source.url}: got {digest}, expected {source.sha256}")
    archive = zipfile.ZipFile(io.BytesIO(data))
    if source.zipped:
        return {source.model_file: archive.read("detect.tflite"),
                source.labels_file: archive.read("labelmap.txt")}
    return {source.model_file: data, source.labels_file: archive.read("labelmap.txt")}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--model", choices=sorted(MODELS), default=DEFAULT_MODEL, help="default: %(default)s")
    parser.add_argument("--dest", type=Path, default=_DEFAULT_DEST, help="default: %(default)s")
    parser.add_argument("--force", action="store_true", help="re-download even if present")
    args = parser.parse_args()
    source = MODELS[args.model]

    if not args.force and all((args.dest / n).is_file() for n in (source.model_file, source.labels_file)):
        print(f"{args.model} already present in {args.dest}")
        return 0

    print(f"downloading {source.url}")
    with urllib.request.urlopen(source.url, timeout=60) as response:
        files = unpack(source, response.read())

    args.dest.mkdir(parents=True, exist_ok=True)
    for name, contents in files.items():
        (args.dest / name).write_bytes(contents)
        print(f"wrote {args.dest / name}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
