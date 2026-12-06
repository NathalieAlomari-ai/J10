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
  320x320, about 2x the compute, far fewer false people than the original, but it
  scored a person's legs (what the camera sees of someone 1 m ahead) only 0.63 and
  missed a small, far person. TensorFlow's Raspberry Pi example model.
- ``mobiledet`` -> ``mobiledet.tflite`` + ``mobiledet_labels.txt`` (the default):
  SSDLite-MobileDet (CPU build, 320x320), about the same compute as Lite0. On a
  people/no-people test set shrunk to the camera's 320x240 (2026-12-06) it caught 12 of
  12 people (legs only: 0.61; still 10 of 10 at 3x the distance, all >= 0.54) and
  scored empty scenes 0.19 at most: the widest gap of the models tried (Lite1/2/3 too).
  From Google Coral's test data (Apache-2.0), with its COCO labels file.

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
    # .tflite itself, with its labelmap embedded (TFLite metadata is a zip appended to it)
    # unless ``labels_url`` gives a separate labels file.
    zipped: bool
    labels_url: str = ""
    labels_sha256: str = ""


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
    "mobiledet": ModelSource(
        url="https://raw.githubusercontent.com/google-coral/test_data/master/"
            "ssdlite_mobiledet_coco_qat_postprocess.tflite",
        sha256="32c486140391eb4dc43fca7113ad392be632dc5366687f2731f73d740678693f",
        model_file="mobiledet.tflite",
        labels_file="mobiledet_labels.txt",
        zipped=False,
        labels_url="https://raw.githubusercontent.com/google-coral/test_data/master/coco_labels.txt",
        labels_sha256="dc183f003fc753c4c43fae6fdf7f387559449573f13fa32e517fb7453fd380f1",
    ),
}
DEFAULT_MODEL = "mobiledet"
_DEFAULT_DEST = Path(__file__).resolve().parent.parent / "models"


def _check(url: str, data: bytes, sha256: str) -> None:
    digest = hashlib.sha256(data).hexdigest()
    if digest != sha256:
        raise ValueError(f"checksum mismatch for {url}: got {digest}, expected {sha256}")


def unpack(source: ModelSource, data: bytes, labels: bytes = b"") -> dict[str, bytes]:
    """The downloaded bytes as {file name: contents}, after checking the hashes.
    ``labels``: the separately downloaded labels file, for a source with ``labels_url``."""
    _check(source.url, data, source.sha256)
    if source.labels_url:
        _check(source.labels_url, labels, source.labels_sha256)
        return {source.model_file: data, source.labels_file: labels}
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

    def get(url: str) -> bytes:
        print(f"downloading {url}")
        with urllib.request.urlopen(url, timeout=60) as response:
            return response.read()

    files = unpack(source, get(source.url), get(source.labels_url) if source.labels_url else b"")

    args.dest.mkdir(parents=True, exist_ok=True)
    for name, contents in files.items():
        (args.dest / name).write_bytes(contents)
        print(f"wrote {args.dest / name}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
