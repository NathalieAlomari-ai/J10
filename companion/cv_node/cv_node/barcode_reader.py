"""Finding and decoding the codes on products: barcodes, QR codes, Data Matrix.

No neural network here. Barcode decoders are classic computer vision: find the code's
finder pattern, sample its modules, check its error correction. That's what makes this
fast and dependable enough for a Pi Zero 2W, and why a code that decodes at all is
almost never misread (the checksum would fail).

Two backends, chosen automatically:

- **zxing-cpp** (``pip install zxing-cpp``, in the ``scan`` extra). The one to use: it
  reads every format a product is likely to carry, including Data Matrix, the small
  square code most often used for GS1 (expiry dates). Its wheels cover 64-bit Raspberry
  Pi OS.
- **OpenCV** (already installed for the rest of cv_node). The fallback, so scanning
  works on a board where zxing-cpp won't install: QR codes, plus 1D barcodes on OpenCV
  4.8 or newer. **No Data Matrix.**
"""

from __future__ import annotations

import logging
from dataclasses import dataclass
from typing import List, Optional, Protocol, Tuple

import cv2
import numpy as np

from .gs1 import GS1Data, parse_gs1

logger = logging.getLogger(__name__)

Point = Tuple[int, int]


@dataclass(frozen=True)
class Barcode:
    format: str  # e.g. "DataMatrix", "QRCode", "EAN13"
    text: str  # what the code says, GS1 in its bracketed form
    corners: Tuple[Point, Point, Point, Point]  # pixel corners, clockwise from top-left
    gs1: Optional[GS1Data] = None

    @property
    def product_id(self) -> str:
        """What to look the product up by: the GTIN if it has one, else the code's text.
        A UPC-A/EAN-13 *is* a GTIN, padded to 14 digits the way GS1 codes carry it, so
        the same product matches whichever code it was read from."""
        if self.gs1 is not None and self.gs1.gtin:
            return self.gs1.gtin
        if self.format in ("EAN13", "EAN8", "UPCA", "UPCE", "ITF14") and self.text.isdigit():
            return self.text.zfill(14)
        return self.text

    @property
    def center(self) -> Point:
        xs, ys = zip(*self.corners)
        return (sum(xs) // 4, sum(ys) // 4)


class BarcodeReader(Protocol):
    name: str

    def read(self, frame: "np.ndarray") -> List[Barcode]:
        """Every code found in a BGR or grayscale frame. Empty when there are none."""
        ...


def _gray(frame: "np.ndarray") -> "np.ndarray":
    return frame if frame.ndim == 2 else cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)


def _gs1_from(text: str, raw: str, flagged_gs1: bool) -> Optional[GS1Data]:
    # Bracketed text parses on its own. Otherwise only trust raw data the decoder
    # flagged as GS1 -- a random QR payload shouldn't be squeezed into AIs.
    data = parse_gs1(text)
    if data is None and flagged_gs1:
        data = parse_gs1(raw)
    return data


class ZXingReader:
    name = "zxing-cpp"

    def __init__(self):
        import zxingcpp  # noqa: PLC0415 -- optional dependency, see module docstring

        self._zx = zxingcpp

    def read(self, frame: "np.ndarray") -> List[Barcode]:
        found = []
        for result in self._zx.read_barcodes(_gray(frame)):
            if not result.valid:
                continue
            p = result.position
            corners = tuple((int(c.x), int(c.y)) for c in (p.top_left, p.top_right, p.bottom_right, p.bottom_left))
            flagged = result.content_type == self._zx.ContentType.GS1
            raw = bytes(result.bytes).decode("latin-1")
            found.append(Barcode(result.format.name, result.text, corners, _gs1_from(result.text, raw, flagged)))
        return found


class OpenCVReader:
    name = "opencv"

    def __init__(self):
        self._qr = cv2.QRCodeDetector()
        self._linear = cv2.barcode.BarcodeDetector() if hasattr(cv2, "barcode") else None
        if self._linear is None:
            logger.warning("this OpenCV has no barcode module: QR codes only")

    def read(self, frame: "np.ndarray") -> List[Barcode]:
        gray = _gray(frame)
        found = []
        ok, texts, points, _ = self._qr.detectAndDecodeMulti(gray)
        if ok:
            for text, quad in zip(texts, points):
                if text:
                    found.append(Barcode("QRCode", text, _corners(quad), _gs1_from(text, text, False)))
        if self._linear is not None:
            ok, texts, types, points = self._linear.detectAndDecodeWithType(gray)
            if ok:
                for text, kind, quad in zip(texts, types, points):
                    if text:
                        fmt = kind.replace("_", "").replace("-", "")  # "EAN_13" -> "EAN13"
                        found.append(Barcode(fmt, text, _corners(quad), None))
        return found


def _corners(quad: "np.ndarray") -> Tuple[Point, Point, Point, Point]:
    return tuple((int(x), int(y)) for x, y in np.asarray(quad).reshape(4, 2))


def create_barcode_reader(backend: str = "auto") -> BarcodeReader:
    """``auto`` takes zxing-cpp when it's installed and says so when it falls back."""
    if backend in ("auto", "zxing"):
        try:
            return ZXingReader()
        except ImportError:
            if backend == "zxing":
                raise
            logger.warning("zxing-cpp not installed, falling back to OpenCV: no Data Matrix "
                           "codes (pip install zxing-cpp)")
    if backend in ("auto", "opencv"):
        return OpenCVReader()
    raise ValueError(f"unknown barcode backend {backend!r} (auto, zxing, opencv)")
