"""``j10-scan``: read the codes on products and report which are expired.

Point it at the camera, a video, or a photo. Every code it reads becomes one report:
what the product is, its expiry, and a status (expired / expiring soon / ok / no
expiry). Reports print to the terminal and, with ``--log``, are appended to a JSON-lines
file, one JSON object per line. That file is what a dashboard reads.

Runs on its own, like ``j10-detect``: no navigation, no shared memory, no bridge. The
drone's camera points forward, so this reads shelves as the pilot flies past them.

    j10-scan picamera2 --products products.csv --log scans.jsonl --save-dir scans/
"""

from __future__ import annotations

import argparse
import datetime as dt
import json
import logging
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Dict, List, Optional

import cv2
import numpy as np

from .barcode_reader import Barcode, BarcodeReader, create_barcode_reader
from .camera import frames_from
from .inventory import EXPIRED, EXPIRING_SOON, NO_EXPIRY, OK, Product, ProductCheck, check_product, load_products

_STATUS_TEXT = {
    EXPIRED: "EXPIRED",
    EXPIRING_SOON: "EXPIRING",
    OK: "OK",
    NO_EXPIRY: "NO DATE",
}
# BGR, for --save-dir images.
_STATUS_COLOR = {
    EXPIRED: (0, 0, 255),
    EXPIRING_SOON: (0, 165, 255),
    OK: (0, 200, 0),
    NO_EXPIRY: (200, 200, 200),
}


@dataclass(frozen=True)
class ScanReport:
    wall_time: float
    barcode: Barcode
    check: ProductCheck

    def to_json(self) -> Dict[str, object]:
        c = self.check
        return {
            "time": dt.datetime.fromtimestamp(self.wall_time).isoformat(timespec="seconds"),
            "product_id": c.product_id,
            "name": c.name,
            "status": c.status,
            "expiry": c.expiry.isoformat() if c.expiry else None,
            "expiry_source": c.expiry_source,
            "days_left": c.days_left,
            "batch": c.batch,
            "format": self.barcode.format,
            "text": self.barcode.text,
        }

    def line(self) -> str:
        c = self.check
        name = c.name or c.product_id
        expiry = f"exp {c.expiry.isoformat()} ({c.days_left:+d} d)" if c.expiry else "no expiry date"
        batch = f"  batch {c.batch}" if c.batch else ""
        return f"{_STATUS_TEXT[c.status]:9s} {name}  {expiry}{batch}  [{self.barcode.format}]"


class Scanner:
    """Decode a frame, check every code found, and report each product once.

    The camera sees the same label in many frames as the drone drifts past it. A code
    is reported when first seen and then again only after ``repeat_s`` without seeing
    it, so a report means "a product was found here", not "a frame was decoded".
    """

    def __init__(self, reader: BarcodeReader, products: Optional[Dict[str, Product]] = None,
                 warn_days: int = 30, repeat_s: float = 10.0,
                 today: Callable[[], dt.date] = dt.date.today):
        self.reader = reader
        self.products = products
        self.warn_days = warn_days
        self.repeat_s = repeat_s
        self._today = today
        self._last_seen: Dict[str, float] = {}

    def process(self, frame: "np.ndarray", now: float, wall_time: float) -> List[ScanReport]:
        reports = []
        for barcode in self.reader.read(frame):
            key = barcode.text
            last = self._last_seen.get(key)
            self._last_seen[key] = now
            if last is not None and now - last < self.repeat_s:
                continue
            check = check_product(barcode, self._today(), self.products, self.warn_days)
            reports.append(ScanReport(wall_time, barcode, check))
        return reports


def annotate_codes(frame: "np.ndarray", reports: List[ScanReport]) -> "np.ndarray":
    out = frame.copy() if frame.ndim == 3 else cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
    for report in reports:
        color = _STATUS_COLOR[report.check.status]
        quad = np.array(report.barcode.corners, dtype=np.int32).reshape(-1, 1, 2)
        cv2.polylines(out, [quad], True, color, 3)
        x, y = report.barcode.corners[0]
        label = f"{_STATUS_TEXT[report.check.status]} {report.check.name or report.check.product_id}"
        cv2.putText(out, label, (x, max(y - 8, 16)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
    return out


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("source", help="image file, video file, webcam index (e.g. 0), or 'picamera2'")
    parser.add_argument("--products", type=Path, help="product list CSV (code,name,expiry)")
    parser.add_argument("--log", type=Path, help="append every report to this JSON-lines file")
    parser.add_argument("--save-dir", type=Path, help="save a marked-up photo of every report here")
    parser.add_argument("--warn-days", type=int, default=30,
                        help="'expiring soon' this many days ahead (default: %(default)s)")
    parser.add_argument("--repeat-s", type=float, default=10.0,
                        help="report the same code again only after this long unseen (default: %(default)s)")
    parser.add_argument("--width", type=int, default=1280, help="camera width (default: %(default)s)")
    parser.add_argument("--height", type=int, default=720, help="camera height (default: %(default)s)")
    parser.add_argument("--no-autofocus", action="store_true", help="leave the Camera Module 3 lens fixed")
    parser.add_argument("--backend", default="auto", choices=("auto", "zxing", "opencv"))
    parser.add_argument("--max-frames", type=int, default=0, help="stop after N frames (default: never)")
    parser.add_argument("--every", type=int, default=1, help="only decode every Nth frame")
    args = parser.parse_args()

    logging.basicConfig(level=logging.INFO, format="%(levelname)-8s %(name)s: %(message)s")
    reader = create_barcode_reader(args.backend)
    products = load_products(args.products) if args.products else None
    scanner = Scanner(reader, products, args.warn_days, args.repeat_s)
    if args.save_dir:
        args.save_dir.mkdir(parents=True, exist_ok=True)
    log = open(args.log, "a", encoding="utf-8") if args.log else None
    print(f"reading codes with {reader.name}"
          + (f", {len(products)} products in the list" if products is not None else ", no product list"))

    timings: List[float] = []
    counts: Dict[str, int] = {}
    frames = 0
    try:
        for i, frame in enumerate(frames_from(args.source, args.width, args.height,
                                              autofocus=not args.no_autofocus)):
            if frame is None or i % args.every:
                continue
            started = time.monotonic()
            reports = scanner.process(frame, started, time.time())
            timings.append((time.monotonic() - started) * 1000.0)
            frames += 1
            for report in reports:
                counts[report.check.status] = counts.get(report.check.status, 0) + 1
                print(report.line(), flush=True)
                if log is not None:
                    log.write(json.dumps(report.to_json(), ensure_ascii=False) + "\n")
                    log.flush()  # a dashboard reading the file sees it now, not at exit
            if reports and args.save_dir:
                stamp = dt.datetime.now().strftime("%Y%m%d-%H%M%S")
                cv2.imwrite(str(args.save_dir / f"scan-{stamp}-{i:05d}.jpg"), annotate_codes(frame, reports))
            if args.max_frames and frames >= args.max_frames:
                break
    except KeyboardInterrupt:
        pass
    finally:
        if log is not None:
            log.close()

    if not timings:
        print("no frames processed")
        return 1
    median = sorted(timings)[len(timings) // 2]
    summary = ", ".join(f"{counts[s]} {_STATUS_TEXT[s].lower()}" for s in _STATUS_TEXT if s in counts) or "no codes"
    print(f"\n{frames} frames, median {median:.0f} ms per frame ({1000.0 / max(median, 1e-3):.1f} fps max): "
          f"{summary}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
