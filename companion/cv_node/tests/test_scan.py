"""Scanner (dedupe + report) with a fake reader, then j10-scan end to end on a photo."""

import datetime as dt
import json
import sys

import cv2
import numpy as np
import pytest

from cv_node.barcode_reader import Barcode
from cv_node.gs1 import parse_gs1
from cv_node.inventory import EXPIRED, OK
from cv_node.scan_cli import Scanner, annotate_codes, main

TODAY = dt.date(2026, 11, 28)
CORNERS = ((10, 10), (60, 10), (60, 60), (10, 60))
EXPIRED_CODE = Barcode("DataMatrix", "(01)09501101530003(17)261031", CORNERS,
                       parse_gs1("(01)09501101530003(17)261031"))
OK_CODE = Barcode("DataMatrix", "(01)09501101530003(17)271031", CORNERS,
                  parse_gs1("(01)09501101530003(17)271031"))
FRAME = np.zeros((100, 100, 3), dtype=np.uint8)


class FakeReader:
    name = "fake"

    def __init__(self, *per_frame):
        self._per_frame = list(per_frame)

    def read(self, frame):
        return self._per_frame.pop(0) if self._per_frame else []


def make_scanner(*per_frame, repeat_s=10.0):
    return Scanner(FakeReader(*per_frame), repeat_s=repeat_s, today=lambda: TODAY)


def test_a_new_code_is_reported_with_its_status():
    [report] = make_scanner([EXPIRED_CODE]).process(FRAME, now=0.0, wall_time=0.0)
    assert report.check.status == EXPIRED
    assert report.line().startswith("EXPIRED")


def test_the_same_code_seen_again_soon_is_not_reported_twice():
    scanner = make_scanner([EXPIRED_CODE], [EXPIRED_CODE], [EXPIRED_CODE])
    assert len(scanner.process(FRAME, 0.0, 0.0)) == 1
    assert scanner.process(FRAME, 0.2, 0.0) == []
    assert scanner.process(FRAME, 0.4, 0.0) == []


def test_a_code_is_reported_again_after_being_out_of_view_for_repeat_s():
    scanner = make_scanner([EXPIRED_CODE], [EXPIRED_CODE], [EXPIRED_CODE], repeat_s=10.0)
    scanner.process(FRAME, 0.0, 0.0)
    assert scanner.process(FRAME, 5.0, 0.0) == []
    # Seen at 5 s, so the 10 s count restarts there: unseen until 16 s means report again.
    assert len(scanner.process(FRAME, 16.0, 0.0)) == 1


def test_different_codes_in_one_frame_are_each_reported():
    reports = make_scanner([EXPIRED_CODE, OK_CODE]).process(FRAME, 0.0, 0.0)
    assert [r.check.status for r in reports] == [EXPIRED, OK]


def test_report_json_is_what_a_dashboard_needs():
    [report] = make_scanner([EXPIRED_CODE]).process(FRAME, 0.0, 1795000000.0)
    record = report.to_json()
    assert record["status"] == "expired"
    assert record["expiry"] == "2026-10-31"
    assert record["product_id"] == "09501101530003"
    assert record["days_left"] == -28
    json.dumps(record)  # serializable as-is


def test_annotate_marks_the_code_without_touching_the_original():
    [report] = make_scanner([EXPIRED_CODE]).process(FRAME, 0.0, 0.0)
    marked = annotate_codes(FRAME, [report])
    assert marked[10, 30].tolist() == [0, 0, 255]  # red outline: expired
    assert FRAME.sum() == 0


def test_j10_scan_on_a_photo_logs_the_expired_product(tmp_path, monkeypatch, capsys):
    zxingcpp = pytest.importorskip("zxingcpp")
    if not hasattr(zxingcpp, "create_barcode"):
        pytest.skip("this zxing-cpp can't draw codes")
    code = np.array(zxingcpp.write_barcode_to_image(
        zxingcpp.create_barcode("(01)09501101530003(17)250101", zxingcpp.DataMatrix), scale=5))
    photo = np.full((400, 600, 3), 100, dtype=np.uint8)
    photo[50:50 + code.shape[0], 50:50 + code.shape[1]] = cv2.cvtColor(code, cv2.COLOR_GRAY2BGR)
    cv2.imwrite(str(tmp_path / "shelf.png"), photo)
    (tmp_path / "products.csv").write_text("code,name,expiry\n9501101530003,Orange juice,\n",
                                           encoding="utf-8")

    log = tmp_path / "scans.jsonl"
    monkeypatch.setattr(sys, "argv", ["j10-scan", str(tmp_path / "shelf.png"),
                                      "--products", str(tmp_path / "products.csv"),
                                      "--log", str(log), "--save-dir", str(tmp_path / "out")])
    assert main() == 0

    out = capsys.readouterr().out
    assert "EXPIRED   Orange juice  exp 2025-01-01" in out
    [record] = [json.loads(line) for line in log.read_text(encoding="utf-8").splitlines()]
    assert record["name"] == "Orange juice"
    assert record["status"] == "expired"
    assert len(list((tmp_path / "out").glob("scan-*.jpg"))) == 1
