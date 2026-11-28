"""Decoding real code images. zxing-cpp both draws the codes and reads them; the OpenCV
fallback reads a QR code zxing-cpp drew. Skipped where zxing-cpp isn't installed."""

import datetime as dt

import cv2
import numpy as np
import pytest

from cv_node.barcode_reader import Barcode, OpenCVReader, ZXingReader, create_barcode_reader

zxingcpp = pytest.importorskip("zxingcpp")
if not hasattr(zxingcpp, "create_barcode"):
    pytest.skip("this zxing-cpp can't draw codes", allow_module_level=True)


def draw(content, fmt, scale=4):
    return np.array(zxingcpp.write_barcode_to_image(zxingcpp.create_barcode(content, fmt), scale=scale))


def on_shelf(*codes, size=(480, 640)):
    """Codes pasted onto a gray, color "shelf photo", the way the camera delivers it."""
    canvas = np.full((*size, 3), 90, dtype=np.uint8)
    x = 20
    for code in codes:
        h, w = code.shape
        canvas[40:40 + h, x:x + w] = cv2.cvtColor(code, cv2.COLOR_GRAY2BGR)
        x += w + 40
    return canvas


def test_reads_the_expiry_from_a_data_matrix():
    frame = on_shelf(draw("(01)09501101530003(17)261031(10)AB123", zxingcpp.DataMatrix))
    [code] = ZXingReader().read(frame)
    assert code.format == "DataMatrix"
    assert code.gs1.expiry == dt.date(2026, 10, 31)
    assert code.product_id == "09501101530003"


def test_reads_several_codes_in_one_frame():
    frame = on_shelf(draw("5901234123457", zxingcpp.EAN13, scale=2),
                     draw("SHELF-A3", zxingcpp.QRCode))
    codes = {c.format: c for c in ZXingReader().read(frame)}
    assert set(codes) == {"EAN13", "QRCode"}
    assert codes["EAN13"].product_id == "05901234123457"  # padded to a 14-digit GTIN
    assert codes["QRCode"].gs1 is None
    assert codes["QRCode"].product_id == "SHELF-A3"


def test_corners_locate_the_code_in_the_frame():
    frame = on_shelf(draw("SHELF-A3", zxingcpp.QRCode))
    [code] = ZXingReader().read(frame)
    cx, cy = code.center
    assert 20 < cx < 20 + 132 and 40 < cy < 40 + 132


def test_blank_frame_reads_nothing():
    assert ZXingReader().read(np.full((240, 320), 128, dtype=np.uint8)) == []


def test_opencv_fallback_reads_a_qr_code_with_gs1_text():
    frame = on_shelf(draw("(01)09501101530003(17)261031", zxingcpp.QRCode))
    [code] = [c for c in OpenCVReader().read(frame) if c.format == "QRCode"]
    assert code.gs1.expiry == dt.date(2026, 10, 31)


def test_auto_backend_prefers_zxing():
    assert create_barcode_reader("auto").name == "zxing-cpp"


def test_unknown_backend_is_rejected():
    with pytest.raises(ValueError):
        create_barcode_reader("tesseract")


def test_product_id_of_a_non_numeric_code_is_its_text():
    assert Barcode("Code128", "ABC-1", ((0, 0),) * 4).product_id == "ABC-1"


def test_auto_backend_falls_back_to_opencv_without_zxing(monkeypatch):
    import cv_node.barcode_reader as module

    def missing():
        raise ImportError("no zxingcpp")

    monkeypatch.setattr(module, "ZXingReader", missing)
    assert create_barcode_reader("auto").name == "opencv"
    with pytest.raises(ImportError):
        create_barcode_reader("zxing")
