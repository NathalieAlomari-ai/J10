"""The expired / expiring / ok decision, on plain values: no camera, no decoder."""

import datetime as dt

import pytest

from cv_node.barcode_reader import Barcode
from cv_node.gs1 import parse_gs1
from cv_node.inventory import (EXPIRED, EXPIRING_SOON, NO_EXPIRY, OK, Product, check_product,
                               load_products)

TODAY = dt.date(2026, 11, 28)
CORNERS = ((0, 0), (10, 0), (10, 10), (0, 10))


def gs1_code(text, fmt="DataMatrix"):
    return Barcode(fmt, text, CORNERS, parse_gs1(text))


def ean(number):
    return Barcode("EAN13", number, CORNERS, None)


@pytest.mark.parametrize("expiry, status", [
    ("261127", EXPIRED),  # yesterday
    ("261128", EXPIRING_SOON),  # today: still usable today
    ("261228", EXPIRING_SOON),  # exactly 30 days
    ("261229", OK),  # 31 days
])
def test_status_from_the_expiry_in_the_code(expiry, status):
    check = check_product(gs1_code(f"(01)09501101530003(17){expiry}"), TODAY)
    assert check.status == status
    assert check.expiry_source == "code"


def test_days_left_and_batch_are_reported():
    check = check_product(gs1_code("(01)09501101530003(17)261031(10)AB123"), TODAY)
    assert check.status == EXPIRED
    assert check.days_left == -28
    assert check.batch == "AB123"
    assert check.product_id == "09501101530003"


def test_plain_barcode_takes_its_expiry_from_the_product_list():
    products = {"05901234123457": Product("5901234123457", "Milk 1L", dt.date(2026, 11, 1))}
    check = check_product(ean("5901234123457"), TODAY, products)
    assert check.status == EXPIRED
    assert check.expiry_source == "list"
    assert check.name == "Milk 1L"


def test_the_date_in_the_code_wins_over_the_list():
    # The list has the product's usual date; the code has *this* batch's.
    products = {"09501101530003": Product("09501101530003", "Juice", dt.date(2027, 6, 1))}
    check = check_product(gs1_code("(01)09501101530003(17)261001"), TODAY, products)
    assert check.status == EXPIRED
    assert check.expiry_source == "code"
    assert check.name == "Juice"  # the name still comes from the list


def test_no_date_anywhere():
    check = check_product(ean("5901234123457"), TODAY)
    assert check.status == NO_EXPIRY
    assert check.expiry is None and check.days_left is None


def test_warn_days_is_configurable():
    code = gs1_code("(01)09501101530003(17)261210")  # 12 days left
    assert check_product(code, TODAY, warn_days=7).status == OK
    assert check_product(code, TODAY, warn_days=14).status == EXPIRING_SOON


def test_load_products_matches_any_way_the_number_is_written(tmp_path):
    path = tmp_path / "products.csv"
    path.write_text("code,name,expiry\n5901234123457,Milk 1L,2026-11-01\nSHELF-A3,Shelf label,\n",
                    encoding="utf-8")
    products = load_products(path)
    # Read as a GS1 code (14 digits) rather than the EAN-13 printed in the list.
    check = check_product(gs1_code("(01)05901234123457"), TODAY, products)
    assert check.name == "Milk 1L"
    assert check.status == EXPIRED
    assert products["SHELF-A3"].expiry is None


def test_load_products_reads_an_excel_csv_with_a_bom(tmp_path):
    path = tmp_path / "products.csv"
    path.write_bytes("﻿code,name,expiry\n123,Tea,2027-01-01\n".encode("utf-8"))
    assert load_products(path)["00000000000123"].name == "Tea"


def test_load_products_rejects_a_bad_date_with_its_line_number(tmp_path):
    path = tmp_path / "products.csv"
    path.write_text("code,name,expiry\n123,Tea,01/01/2027\n", encoding="utf-8")
    with pytest.raises(ValueError, match="products.csv:2"):
        load_products(path)
