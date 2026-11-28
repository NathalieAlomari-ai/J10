"""GS1 parsing: the expiry date inside a product's square code."""

import datetime as dt

import pytest

from cv_node.gs1 import GS, parse_gs1, parse_gs1_date

TODAY = dt.date(2026, 11, 28)


def test_bracketed_text_gives_product_expiry_and_batch():
    data = parse_gs1("(01)09501101530003(17)261031(10)AB123")
    assert data.gtin == "09501101530003"
    assert data.expiry == dt.date(2026, 10, 31)
    assert data.batch == "AB123"


def test_raw_text_with_group_separators():
    # Fixed-length values (01, 17) need no separator; a variable one (10) ends at GS.
    data = parse_gs1(f"{GS}01095011015300031726103110AB123{GS}21SN9")
    assert data.gtin == "09501101530003"
    assert data.expiry == dt.date(2026, 10, 31)
    assert data.batch == "AB123"
    assert data.serial == "SN9"


def test_raw_text_with_a_gs1_symbology_identifier():
    assert parse_gs1("]d2010950110153000317261031").expiry == dt.date(2026, 10, 31)


def test_best_before_is_used_when_there_is_no_expiry():
    assert parse_gs1("(01)09501101530003(15)270115").expiry == dt.date(2027, 1, 15)


def test_expiry_wins_over_best_before():
    assert parse_gs1("(01)09501101530003(15)270115(17)270301").expiry == dt.date(2027, 3, 1)


def test_four_digit_ai_is_parsed_without_eating_the_next_one():
    # 3103 = net weight in kg, 3 decimals: fixed 6 digits.
    data = parse_gs1("]d2010950110153000331030012501726103110LOT7")
    assert data.elements["3103"] == "001250"
    assert data.expiry == dt.date(2026, 10, 31)
    assert data.batch == "LOT7"


@pytest.mark.parametrize("text", [
    "https://example.com/product/42",  # a URL in a QR code
    "5901234123457",  # a plain EAN-13 number
    "hello",
    "(01)",  # an AI with no value
    "(01)09501101530003 junk(17)261031",  # bracketed, with something that isn't an AI
    "",
])
def test_things_that_are_not_gs1(text):
    assert parse_gs1(text) is None


def test_a_number_that_merely_parses_as_ais_is_not_gs1_without_a_product_id():
    assert parse_gs1("17261031") is None  # no marker, no GTIN
    assert parse_gs1(f"{GS}17261031").expiry == dt.date(2026, 10, 31)  # marked GS1: fine


def test_truncated_fixed_length_value_is_rejected():
    assert parse_gs1(f"{GS}0109501101") is None


# -- dates ----------------------------------------------------------------------------------

def test_day_00_means_the_last_day_of_the_month():
    assert parse_gs1_date("260200", TODAY) == dt.date(2026, 2, 28)
    assert parse_gs1_date("280200", TODAY) == dt.date(2028, 2, 29)


@pytest.mark.parametrize("text", ["261332", "261301", "26103", "2610AB"])
def test_invalid_dates(text):
    assert parse_gs1_date(text, TODAY) is None


def test_century_window_edges():
    assert parse_gs1_date("760101", TODAY) == dt.date(2076, 1, 1)  # 50 ahead: still this century
    assert parse_gs1_date("770101", TODAY) == dt.date(1977, 1, 1)  # 51 ahead: last century
