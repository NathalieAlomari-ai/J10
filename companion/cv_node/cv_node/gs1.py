"""GS1: the standard that puts a product's ID, batch and expiry date *inside* its barcode.

The square code on the back of a product (a Data Matrix or QR code) is often a GS1 code.
Its text is a chain of "Application Identifiers" (AIs), each a short number in front of a
value:

    (01)09501101530003(17)261031(10)AB123
     |  GTIN (product)  | expiry  | batch
                         2026-10-31

That's what makes "is this product expired?" answerable from the code alone, with no
database. A plain retail barcode (EAN-13/UPC, the striped kind) carries only the product
number; its expiry has to come from the warehouse's own product list (see
``inventory.py``).

Readers hand the same data over in two shapes, both handled here:

- **Human-readable**, with brackets, as above (what zxing-cpp returns as ``text``).
- **Raw**, no brackets: values run together, a variable-length value ends at a GS
  character (ASCII 29), and the whole thing may start with GS or a symbology identifier
  such as ``]d2``.

Only the AIs an inventory check needs are named; any other AI is still parsed and kept,
so long as its length is known.
"""

from __future__ import annotations

import calendar
import datetime as dt
import re
from dataclasses import dataclass, field
from typing import Dict, Optional

GS = "\x1d"

# Values of these AIs have a fixed length, so a raw string needs no GS after them.
# (GS1 General Specifications, "pre-defined length" table.)
_FIXED_LENGTH = {
    "00": 18, "01": 14, "02": 14, "03": 14, "04": 16,
    "11": 6, "12": 6, "13": 6, "14": 2, "15": 6, "16": 6, "17": 6, "18": 2, "19": 2,
    "20": 2, "31": 6, "32": 6, "33": 6, "34": 6, "35": 6, "36": 6, "41": 13,
}
# How many digits the AI itself has, by its first two digits. 2 unless listed.
_AI_LENGTH = {
    "23": 3, "24": 3, "25": 3, "40": 3, "42": 3, "31": 4, "32": 4, "33": 4, "34": 4, "35": 4, "36": 4, "39": 4,
    "41": 3, "70": 4, "71": 3, "72": 4, "80": 4, "81": 4, "82": 4,
}
# Two-digit AIs that exist with a variable-length value. Every AI that is neither here
# nor in _FIXED_LENGTH is read as variable-length (runs to the next GS). That's right for
# nearly all of the rare 4-digit ones; the few that are fixed and not followed by a GS
# would mis-parse, which only costs the elements after them.
_KNOWN_VARIABLE_2 = {"10", "21", "22", "30", "37", "90", "91", "92", "93", "94", "95", "96", "97", "98", "99"}

_SYMBOLOGY_PREFIX = re.compile(r"^\][A-Za-z][0-9]")
# Symbology identifiers that mean "this symbol carries GS1 data": Data Matrix, QR,
# Code 128, DataBar, Aztec.
_GS1_SYMBOLOGIES = {"]d2", "]Q3", "]C1", "]e0", "]z1"}
_HRI_ELEMENT = re.compile(r"\((\d{2,4})\)([^(]*)")


@dataclass(frozen=True)
class GS1Data:
    elements: Dict[str, str] = field(default_factory=dict)

    @property
    def gtin(self) -> Optional[str]:
        return self.elements.get("01") or self.elements.get("02")

    @property
    def batch(self) -> Optional[str]:
        return self.elements.get("10")

    @property
    def serial(self) -> Optional[str]:
        return self.elements.get("21")

    @property
    def expiry(self) -> Optional[dt.date]:
        """AI 17 (expiry date), or failing that AI 15 (best before)."""
        for ai in ("17", "15"):
            if ai in self.elements:
                return parse_gs1_date(self.elements[ai])
        return None


def parse_gs1_date(yymmdd: str, today: Optional[dt.date] = None) -> Optional[dt.date]:
    """A GS1 date: YYMMDD, where DD=00 means "the last day of that month".

    The century follows GS1's sliding window: a year more than 50 years ahead of today
    belongs to the previous century, and one 50 or more years behind to the next.
    """
    if len(yymmdd) != 6 or not yymmdd.isdigit():
        return None
    yy, month, day = int(yymmdd[:2]), int(yymmdd[2:4]), int(yymmdd[4:6])
    if not 1 <= month <= 12:
        return None
    this_year = (today or dt.date.today()).year
    century = this_year // 100 * 100
    diff = yy - this_year % 100
    if diff >= 51:
        century -= 100
    elif diff <= -50:
        century += 100
    year = century + yy
    if day == 0:
        day = calendar.monthrange(year, month)[1]
    try:
        return dt.date(year, month, day)
    except ValueError:
        return None


def parse_gs1(text: str) -> Optional[GS1Data]:
    """``text`` in either shape (see the module docstring). ``None`` if it isn't GS1:
    a URL in a QR code, a bare EAN-13 number, anything that doesn't parse cleanly."""
    # Not plain strip(): Python counts GS (ASCII 29) as whitespace, and a leading GS is
    # what marks a raw string as GS1.
    text = text.strip(" \t\r\n")
    if text.startswith("("):
        return _parse_hri(text)
    return _parse_raw(text)


def _parse_hri(text: str) -> Optional[GS1Data]:
    elements = {}
    position = 0
    for match in _HRI_ELEMENT.finditer(text):
        if match.start() != position:
            return None  # junk between elements: not GS1 after all
        ai, value = match.group(1), match.group(2)
        if not _valid_value(ai, value):
            return None
        elements[ai] = value
        position = match.end()
    if position != len(text) or not elements:
        return None
    return GS1Data(elements)


def _valid_value(ai: str, value: str) -> bool:
    if not value or any(c.isspace() for c in value):  # GS1's character set has no spaces
        return False
    fixed = _FIXED_LENGTH.get(ai[:2])
    return fixed is None or (len(value) == fixed and value.isdigit())


def _ai_length(data: str) -> int:
    return _AI_LENGTH.get(data[:2], 2)


def _is_known_ai(ai: str) -> bool:
    head = ai[:2]
    if len(ai) == 2:
        return head in _FIXED_LENGTH or head in _KNOWN_VARIABLE_2
    return True  # three- and four-digit AIs: _AI_LENGTH only lists real families


def _parse_raw(text: str) -> Optional[GS1Data]:
    had_marker = False
    if _SYMBOLOGY_PREFIX.match(text):
        had_marker = text[:3] in _GS1_SYMBOLOGIES
        text = text[3:]
    if text.startswith(GS):
        text = text[1:]
        had_marker = True
    elements = {}
    while text:
        ai_len = _ai_length(text)
        ai = text[:ai_len]
        if len(ai) < ai_len or not ai.isdigit() or not _is_known_ai(ai):
            return None
        text = text[ai_len:]
        fixed = _FIXED_LENGTH.get(ai[:2])
        if fixed is not None:
            value, text = text[:fixed], text[fixed:]
            if text.startswith(GS):  # allowed, if pointless, after a fixed-length value
                text = text[1:]
        else:
            value, _, text = text.partition(GS)
        if not _valid_value(ai, value):
            return None
        elements[ai] = value
    if not elements:
        return None
    # A plain number like an EAN-13 ("5901234123457") can happen to parse as AIs. Without
    # a GS1 marker, only accept it if it holds a product ID -- the reason to read GS1 at
    # all -- and nothing was left over.
    if not had_marker and "01" not in elements and "02" not in elements:
        return None
    return GS1Data(elements)
