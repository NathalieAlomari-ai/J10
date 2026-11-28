"""The decision: given a code read off a product, is that product OK, expiring, or
expired?

The expiry date comes from one of two places:

1. **The code itself**, when it's a GS1 code with an expiry (AI 17) or best-before
   (AI 15) date. Usually the square Data Matrix/QR code. This wins: it's the date of
   *this* item's batch.
2. **The product list**, a CSV the warehouse keeps, for codes that carry only a product
   number (a plain EAN-13/UPC barcode). Columns: ``code,name,expiry``. ``code`` is the
   barcode number or GTIN; ``expiry`` (YYYY-MM-DD) may be blank. The list also gives the
   product its name on the report, whichever code was read.

Kept free of the camera and the decoder so every rule is tested on plain values.
"""

from __future__ import annotations

import csv
import datetime as dt
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, Optional

from .barcode_reader import Barcode

EXPIRED = "expired"
EXPIRING_SOON = "expiring_soon"
OK = "ok"
NO_EXPIRY = "no_expiry"  # read fine, but no date in the code or the list


@dataclass(frozen=True)
class Product:
    code: str
    name: str
    expiry: Optional[dt.date] = None


@dataclass(frozen=True)
class ProductCheck:
    product_id: str
    name: Optional[str]
    expiry: Optional[dt.date]
    expiry_source: Optional[str]  # "code" or "list"
    status: str
    days_left: Optional[int]
    batch: Optional[str]


def _normalize(code: str) -> str:
    code = code.strip()
    # A GTIN is written with 8, 12, 13 or 14 digits depending on where it's printed;
    # GS1 codes always carry 14. Pad so all forms of one product match.
    return code.zfill(14) if code.isdigit() and len(code) <= 14 else code


def load_products(path: Path) -> Dict[str, Product]:
    products = {}
    with open(path, newline="", encoding="utf-8-sig") as f:  # -sig: CSVs saved by Excel
        for line, row in enumerate(csv.DictReader(f), start=2):
            code = (row.get("code") or "").strip()
            if not code:
                continue
            expiry_text = (row.get("expiry") or "").strip()
            try:
                expiry = dt.date.fromisoformat(expiry_text) if expiry_text else None
            except ValueError:
                raise ValueError(f"{path}:{line}: expiry {expiry_text!r} is not YYYY-MM-DD") from None
            products[_normalize(code)] = Product(code, (row.get("name") or "").strip(), expiry)
    return products


def check_product(barcode: Barcode, today: dt.date, products: Optional[Dict[str, Product]] = None,
                  warn_days: int = 30) -> ProductCheck:
    product_id = barcode.product_id
    listed = (products or {}).get(_normalize(product_id))

    expiry, source = None, None
    if barcode.gs1 is not None and barcode.gs1.expiry is not None:
        expiry, source = barcode.gs1.expiry, "code"
    elif listed is not None and listed.expiry is not None:
        expiry, source = listed.expiry, "list"

    if expiry is None:
        status, days_left = NO_EXPIRY, None
    else:
        days_left = (expiry - today).days
        if days_left < 0:
            status = EXPIRED
        elif days_left <= warn_days:
            status = EXPIRING_SOON
        else:
            status = OK

    return ProductCheck(
        product_id=product_id,
        name=listed.name if listed is not None and listed.name else None,
        expiry=expiry,
        expiry_source=source,
        status=status,
        days_left=days_left,
        batch=barcode.gs1.batch if barcode.gs1 is not None else None,
    )
