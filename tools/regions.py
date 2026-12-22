#!/usr/bin/env python3
"""Write web/regions.json (ISO 3166 countries and subdivisions) for the settings page.
Needs: pip install pycountry==24.6.1"""
import json
from pathlib import Path
import pycountry

out = {c.alpha_2.lower(): {"name": getattr(c, "common_name", c.name), "regions": {}} for c in pycountry.countries}
for s in pycountry.subdivisions:
    country, code = s.code.lower().split("-", 1)
    out[country]["regions"][code] = s.name
(Path(__file__).resolve().parent.parent / "web" / "regions.json").write_text(
    json.dumps(out, ensure_ascii=False, separators=(",", ":"), sort_keys=True) + "\n")
