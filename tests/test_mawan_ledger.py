# -*- coding: utf-8 -*-
"""MW and the original bay planner share one Forward Planner queue.

They must not replace each other's derived rows, and a hand-drawn row must
survive both.  This is the ledger half of "入栏规划器 MW版 不影响原来的".
"""
from __future__ import print_function

import json
import os
import tempfile

from port_planner.core import convention as K
from port_planner.core import ledger as LEDGER


def _read(path):
    with open(path, "rb") as handle:
        return json.loads(handle.read().decode("utf-8"))


def _write(path, rows):
    with open(path, "wb") as handle:
        handle.write(json.dumps({"schema": K.SCHEMA_VERSION,
                                 "job": ["x"], "groups": rows},
                                ensure_ascii=False).encode("utf-8"))


def test_mw_and_bay_families_coexist_without_touching_hand_drawn():
    tmp = tempfile.mkdtemp(prefix="pp-mawan-ledger-")
    path = os.path.join(tmp, "groups.json")
    old = [
        # Hand-drawn rows carry no bay stamp at all.
        {"group_no": 1, "start": [0.0, 0.0, 0.0],
         "end": [1.0, 1.0, 0.0], "written": False, "ever_written": False},
        {"group_no": 2, "start": [0.0, 0.0, 0.0],
         "end": [1.0, 1.0, 0.0], "written": False, "ever_written": False,
         "bay": "L9>L8#head"},
    ]
    _write(path, old)

    mw_group = {
        "src": "M1", "dst": "M2", "target_has_bay": True,
        "start": [2.0, 2.0, 0.0], "end": [3.0, 3.0, 0.0],
        "status": "OK",
    }
    added, mine, kept = LEDGER.merge_bay_groups(
        path, os.path.join(tmp, "m.qgz"), [mw_group],
        group_key=lambda group: "MW:M1>M2#bay",
        family=K.MW_FAMILY,
        extra_fields=("target_has_bay", "status"))
    assert len(added) == 1, added
    assert mine == [] and len(kept) == 2, (mine, kept)
    rows = _read(path)["groups"]
    assert len(rows) == 3, rows
    by_key = dict((row.get(K.BAY_TAG), row) for row in rows)
    assert any(row.get("group_no") == 1 and K.BAY_TAG not in row
               for row in rows), rows
    assert by_key["L9>L8#head"] is not None
    mw_row = by_key["MW:M1>M2#bay"]
    assert mw_row[K.FAMILY_FIELD] == K.MW_FAMILY, mw_row
    assert mw_row["target_has_bay"] is True, mw_row

    bay_group = {"src": "L1", "dst": "L2", "case": "head",
                 "start": [4.0, 4.0, 0.0], "end": [5.0, 5.0, 0.0]}
    added2, mine2, kept2 = LEDGER.merge_bay_groups(
        path, os.path.join(tmp, "m.qgz"), [bay_group])
    assert len(added2) == 1 and len(mine2) == 1 and len(kept2) == 2, \
        (added2, mine2, kept2)
    rows = _read(path)["groups"]
    assert len(rows) == 3, rows
    keys = set(row.get(K.BAY_TAG) for row in rows)
    assert "MW:M1>M2#bay" in keys
    assert "L1>L2#head" in keys
    assert "L9>L8#head" not in keys
    assert any(row.get("group_no") == 1 and K.BAY_TAG not in row
               for row in rows), rows
