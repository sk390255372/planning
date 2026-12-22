# -*- coding: utf-8 -*-
"""The group queue: numbering, redraw replacement, and the merge promises.

Every assertion here is one of the two promises the ledger makes (hand-drawn
groups are never touched, numbers are stable across regeneration) or one of the
three traps that cost real debugging time: ``ever_written`` vs ``written`` on a
redraw, stamping a COPY instead of the loaded dicts, and renumbering a redraw.
"""
from __future__ import print_function

import json
import os
import shutil
import tempfile

from port_planner.core import ledger as L
from port_planner.core import bay_core as C


def _ledger(tmpdir, name=u"ledger.json", project=None, output_nos=None):
    path = os.path.join(tmpdir, name)
    return L.Ledger(path, project_path=project or u"", output_nos=output_nos)


def test_new_group_gets_number_one_and_is_not_written():
    tmp = tempfile.mkdtemp(prefix="fpledger-")
    try:
        led = _ledger(tmp)
        no, total, replaced = led.add_group([1.0, 2.0, 0.0], [3.0, 4.0, 0.0])
        assert (no, total, replaced) == (1, 1, False), (no, total, replaced)
        g = led.load()[0]
        assert g["written"] is False and g["ever_written"] is False
        assert g["trailer_phi"] is None
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def test_redraw_replaces_in_place_and_keeps_ever_written():
    tmp = tempfile.mkdtemp(prefix="fpledger-")
    try:
        led = _ledger(tmp)
        led.add_group([1.0, 2.0, 0.0], [3.0, 4.0, 0.0])
        groups = led.load()
        groups[0]["written"] = True
        groups[0]["ever_written"] = True
        led.save(groups)

        no, total, replaced = led.add_group([1.0, 2.0, 0.0], [3.0, 4.0, 0.0])
        assert replaced is True and total == 1 and no == 1, (no, total, replaced)
        g = led.load()[0]
        assert g["written"] is False, "a redraw must be pending again"
        assert g["ever_written"] is True, (
            "ever_written must survive a redraw, or the next Run renumbers the "
            "group and writes a SECOND row for the same manoeuvre")
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def test_a_moved_line_is_a_new_group():
    tmp = tempfile.mkdtemp(prefix="fpledger-")
    try:
        led = _ledger(tmp)
        led.add_group([1.0, 2.0, 0.0], [3.0, 4.0, 0.0])
        no, total, replaced = led.add_group([1.0, 2.5, 0.0], [3.0, 4.0, 0.0])
        assert replaced is False and total == 2 and no == 2, (no, total, replaced)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def test_mark_written_must_stamp_the_loaded_dicts():
    """The original bug: stamping copies leaves the store saying "not written",
    so the next Run plans the group again and the output gets a second row.

    The contract is "load once, stamp those dicts, save those dicts" -- which is
    why the test has to save the very list it loaded, not a fresh load().
    """
    tmp = tempfile.mkdtemp(prefix="fpledger-")
    try:
        led = _ledger(tmp)
        led.add_group([1.0, 2.0, 0.0], [3.0, 4.0, 0.0])
        groups = led.load()
        pending = [g for g in groups if not g.get("written")]
        n = led.mark_written(pending, [{"qid": 0, "code": 0}])
        assert n == 1, n
        led.save(groups)              # what the caller does after planning
        stored = led.load()[0]
        assert stored["written"] is True and stored["ever_written"] is True
        # The failure this guards: stamping a DIFFERENT load and then saving the
        # original leaves the store saying "not written".
        led2 = _ledger(tmp, name=u"other.json")
        led2.add_group([5.0, 5.0, 0.0], [6.0, 6.0, 0.0])
        groups2 = led2.load()
        led2.mark_written(led2.pending(), [{"qid": 0, "code": 0}])
        led2.save(groups2)            # save the un-stamped list
        assert led2.load()[0]["written"] is False, (
            "this is exactly the bug: a copy was stamped, the loaded dicts were "
            "saved, and the group is planned a second time")
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def test_mark_written_ignores_failed_codes():
    tmp = tempfile.mkdtemp(prefix="fpledger-")
    try:
        led = _ledger(tmp)
        led.add_group([1.0, 2.0, 0.0], [3.0, 4.0, 0.0])
        pending = led.pending()
        for code in (1, 2, 3, 5, 6, 99):
            assert led.mark_written(pending, [{"qid": 0, "code": code}]) == 0
        assert led.load()[0]["written"] is False
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def test_clear_pending_keeps_generated_groups():
    tmp = tempfile.mkdtemp(prefix="fpledger-")
    try:
        led = _ledger(tmp)
        led.add_group([1.0, 2.0, 0.0], [3.0, 4.0, 0.0])
        led.add_group([11.0, 12.0, 0.0], [13.0, 14.0, 0.0])
        groups = led.load()
        groups[0]["written"] = True
        led.save(groups)
        kept = led.clear_pending()
        assert kept == 1, kept
        assert len(led.load()) == 1
        assert led.load()[0]["group_no"] == 1
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def test_numbering_continues_past_the_output_layer():
    tmp = tempfile.mkdtemp(prefix="fpledger-")
    try:
        led = _ledger(tmp, output_nos=lambda: [1, 2, 3, 4, 5])
        assert led.next_group_no() == 6, led.next_group_no()
        assert led.numbering_note(), "a note must explain why the next is 6"
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def test_renumber_protects_a_row_it_does_not_own_but_spares_a_redraw():
    tmp = tempfile.mkdtemp(prefix="fpledger-")
    try:
        led = _ledger(tmp, output_nos=lambda: [1, 2])
        groups = [
            # never written, but its number is already in the layer -> renumber
            {"group_no": 1, "start": [0, 0, 0], "end": [1, 1, 0],
             "written": False, "ever_written": False},
            # a redraw: it HAS been written, its row is its own -> keep
            {"group_no": 2, "start": [5, 5, 0], "end": [6, 6, 0],
             "written": False, "ever_written": True},
        ]
        changed = led.renumber_pending([g for g in groups if not g["written"]],
                                       groups)
        assert changed == 1, changed
        assert groups[0]["group_no"] == 3, groups[0]["group_no"]
        assert groups[1]["group_no"] == 2, groups[1]["group_no"]
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def test_delete_returns_the_numbers_the_layer_must_drop():
    tmp = tempfile.mkdtemp(prefix="fpledger-")
    try:
        led = _ledger(tmp)
        for i in range(3):
            led.add_group([float(i), 0.0, 0.0], [float(i) + 0.5, 1.0, 0.0])
        removed, doomed = led.delete([2])
        assert removed == 1, removed
        assert doomed == [2], doomed
        assert [g["group_no"] for g in led.load()] == [1, 3]
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def test_purge_only_generated_keeps_drawn_ones():
    tmp = tempfile.mkdtemp(prefix="fpledger-")
    try:
        led = _ledger(tmp)
        led.add_group([0.0, 0.0, 0.0], [1.0, 0.0, 0.0])
        led.add_group([10.0, 0.0, 0.0], [11.0, 0.0, 0.0])
        groups = led.load()
        groups[0]["written"] = True
        led.save(groups)
        removed, _doomed = led.purge(only_generated=True)
        assert removed == 1, removed
        assert [g["group_no"] for g in led.load()] == [2]
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def test_ledger_from_another_project_is_refused():
    """A file copied or renamed by hand must not leak one project's groups into
    another: the stored job key is checked, not just the filename."""
    tmp = tempfile.mkdtemp(prefix="fpledger-")
    try:
        project_a = os.path.join(tmp, "a.qgz")
        project_b = os.path.join(tmp, "b.qgz")
        path = L.store_path(os.path.join(tmp, "queue.json"), project_a)
        led_a = L.Ledger(path, project_path=project_a)
        led_a.add_group([1.0, 2.0, 0.0], [3.0, 4.0, 0.0])
        assert len(led_a.load()) == 1
        led_b = L.Ledger(path, project_path=project_b)
        assert led_b.load() == [], "another project's ledger must read as empty"
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def test_store_path_is_hashed_per_project():
    path = L.store_path(r"C:\cfg\queue.json", r"C:\maps\wanhai.qgz")
    assert os.path.dirname(path) == r"C:\cfg"
    assert path.endswith(".json") and "_" in os.path.basename(path)
    h = L.project_hash(r"C:\maps\wanhai.qgz")
    assert len(h) == 10, h
    assert h in path
    # case/separator normalisation must not change the key
    assert h == L.project_hash(r"c:\MAPS\wanhai.qgz")


def test_sibling_path_appends_before_the_extension():
    got = L.sibling_path(os.path.join(u"out", u"forward_paths.gpkg"),
                         u"_vehicle_sweep")
    assert got == os.path.join(u"out", u"forward_paths_vehicle_sweep.gpkg"), got


# ---------------------------------------------------------------------------
# merge_bay_groups: the Bay Planner -> Forward Planner hand-off
# ---------------------------------------------------------------------------
def _bay_group(src, dst, case, sx=0.0, sy=0.0, ex=10.0, ey=10.0):
    return {"src": src, "dst": dst, "case": case,
            "start": [sx, sy, 0.0], "end": [ex, ey, 0.0]}


def test_merge_never_touches_hand_drawn_groups():
    tmp = tempfile.mkdtemp(prefix="fpledger-")
    try:
        path = os.path.join(tmp, "queue.json")
        hand = {"group_no": 7, "start": [1.0, 2.0, 3.0], "end": [4.0, 5.0, 6.0],
                "trailer_phi": 0.1, "written": True, "ever_written": True}
        L.ledger_dump = None  # noqa: F841  (documentation: no hidden writer)
        with open(path, "wb") as fh:
            fh.write(json.dumps({"job": [], "groups": [hand]}).encode("utf-8"))

        added, mine, kept = L.merge_bay_groups(
            path, r"C:\maps\wanhai.qgz", [_bay_group("T1", "R1", "head")])
        assert len(added) == 1 and mine == [] and len(kept) == 1
        data = json.loads(open(path, "rb").read().decode("utf-8"))
        nos = sorted(g["group_no"] for g in data["groups"])
        assert nos == [7, 8], nos
        assert data["groups"][0]["start"] == [1.0, 2.0, 3.0]
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def test_merge_keeps_the_number_of_a_group_that_keeps_its_key():
    tmp = tempfile.mkdtemp(prefix="fpledger-")
    try:
        path = os.path.join(tmp, "queue.json")
        project = r"C:\maps\wanhai.qgz"
        groups = [_bay_group("T1", "R1", "head"), _bay_group("T1", "R1", "second")]
        L.merge_bay_groups(path, project, groups)
        first = dict((g[L.K.BAY_TAG], g["group_no"])
                     for g in json.loads(open(path, "rb").read())["groups"])
        # regenerate with the same two keys plus one new one
        L.merge_bay_groups(path, project,
                           groups + [_bay_group("T2", "R1", "head")])
        data = json.loads(open(path, "rb").read().decode("utf-8"))
        second = dict((g[L.K.BAY_TAG], g["group_no"]) for g in data["groups"])
        for key, no in first.items():
            assert second[key] == no, (key, no, second[key])
        assert len(data["groups"]) == 3
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def test_merge_carries_ever_written_but_not_written():
    tmp = tempfile.mkdtemp(prefix="fpledger-")
    try:
        path = os.path.join(tmp, "queue.json")
        project = r"C:\maps\wanhai.qgz"
        groups = [_bay_group("T1", "R1", "head")]
        L.merge_bay_groups(path, project, groups)
        data = json.loads(open(path, "rb").read().decode("utf-8"))
        data["groups"][0]["written"] = True
        data["groups"][0]["ever_written"] = True
        with open(path, "wb") as fh:
            fh.write(json.dumps(data).encode("utf-8"))

        L.merge_bay_groups(path, project, groups)
        row = json.loads(open(path, "rb").read().decode("utf-8"))["groups"][0]
        assert row["ever_written"] is True, (
            "losing ever_written makes the planner treat a seeded row as new and "
            "write a second copy of the same manoeuvre")
        assert "written" not in row or row["written"] is not True, (
            "written must not be inherited: the group has to be planned again")
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def test_merge_stamps_src_map_so_another_project_refuses_it():
    tmp = tempfile.mkdtemp(prefix="fpledger-")
    try:
        path = os.path.join(tmp, "queue.json")
        project = r"C:\maps\wanhai.qgz"
        added, _m, _k = L.merge_bay_groups(
            path, project, [_bay_group("T1", "R1", "head")],
            sources={"lanes": "a.shp", "bays": "b.shp", "links": "c.dbf"})
        row = added[0]
        assert row[L.K.SRC_MAP] == L.project_hash(project)
        assert row["src_lanes"] == "a.shp"
        assert row["src_map_path"] == os.path.normcase(os.path.abspath(project))
        assert row["start"] == [0.0, 0.0, 0.0]
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def test_group_key_matches_bay_core():
    g = _bay_group("T1", "R1", "head")
    assert C.group_key(g) == u"T1>R1#head", C.group_key(g)
