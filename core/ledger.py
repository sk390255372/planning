# -*- coding: utf-8 -*-
"""ledger -- the queue of drawn start/end poses, one file per project.

WHY A FILE PER PROJECT, NOT ONE FILE WITH A KEY INSIDE
------------------------------------------------------
A single file can only hold one project's groups, so switching projects and
drawing anything would overwrite the other one's queue -- and the queue is what
makes a redraw replace its own row instead of adding a second copy of the same
line. With a file each, going there and back finds both projects where they were
left.

WHY THE FILE IS KEYED BY A HASH OF THE PROJECT PATH
---------------------------------------------------
The ArcMap build keyed it by the .mxd path so that two maps shared nothing. That
property is kept verbatim for .qgz: ``<root>_<md5(normcase(abspath(qgz)))[:10]>.json``.
The Forward Planner's output rows carry the same hash in ``src_map``, which is
how a pose derived for one project is refused by another.

THREE THINGS THAT ARE LOAD-BEARING (each one is a bug that was paid for):
  * a redraw keeps ``ever_written`` and clears only ``written`` -- otherwise the
    next Generate renumbers the row and writes a SECOND copy of the manoeuvre;
  * ``renumber_pending`` never renumbers a redraw, only a never-written group
    whose number is already taken in the output layer;
  * ``clear_pending`` keeps generated groups -- they are the ledger a redraw is
    matched against.

This module is storage and numbering only. Deleting rows from the output layer
belongs to qgisio.write; the numbers to delete are returned from here so the two
halves cannot drift.
"""
from __future__ import print_function

import hashlib
import json
import os

from . import convention as K

from . import bay_core as _bay


#: A redraw lands this close. Deliberately far tighter than the planner's own
#: 0.5 m / 2.9 deg goal tolerance, so this can never merge two lines the planner
#: would treat as different -- it only absorbs the noise of clicking the same
#: corner twice.
GROUP_MATCH_M = 0.01
GROUP_MATCH_RAD = 0.0002


def normcase_abspath(path):
    return os.path.normcase(os.path.abspath(path or u""))


def project_hash(project_path):
    """md5(normcase(abspath(project)))[:10], or u"" without a project."""
    if not project_path:
        return u""
    try:
        return hashlib.md5(
            normcase_abspath(project_path).encode("utf-8")).hexdigest()[:10]
    except Exception:
        return u""


def job_key(project_path):
    """The ``job`` value this project's ledger must carry."""
    return [normcase_abspath(project_path) if project_path else u""]


def store_path(store_root, project_path):
    """``<root>_<hash>.json`` for this project; ``<root>`` itself when unsaved."""
    if not project_path:
        return store_root
    root, ext = os.path.splitext(store_root)
    return u"%s_%s%s" % (root, project_hash(project_path), ext)


def sibling_path(out_path, suffix):
    """``forward_paths.shp`` + ``_vehicle_sweep`` -> ``forward_paths_vehicle_sweep.shp``"""
    if not out_path:
        return u""
    root, ext = os.path.splitext(out_path)
    return root + suffix + ext


class Ledger(object):
    """The group queue for ONE project.

    ``output_nos`` is a callable returning the GROUP_NO values already present in
    the output layer. It is injected rather than queried here because this module
    must not import GIS: the layer is the durable record of numbering, but only
    the caller knows which layer is the output.
    """

    def __init__(self, path, project_path=u"", output_nos=None):
        self.path = path
        self.project_path = project_path or u""
        self._output_nos = output_nos or (lambda: [])

    # -- storage ----------------------------------------------------------
    def load(self):
        """Saved groups, oldest first. A missing or damaged file is [], never an
        exception: losing it must not make the tool unusable. The stored job key
        is still checked, so a file copied or renamed by hand cannot leak one
        project's groups into another."""
        try:
            with open(self.path, "rb") as fh:
                data = json.loads(fh.read().decode("utf-8"))
        except Exception:
            return []
        if isinstance(data, dict):
            if list(data.get("job") or []) != job_key(self.project_path):
                return []
            data = data.get("groups")
        if not isinstance(data, list):
            return []
        return [g for g in data
                if isinstance(g, dict) and "start" in g and "end" in g]

    def save(self, groups):
        root = os.path.dirname(self.path)
        if root and not os.path.isdir(root):
            os.makedirs(root)
        payload = {
            "schema": K.SCHEMA_VERSION,
            "job": job_key(self.project_path),
            "groups": groups,
        }
        with open(self.path, "wb") as fh:
            fh.write(json.dumps(payload, ensure_ascii=False,
                                indent=1).encode("utf-8"))

    # -- numbering --------------------------------------------------------
    def output_group_nos(self):
        try:
            return list(self._output_nos() or [])
        except Exception:
            return []

    def next_group_no(self):
        """max+1, not len+1.

        Written groups stay in the store as the ledger a redraw is matched
        against, so the store's length and its numbering drift apart the moment
        anything has been generated -- and len+1 would then hand out a number
        that is already taken.
        """
        nxt = 0
        taken = [g.get("group_no") for g in self.load()] + self.output_group_nos()
        for n in taken:
            try:
                nxt = max(nxt, int(n or 0))
            except (TypeError, ValueError):
                pass
        return nxt + 1

    def numbering_note(self):
        """Why the next number is not 1, when it is not. Silent renumbering reads
        as a bug and the reason is not guessable from the screen."""
        taken = self.output_group_nos()
        if not taken:
            return u""
        name = os.path.basename(self.path)
        return (u"组号会接着输出图层里已有的 %d 行继续编，不会覆盖已写出的行。"
                u"想从 1 重新开始，请在设置里换一个新的输出图层。（当前队列：%s）"
                % (len(taken), name))

    def renumber_pending(self, pending, groups):
        """Give a never-written group a fresh number if the layer already uses it.

        A group that has NEVER been written owns no row, so if its number already
        appears in the output layer that row belongs to a different group -- the
        store was rebuilt, lost, or written by a build that restarted numbering
        at 1. Planning it would silently overwrite that row.

        A REDRAW is excluded on purpose: it is pending again but it HAS been
        written, so its row is its own and replacing it is the point. Telling
        those two apart is why ever_written exists.
        """
        in_layer = set(self.output_group_nos())
        if not in_layer:
            return 0
        used = set(in_layer)
        for g in groups:
            try:
                used.add(int(g.get("group_no") or 0))
            except (TypeError, ValueError):
                pass
        nxt = (max(used) + 1) if used else 1
        changed = 0
        for g in pending:
            try:
                no = int(g.get("group_no") or 0)
            except (TypeError, ValueError):
                no = 0
            if no in in_layer and not g.get(u"ever_written"):
                g["group_no"] = nxt
                nxt += 1
                changed += 1
        return changed

    # -- edits ------------------------------------------------------------
    @staticmethod
    def _same(g, start, end, trailer_phi):
        for k in (0, 1):
            if abs(float(g["start"][k]) - float(start[k])) > GROUP_MATCH_M:
                return False
            if abs(float(g["end"][k]) - float(end[k])) > GROUP_MATCH_M:
                return False
        if abs(float(g["start"][2]) - float(start[2])) > GROUP_MATCH_RAD:
            return False
        if abs(float(g["end"][2]) - float(end[2])) > GROUP_MATCH_RAD:
            return False
        tp = g.get("trailer_phi")
        if (tp is None) != (trailer_phi is None):
            return False
        if tp is not None and abs(float(tp) - float(trailer_phi)) > GROUP_MATCH_RAD:
            return False
        return True

    def add_group(self, start, end, trailer_phi=None):
        """Add the drawn group, or REPLACE the one it redraws.

        Returns (group_no, total, replaced). Replacing in place is what lets a
        redraw fix a line instead of forking it: the group keeps its number, so
        the output row it owns is overwritten rather than duplicated, and it goes
        back to unwritten so the next Run picks it up again.
        """
        groups = self.load()
        for g in groups:
            if self._same(g, start, end, trailer_phi):
                g["start"] = [float(start[0]), float(start[1]), float(start[2])]
                g["end"] = [float(end[0]), float(end[1]), float(end[2])]
                g["trailer_phi"] = (None if trailer_phi is None
                                    else float(trailer_phi))
                g["written"] = False
                # ever_written is NOT cleared -- see the module docstring.
                g["ever_written"] = bool(g.get("ever_written"))
                self.save(groups)
                return g["group_no"], len(groups), True

        groups.append({
            "group_no": self.next_group_no(),
            "start": [float(start[0]), float(start[1]), float(start[2])],
            "end": [float(end[0]), float(end[1]), float(end[2])],
            "trailer_phi": (None if trailer_phi is None else float(trailer_phi)),
            "written": False,
            "ever_written": False,
        })
        self.save(groups)
        return groups[-1]["group_no"], len(groups), False

    def pending(self):
        """The groups a Run would plan: the ones not written yet."""
        return [g for g in self.load() if not g.get("written")]

    def mark_written(self, pending, records):
        """Stamp the written flag on the pending groups that produced a path.

        ``pending`` MUST be the very dicts the caller loaded and will save --
        stamping a copy leaves the store saying "not written", so the next Run
        plans it again and the output gets a duplicate row.
        """
        n = 0
        for rec in (records or []):
            if rec.get("code") != 0:
                continue
            try:
                g = pending[int(rec["qid"])]
            except (IndexError, KeyError, TypeError, ValueError):
                continue
            g["written"] = True
            g["ever_written"] = True
            n += 1
        return n

    def clear_pending(self):
        """Forget the groups that have not been generated yet; written groups
        STAY. They are the ledger a redraw is matched against, and discarding
        them is what would let the same line be added a second time."""
        keep = [g for g in self.load() if g.get("written")]
        self.save(keep)
        return len(keep)

    def delete(self, numbers):
        """Remove these groups from the store.

        Returns (groups_removed, numbers_to_delete_from_layer). The caller deletes
        the rows (and the sweep rows) with qgisio.write.delete_rows_by_group, so
        the layer and the store keep saying the same thing.
        """
        doomed = set()
        for n in (numbers or []):
            try:
                doomed.add(int(n))
            except (TypeError, ValueError):
                pass
        if not doomed:
            return 0, []
        keep, removed = [], 0
        for g in self.load():
            try:
                no = int(g.get("group_no") or 0)
            except (TypeError, ValueError):
                no = 0
            if no in doomed:
                removed += 1
            else:
                keep.append(g)
        if removed:
            self.save(keep)
        return removed, sorted(doomed)

    def purge(self, only_generated):
        """Every group at once. With only_generated the drawn-but-never-generated
        groups are kept -- they own no row, so discarding them throws away work
        that is still on screen."""
        doomed = []
        for g in self.load():
            if only_generated and not g.get("written"):
                continue
            try:
                doomed.append(int(g.get("group_no") or 0))
            except (TypeError, ValueError):
                pass
        return self.delete(doomed)

    # -- reporting --------------------------------------------------------
    def summary(self):
        """``1 (generated), 2 (drawn, not generated)`` -- for confirmations."""
        groups = self.load()
        if not groups:
            return u""
        parts = []
        for g in sorted(groups, key=lambda x: int(x.get("group_no") or 0)):
            try:
                no = int(g.get("group_no") or 0)
            except (TypeError, ValueError):
                no = 0
            parts.append(u"%d%s" % (no, u" (已生成)" if g.get("written")
                                    else u" (已画未生成)"))
        return u", ".join(parts)

    def rows(self):
        """One dict per group, for the dock's table model."""
        out = []
        for g in sorted(self.load(), key=lambda x: int(x.get("group_no") or 0)):
            out.append({
                "group_no": int(g.get("group_no") or 0),
                "bay": g.get(K.BAY_TAG) or u"",
                "start": tuple(g.get("start") or (0.0, 0.0, 0.0)),
                "end": tuple(g.get("end") or (0.0, 0.0, 0.0)),
                "trailer_phi": g.get("trailer_phi"),
                "written": bool(g.get("written")),
                "ever_written": bool(g.get("ever_written")),
                "src_map": g.get(K.SRC_MAP) or u"",
            })
        return out


# ---------------------------------------------------------------------------
# Bay Planner -> ledger merge
# ---------------------------------------------------------------------------
def merge_bay_groups(path, project_path, groups, sources=None, group_key=None,
                     family=None, extra_fields=None):
    """Merge derived groups into this project's ledger. Returns (added, mine, kept).

    ``family`` isolates one generator's derived rows from another's.  Existing
    rows with no family belong to the original bay planner; MW rows carry
    ``family=mawan``.  A merge only replaces rows of its own family, so the two
    toolbars can share one Forward Planner queue safely.  ``extra_fields`` is a
    whitelist of per-group metadata (MW provenance/retry fields) to carry into
    the ledger row; the planner ignores them.

    Two promises, and both matter more than the writing:

      * HAND-DRAWN GROUPS ARE NEVER TOUCHED. Only rows carrying our own stamp are
        dropped and rewritten; everything else is carried over untouched, so
        re-deriving is safe to do at any moment.
      * NUMBERS ARE STABLE ACROSS REGENERATION. A group that keeps its key keeps
        its group_no, so a plan the operator is already looking at does not move
        to a different number underneath them.

    Every row is stamped with ``src_map`` (the hash of this project, the same key
    the filename uses). The Forward Planner refuses a row whose stamp is not the
    project it has open: coordinates alone cannot tell one yard's pose from
    another's, but the stamp can.

    ``written`` is deliberately NOT carried over: the group must still be planned
    again with whatever settings changed, and replacing its own row is the point.
    ``ever_written`` IS carried over, because losing it makes the planner treat a
    seeded row as brand new and write a SECOND copy of the same manoeuvre.
    """
    group_key = group_key or _bay.group_key
    target_family = family or K.BAY_FAMILY
    extra_fields = tuple(extra_fields or ())
    map_hash = project_hash(project_path)
    map_path = normcase_abspath(project_path)

    try:
        with open(path, "rb") as fh:
            data = json.loads(fh.read().decode("utf-8"))
    except Exception:
        data = {}
    old = data.get("groups") if isinstance(data, dict) else None
    old = old if isinstance(old, list) else []

    def _family(row):
        # A row without the bay stamp is hand-drawn.  It has no family and must
        # survive both generators.  A stamped row without a family field is an
        # old bay-planner row.  Only the matching family may replace it.
        if K.BAY_TAG not in row:
            return u"hand"
        return K.text(row.get(K.FAMILY_FIELD)) or K.BAY_FAMILY

    kept = [g for g in old if not isinstance(g, dict)
            or _family(g) != target_family]
    mine = [g for g in old if isinstance(g, dict)
            and _family(g) == target_family]
    old_no = dict((g.get(K.BAY_TAG), g.get("group_no")) for g in mine)
    old_by_key = dict((g.get(K.BAY_TAG), g) for g in mine)

    taken = set()
    for g in kept:
        try:
            taken.add(int(g.get("group_no") or 0))
        except Exception:
            pass
    nxt = max(taken | set([0])) + 1

    added = []
    for g in groups:
        key = group_key(g)
        try:
            no = int(old_no.get(key))
        except (TypeError, ValueError):
            no = None
        if no is None or no in taken:
            while nxt in taken:
                nxt += 1
            no = nxt
        taken.add(no)
        _old = old_by_key.get(key) or {}
        row = {
            "group_no": no,
            "start": [float(g["start"][0]), float(g["start"][1]),
                      float(g["start"][2])],
            "end": [float(g["end"][0]), float(g["end"][1]),
                    float(g["end"][2])],
            # None means "trailer aligned with the tractor", which is the Forward
            # Planner's state for a two-line draw. These manoeuvres begin on a
            # straight lane, so aligned is the honest initial state.
            "trailer_phi": None,
            "ever_written": bool(_old.get("ever_written")),
            K.BAY_TAG: key,
            K.SRC_MAP: map_hash,
            "src_map_path": map_path,
        }
        if target_family != K.BAY_FAMILY:
            row[K.FAMILY_FIELD] = target_family
        for name in extra_fields:
            if name in g and name not in row:
                row[name] = g[name]
        for role in (u"lanes", u"bays", u"links"):
            try:
                value = (sources or {}).get(role) or u""
            except Exception:
                value = u""
            if value:
                row[u"src_" + role] = K.text(value)
        added.append(row)

    root = os.path.dirname(path)
    if root and not os.path.isdir(root):
        os.makedirs(root)
    with open(path, "wb") as fh:
        fh.write(json.dumps({"schema": K.SCHEMA_VERSION,
                             "job": job_key(project_path),
                             "groups": kept + added},
                            ensure_ascii=False, indent=1).encode("utf-8"))
    return added, mine, kept
