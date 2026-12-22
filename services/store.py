# -*- coding: utf-8 -*-
"""store -- where a project's settings, group queue and logs live on disk.

Everything is per PROJECT, keyed by the path hash the ArcMap build used, so a
second port opens with its own settings and its own queue. The files sit in the
QGIS profile (``<profile>/port_planner/``) rather than beside the .qgz, because a
project folder is shared and copied around and a stale sidecar is exactly how one
yard's obstacle layer gets used for another's.

Settings are ALSO written into the .qgz itself (QgsProject entries), which is the
primary copy: move the project to another machine and its job paths travel with
it. The JSON sidecar is the mirror that tools and tests read.
"""
from __future__ import print_function

import os

from qgis.core import QgsApplication, QgsProject

from ..core import config as CFG
from ..core import ledger as LEDGER
from ..core import convention as K
from ..qgisio import read as READ
from ..qgisio import write as WRITE

ENTRY_GROUP = CFG.ENTRY_GROUP


def data_dir():
    """``<profile>/port_planner``, created on demand.

    ``PORT_PLANNER_DATA_DIR`` overrides the location. Tests use it to stay out of
    the real profile, and a portable install can point it at the plugin folder.
    """
    override = os.environ.get("PORT_PLANNER_DATA_DIR")
    if override:
        path = override
    else:
        base = u""
        try:
            base = QgsApplication.qgisSettingsDirPath()
        except Exception:
            pass
        if not base:
            base = os.path.join(os.path.expanduser("~"), u".qgis_port_planner")
        path = os.path.join(base, u"port_planner")
    for sub in (u"", u"ledgers", u"logs"):
        target = os.path.join(path, sub) if sub else path
        if not os.path.isdir(target):
            try:
                os.makedirs(target)
            except Exception:
                pass
    return path


def project_path():
    return u"%s" % (QgsProject.instance().fileName() or u"",)


def config_path(project=None):
    return CFG.sidecar_path(data_dir(), project if project is not None
                            else project_path())


class _ProjectStore(object):
    """QgsProject-backed store: settings travel with the .qgz.

    Falls back to the JSON sidecar for keys the project has never seen, so a
    project that was set up by an older build (or by a script) still reads its
    paths.
    """

    def __init__(self, project=None):
        self._project = project or QgsProject.instance()
        self._mirror = CFG.DictStore.load(
            config_path(project_path() if project is None else u""))

    def get(self, key, default=None):
        try:
            value, ok = self._project.readEntry(ENTRY_GROUP, key, None)
        except TypeError:
            value, ok = None, False
        except Exception:
            value, ok = None, False
        if ok and value not in (None, u""):
            return value
        if ok and value == u"":
            return value
        mirrored = self._mirror.get(key)
        return mirrored if mirrored is not None else default

    def set(self, key, value):
        try:
            self._project.writeEntry(ENTRY_GROUP, key, value)
        except Exception:
            pass
        self._mirror.set(key, value)

    def keys(self):
        keys = set(self._mirror.keys())
        try:
            for key in self._project.subkeyList(ENTRY_GROUP):
                keys.add(u"%s" % (key,))
        except Exception:
            pass
        return sorted(keys)

    def flush(self):
        """Write the JSON mirror next to the ledger."""
        try:
            self._mirror.save(config_path(project_path()))
        except Exception:
            pass


def reset_settings():
    """Remove this plugin's settings from the open project.

    WHY THIS IS NEEDED. Settings live in the .qgz (QgsProject entries) so they
    travel with the project -- but ``QgsProject.setFileName()`` does NOT clear
    entries, and neither does opening a project through some paths. The result is
    that a project inherits the previous one's `fe` path: the operator switches
    yards and the planner keeps reading the old obstacle layer, which is the same
    class of bug as the ArcMap shared-config one.

    Called when the project changes (and by the tests, which share one
    QgsProject for the whole run).
    """
    project = QgsProject.instance()
    try:
        for key in list(project.subkeyList(ENTRY_GROUP)):
            project.removeEntry(ENTRY_GROUP, u"%s" % (key,))
    except Exception:
        for key in CFG.DEFAULT_CONFIG:
            try:
                project.removeEntry(ENTRY_GROUP, key)
            except Exception:
                pass
    try:
        path = config_path()
        if os.path.exists(path):
            os.remove(path)
    except Exception:
        pass


def config(flush_store=None):
    """The Config for the open project (read-only until a set() happens)."""
    store = flush_store or _ProjectStore()
    return CFG.Config(store)


def save_config(cfg, store=None):
    """Persist the machine settings the operator changed."""
    if store is None:
        store = _ProjectStore()
    for key in CFG.DEFAULT_CONFIG:
        try:
            value = cfg.get(key)
        except Exception:
            continue
        store.set(key, value)
    if hasattr(store, "flush"):
        store.flush()


# ---------------------------------------------------------------------------
# Output layer naming and GROUP_NO census
# ---------------------------------------------------------------------------
def default_output_path(project=None):
    """``<project dir>/forward_paths.gpkg``."""
    return CFG.default_output_path(project if project is not None
                                   else project_path())


def output_layer_name(path):
    """The layer name inside the output container (GPKG) or the .shp stem."""
    return os.path.splitext(os.path.basename(u"%s" % (path,)))[0]


def output_layer(cfg):
    """The configured output layer, opened and valid, or None."""
    path = u"%s" % (cfg.get("out") or u"")
    if not path or not os.path.exists(path):
        return None
    layer = WRITE.open_layer(path, output_layer_name(path),
                             os.path.basename(path))
    return layer


def output_group_nos(cfg):
    """GROUP_NO values already written to the output layer.

    The store is the normal source of truth for numbering, but it is one file the
    operator can delete -- and if it goes, numbering restarts at 1 and the very
    next Run REPLACES an unrelated row, because the writer keys on GROUP_NO. The
    layer is the durable record, so it gets a veto.
    """
    layer = output_layer(cfg)
    if layer is None:
        return []
    try:
        return READ.read_int_field(layer, u"GROUP_NO")
    except Exception:
        return []


# ---------------------------------------------------------------------------
# Ledger
# ---------------------------------------------------------------------------
def ledger(cfg=None, project=None):
    """The group queue for this project, wired to the output layer's census."""
    cfg = cfg or config()
    project = project if project is not None else project_path()
    path = LEDGER.store_path(os.path.join(data_dir(), u"ledgers", u"groups.json"),
                             project)
    return LEDGER.Ledger(path, project_path=project,
                         output_nos=lambda: output_group_nos(cfg))


def errors_log():
    return os.path.join(data_dir(), u"logs", u"port_planner_errors.log")


def log_error(where, text):
    """Append to the error log. MUST NEVER RAISE -- it runs inside except blocks."""
    try:
        import io
        with io.open(errors_log(), "a", encoding="utf-8") as fh:
            fh.write(u"[%s] %s\n" % (where, u"%s" % (text,)))
    except Exception:
        pass


def sibling_path(out_path, suffix):
    return LEDGER.sibling_path(out_path, suffix)
