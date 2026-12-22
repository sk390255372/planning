# -*- coding: utf-8 -*-
"""One QGIS application for the whole test run.

WHY GUI-ENABLED, IN A HEADLESS RUN
----------------------------------
``QgsApplication([], False)`` is the usual headless idiom, but the second argument
is "GUI enabled": with False, constructing ANY QWidget aborts the process with
"Must construct a QApplication before a QWidget". The shell test builds a real
QToolBar, and the run is offscreen anyway (QT_QPA_PLATFORM=offscreen is set by
run_tests.bat), so the application has to be GUI-enabled.

The application is a singleton, so whichever test module runs first would decide
this for the whole run -- which is exactly how a passing suite turns into an
aborted process when a new module happens to sort earlier. Hence one helper.
"""
import os

_app = None


def ensure_app():
    global _app
    from qgis.core import QgsApplication
    if QgsApplication.instance() is not None:
        _app = QgsApplication.instance()
        return _app
    QgsApplication.setPrefixPath(os.environ.get("QGIS_PREFIX_PATH", u""), True)
    _app = QgsApplication([], True)
    _app.initQgis()
    return _app
