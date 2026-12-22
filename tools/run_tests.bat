@echo off
setlocal enabledelayedexpansion
rem ==========================================================================
rem  run_tests.bat -- run the plugin's test suite under the QGIS Python.
rem
rem  WHY A .bat: qgis.core on Windows calls os.add_dll_directory() for every
rem  entry of PATH. Git Bash exports a POSIX PATH (/c/Program Files/...), which
rem  makes that call fail with WinError 87 before a single test runs. So the
rem  environment has to be Windows-shaped, and that means starting from cmd.
rem
rem  Usage (from anywhere):
rem     tools\run_tests.bat                 all tests
rem     tools\run_tests.bat --only test_abi --verbose
rem
rem  The core/ tests do not need QGIS at all; run them with any Python 3:
rem     python tools\run_tests.py --only test_core
rem ==========================================================================
cd /d "%~dp0"

rem ---- locate QGIS (LTR first, then any QGIS 3.x install) -----------------
set "QGIS="
for %%D in ("%ProgramFiles%\QGIS 3.44.15" "%ProgramFiles%\QGIS 3.40.0" "%ProgramFiles%\QGIS 3.34.0") do (
    if exist "%%~D\apps\Python312\python.exe" if not defined QGIS set "QGIS=%%~D"
)
if not defined QGIS (
    for /d %%D in ("%ProgramFiles%\QGIS*") do (
        if exist "%%D\apps\Python312\python.exe" if not defined QGIS set "QGIS=%%D"
    )
)
if not defined QGIS (
    echo ERROR: no QGIS with apps\Python312 found under "%ProgramFiles%".
    echo        Set QGIS_ROOT to the install folder and re-run.
    exit /b 1
)
if defined QGIS_ROOT set "QGIS=%QGIS_ROOT%"

echo Using QGIS: %QGIS%
rem A CLEAN PATH on purpose -- this is what OSGeo4W's own o4w_env.bat does
rem ("start with clean path"). qgis/__init__.py calls add_dll_directory() for
rem every PATH entry, and an inherited entry it dislikes (the shell's '.', a
rem stale drive, a POSIX-looking path) aborts the import with WinError 87 before
rem any test runs.
set "PATH=%QGIS%\apps\qt5\bin;%QGIS%\apps\qgis-ltr\bin;%QGIS%\bin;%SystemRoot%\system32;%SystemRoot%;%SystemRoot%\System32\Wbem"
set "PYTHONPATH=%QGIS%\apps\qgis-ltr\python;%QGIS%\apps\qgis-ltr\python\plugins"
set "QGIS_PREFIX_PATH=%QGIS%\apps\qgis-ltr"
set "QT_PLUGIN_PATH=%QGIS%\apps\Qt5\plugins"
set "GDAL_DATA=%QGIS%\apps\gdal\share\gdal"
set "PROJ_DATA=%QGIS%\share\proj"
set "PYTHONUTF8=1"
set "QT_QPA_PLATFORM=offscreen"
set "PLUGIN_WORKSPACE=%CD%\..\.."
rem Stop Qt from spraying a font warning per widget in tests.
set "QT_LOGGING_RULES=qt.qpa.*=false"

"%QGIS%\apps\Python312\python.exe" "%~dp0run_tests.py" %*
set "RC=%ERRORLEVEL%"
endlocal & exit /b %RC%
