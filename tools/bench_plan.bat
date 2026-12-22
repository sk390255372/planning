@echo off
setlocal enabledelayedexpansion
rem ==========================================================================
rem  bench_plan.bat -- run tools\bench_plan.py under the QGIS Python.
rem
rem  Same environment ritual as run_tests.bat: qgis.core calls
rem  os.add_dll_directory() for every PATH entry, so PATH has to be Windows-shaped
rem  and clean. A Git Bash PATH makes it fail with WinError 87 before anything runs.
rem ==========================================================================
cd /d "%~dp0"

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
    exit /b 1
)

set "PATH=%QGIS%\apps\qt5\bin;%QGIS%\apps\qgis-ltr\bin;%QGIS%\bin;%SystemRoot%\system32;%SystemRoot%;%SystemRoot%\System32\Wbem"
set "PYTHONPATH=%QGIS%\apps\qgis-ltr\python;%QGIS%\apps\qgis-ltr\python\plugins"
set "QGIS_PREFIX_PATH=%QGIS%\apps\qgis-ltr"
set "QT_PLUGIN_PATH=%QGIS%\apps\Qt5\plugins"
set "GDAL_DATA=%QGIS%\apps\gdal\share\gdal"
set "PROJ_DATA=%QGIS%\share\proj"
set "PYTHONUTF8=1"
set "QT_QPA_PLATFORM=offscreen"

"%QGIS%\apps\Python312\python.exe" "%~dp0bench_plan.py" %*
set "RC=%ERRORLEVEL%"
endlocal & exit /b %RC%
