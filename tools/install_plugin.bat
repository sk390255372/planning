@echo off
setlocal enabledelayedexpansion
rem ==========================================================================
rem  install_plugin.bat -- copy the plugin into the QGIS profile and verify it.
rem
rem  A QGIS plugin is a FOLDER in the profile's python\plugins directory whose
rem  name is the package name (port_planner). Copying (rather than symlinking)
rem  keeps it simple on Windows, where a directory junction needs either admin or
rem  developer mode.
rem
rem  The folder is NOT deleted first. rmdir /s hangs on a DLL that a running QGIS
rem  has loaded, and "copy over" achieves the same thing. If the DLL cannot be
rem  replaced this script says so and exits 2: a silent half-install is worse than
rem  a loud failure, because QGIS then keeps running the old core and every later
rem  measurement is a lie.
rem
rem  Usage: install_plugin.bat [profile]
rem     profile defaults to "default"
rem ==========================================================================
cd /d "%~dp0.."

set "PROFILE=%~1"
if "%PROFILE%"=="" set "PROFILE=default"

set "PLUGINS=%APPDATA%\QGIS\QGIS3\profiles\%PROFILE%\python\plugins"
if not exist "%PLUGINS%" mkdir "%PLUGINS%"

set "SRC=%~dp0.."
for %%I in ("%SRC%") do set "SRC=%%~fI"
set "DST=%PLUGINS%\port_planner"

echo Source : %SRC%
echo Target : %DST%

if not exist "%SRC%\metadata.txt" (
    echo ERROR: %SRC%\metadata.txt not found -- wrong folder?
    exit /b 1
)

if not exist "%DST%" mkdir "%DST%"

rem /R:1 /W:1 so a file held open by a running QGIS fails in a second instead of
rem retrying for minutes -- robocopy's default is a million retries, which looks
rem exactly like a hung installer.
robocopy "%SRC%" "%DST%" /E /NFL /NDL /NJH /NJS /NP /R:1 /W:1 ^
    /XD "__pycache__" "out" ^
    /XF "*.pyc" "*.obj" "*.lib" "*.exp" >nul
rem robocopy 9 means "some copied, some failed" -- exactly what a DLL held
rem open by a running QGIS looks like. The size check below is the authority,
rem not this exit code.
if errorlevel 8 echo NOTE: robocopy reported %ERRORLEVEL% ^(some files locked^).

rem The DLL is the file QGIS locks. A size check is NOT enough: this build's size did
rem not change between two versions, so a locked DLL passed the check and the operator
rem spent a session measuring the OLD core. Compare bytes, and name the process.
if exist "%SRC%\native\planner_bridge_x64.dll" (
    if exist "%DST%\native\planner_bridge_x64.dll" (
        fc /b "%SRC%\native\planner_bridge_x64.dll" "%DST%\native\planner_bridge_x64.dll" >nul 2>&1
        if errorlevel 1 (
            echo.
            echo *** planner_bridge_x64.dll was NOT updated -- byte comparison differs.
            echo *** A running QGIS holds the DLL. Close it COMPLETELY first.
            echo ***   LTR  builds: qgis-ltr-bin.exe
            echo ***   other builds: qgis-bin.exe
            tasklist /FI "IMAGENAME eq qgis-ltr-bin.exe" 2>nul | "%SystemRoot%\System32\findstr.exe" /i "qgis-ltr-bin" >nul && echo ***   still running: qgis-ltr-bin.exe
            tasklist /FI "IMAGENAME eq qgis-bin.exe" 2>nul | "%SystemRoot%\System32\findstr.exe" /i "qgis-bin" >nul && echo ***   still running: qgis-bin.exe
            echo *** Then run this installer again -- otherwise QGIS keeps the OLD core.
            echo.
            exit /b 2
        )
    )
)

echo.
echo Installed. Files:
dir /b "%DST%"

echo.
echo Next: restart QGIS, then Plugins ^> Manage and Install Plugins ^> Installed.
exit /b 0
