@echo off
setlocal enabledelayedexpansion
rem ==========================================================================
rem  build_x64.bat -- build planner_bridge_x64.dll for the QGIS plugin.
rem
rem  DIFFERENCE FROM build_dll_batch_guided.bat (the ArcMap build):
rem    * vcvars64.bat, not vcvars32.bat  -> x86-64 code, loadable by the
rem      64-bit QGIS Python 3.12 through ctypes
rem    * sources live in ..\src (a copy of generate_new\guided\src with two
rem      additive patches: a portable FP_BATCH_CALL and the FpAbiLayout probe)
rem    * the DLL is written to ..\ (next to the plugin code), not to a toolbox
rem
rem  FLAGS, and why they are exactly these:
rem    /O2      optimizer, same as the shipped ArcMap build
rem    /EHsc    C++ exceptions (/MT static CRT, same as before)
rem    /MT      static CRT: the DLL is self-contained, nothing to install
rem    /utf-8   sources are ASCII today; the flag keeps a stray comment safe
rem  NOT used, deliberately:
rem    /fp:fast    would change results; the whole parity argument is that the
rem                search arithmetic is untouched
rem    /arch:AVX2  first x64 build stays baseline; only revisit after parity
rem    /openmp     threading is std::thread in planner_batch.cpp already
rem
rem  Usage: build_x64.bat [outdir]      (default: the plugin's native\ folder)
rem ==========================================================================
cd /d "%~dp0"

set "OUTDIR=%~1"
if "%OUTDIR%"=="" set "OUTDIR=%~dp0"
for %%I in ("%OUTDIR%") do set "OUTDIR=%%~fI"
if not exist "%OUTDIR%" mkdir "%OUTDIR%"
if not exist "%~dp0out" mkdir "%~dp0out"

rem ---- locate a VS install that actually has the x64 C++ toolset ----------
set "VSWHERE=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe"
set "VSDIR="

rem Three rounds, because -latest alone is not enough: a Build Tools install that
rem has just finished downloading its payload is on disk and perfectly usable while
rem vswhere still reports the install as incomplete. -latest then returns nothing
rem and the build fails for a reason that has nothing to do with the source.
if exist "!VSWHERE!" (
    for /f "usebackq tokens=*" %%i in (`"!VSWHERE!" -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do (
        if exist "%%i\VC\Auxiliary\Build\vcvars64.bat" set "VSDIR=%%i"
    )
)
if not defined VSDIR if exist "!VSWHERE!" (
    for /f "usebackq tokens=*" %%i in (`"!VSWHERE!" -all -products * -property installationPath`) do (
        if not defined VSDIR if exist "%%i\VC\Auxiliary\Build\vcvars64.bat" set "VSDIR=%%i"
    )
)

rem Last round: the folders Build Tools actually installs into, both bitnesses.
if not defined VSDIR if exist "%ProgramFiles(x86)%\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat" set "VSDIR=%ProgramFiles(x86)%\Microsoft Visual Studio\2022\BuildTools"
if not defined VSDIR if exist "%ProgramFiles%\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat" set "VSDIR=%ProgramFiles%\Microsoft Visual Studio\2022\BuildTools"
if not defined VSDIR if exist "%ProgramFiles(x86)%\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat" set "VSDIR=%ProgramFiles(x86)%\Microsoft Visual Studio\2022\Community"
if not defined VSDIR if exist "%ProgramFiles%\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat" set "VSDIR=%ProgramFiles%\Microsoft Visual Studio\2022\Community"

set "VCVARS=%VSDIR%\VC\Auxiliary\Build\vcvars64.bat"
if not exist "%VCVARS%" (
    echo ERROR: vcvars64.bat not found. Detected VS dir: "%VSDIR%"
    echo.
    echo   Run native\install_msvc.bat once, then this script again.
    echo   If the installer is still running, wait for it to finish.
    exit /b 1
)

echo Using MSVC x64 from: %VSDIR%
call "%VCVARS%" || (echo ERROR: vcvars64.bat failed. & exit /b 1)

rem ---- refuse to link if the current QGIS/python still holds the DLL ------
rem A mapped DLL cannot be overwritten and the failure is a bare LNK1104 that
rem names no cause. Only a warning: nothing is open until the plugin has run.
tasklist /fi "imagename eq qgis-bin.exe" >nul 2>&1 && ("%SystemRoot%\System32\find.exe" /i "qgis-bin.exe" >nul 2>&1)
if not errorlevel 1 (
    echo.
    echo NOTE: qgis-bin.exe is running. If the plugin already loaded the DLL,
    echo       the link will fail with LNK1104. Close QGIS if that happens.
    echo.
)

rem The VC toolset compiles C++ but ships no C runtime headers: math.h and friends
rem come from the Windows SDK. Missing it fails with a bare "C1083: cannot open
rem math.h" deep in a system header, which reads like a broken install.
rem
rem NOTE the goto: a parenthesised if-block cannot contain an echo whose text has
rem parentheses in it -- "ProgramFiles(x86)" closes the block early and cmd then
rem reports a syntax error with no line number. That cost an hour once.
if exist "%WindowsSdkDir%Include" goto :sdk_ok
echo ERROR: the Windows SDK is not installed, so math.h is missing.
echo.
echo   Add it to the same Build Tools install, then run this script again:
echo     "%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\setup.exe" modify --installPath "%VSDIR%" --add Microsoft.VisualStudio.Component.Windows11SDK.22621 --quiet --wait --norestart
exit /b 1
:sdk_ok

cd /d "%~dp0src"
echo Compiling planner_bridge.cpp ...
cl /nologo /c /O2 /EHsc /MT /utf-8 planner_bridge.cpp /Fo:"%~dp0out\planner_bridge.obj" || exit /b 1
echo Compiling planner_batch.cpp ...
cl /nologo /c /O2 /EHsc /MT /utf-8 planner_batch.cpp  /Fo:"%~dp0out\planner_batch.obj"  || exit /b 1

echo Linking planner_bridge_x64.dll ...
link /nologo /DLL /OUT:"%OUTDIR%\planner_bridge_x64.dll" /IMPLIB:"%~dp0out\planner_bridge_x64.lib" "%~dp0out\planner_bridge.obj" "%~dp0out\planner_batch.obj" || exit /b 1

echo.
echo ==== exports ====
dumpbin /exports "%OUTDIR%\planner_bridge_x64.dll" | "%SystemRoot%\System32\find.exe" /i "PlanForward"
"%SystemRoot%\System32\find.exe" /i "FpAbiLayout" "%OUTDIR%\planner_bridge_x64.dll" >nul 2>&1
echo.
echo ==== dependents (should be only KERNEL32/msvcrt-free: /MT) ====
dumpbin /dependents "%OUTDIR%\planner_bridge_x64.dll"

echo.
echo Built: %OUTDIR%\planner_bridge_x64.dll
endlocal
