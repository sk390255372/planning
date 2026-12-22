@echo off
setlocal
rem ==========================================================================
rem  install_msvc.bat -- install the x64 C++ toolset needed by build_x64.bat.
rem
rem  WHY A BUILD-TIME DEPENDENCY
rem  The planner core is C++ and the QGIS Python is 64-bit. The DLL shipped with the
rem  ArcMap add-in is 32-bit (PE32 i386) and simply cannot be loaded by it, so the
rem  only way to run the planner is to rebuild it for x86-64.
rem
rem  WHAT IT INSTALLS
rem  Visual Studio Build Tools + the VC tools workload. That is the same compiler
rem  family the ArcMap build used, which keeps the arithmetic as close to the
rem  original as a change of bit width allows.
rem
rem  This script is idempotent: if a toolset is already present it says so and
rem  exits without touching anything.
rem ==========================================================================
set "VSWHERE=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe"

if exist "%VSWHERE%" (
    for /f "usebackq tokens=*" %%i in (`"%VSWHERE%" -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do (
        if exist "%%i\VC\Auxiliary\Build\vcvars64.bat" (
            echo Already installed: %%i
            exit /b 0
        )
    )
)

where winget >nul 2>&1
if errorlevel 1 (
    echo ERROR: winget is not available. Install "App Installer" from the Store,
    echo        or run the VS Build Tools bootstrapper by hand.
    exit /b 1
)

echo Installing Visual Studio 2022 Build Tools ^(x64 C++ workload^) ...
echo A UAC prompt will appear; approve it. The download is ~1-3 GB.
echo.

rem --quiet + --wait: no UI, and winget waits for the installer to finish.
rem --includeRecommended brings the Windows SDK, which the CRT needs.
winget install --id Microsoft.VisualStudio.2022.BuildTools -e ^
    --accept-package-agreements --accept-source-agreements ^
    --override "--quiet --wait --norestart --add Microsoft.VisualStudio.Workload.VCTools --includeRecommended"

echo.
echo winget exit code: %ERRORLEVEL%

if exist "%VSWHERE%" (
    echo Detected:
    "%VSWHERE%" -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
) else (
    echo vswhere still missing -- the install did not complete.
)
endlocal
