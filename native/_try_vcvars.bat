@echo off
call "C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat"
echo errorlevel after vcvars: %ERRORLEVEL%
echo CL at: %VCToolsInstallDir%bin\Hostx64\x64\cl.exe
if exist "%VCToolsInstallDir%bin\Hostx64\x64\cl.exe" (echo CL EXISTS) else (echo CL MISSING)
echo WindowsSdkDir=%WindowsSdkDir%
where cl
