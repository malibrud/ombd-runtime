@echo off
rem ---------------------------------------------------------------------------
rem  find_cl.bat -- put cl on PATH: as it is, or by setting up VS's x64 tools
rem  through vswhere. Called, not run, so the caller keeps the environment:
rem
rem      call "%~dp0find_cl.bat" || exit /b 1
rem
rem  ASCII + CRLF only: cmd mis-splits an LF-only batch file.
rem ---------------------------------------------------------------------------
where cl >nul 2>nul
if not errorlevel 1 exit /b 0

set "VSWHERE=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe"
if not exist "%VSWHERE%" (
    echo find_cl: vswhere.exe not found - install Visual Studio with the C++ workload.
    exit /b 1
)
set "VSINSTALL="
for /f "usebackq tokens=*" %%i in (`"%VSWHERE%" -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do set "VSINSTALL=%%i"
if not defined VSINSTALL (
    echo find_cl: Visual Studio C++ tools not found.
    exit /b 1
)
call "%VSINSTALL%\VC\Auxiliary\Build\vcvars64.bat" >nul 2>nul
if errorlevel 1 exit /b 1
exit /b 0
