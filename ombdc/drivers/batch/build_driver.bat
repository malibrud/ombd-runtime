@echo off
rem ---------------------------------------------------------------------------
rem  build_driver.bat -- build the batch driver, ombd_run.exe (Unreal.md U22).
rem  No CMake: cl, called directly.
rem
rem      build_driver.bat
rem          drivers\batch\ombd_run.cpp -^> build\ombd_run.exe
rem
rem  It uses only adapter\ombd_adapter.h, so it needs no engine's headers or
rem  flags: one build runs every model DLL that build_model.bat makes.
rem
rem  ASCII + CRLF only: cmd mis-splits an LF-only batch file.
rem ---------------------------------------------------------------------------
setlocal
cd /d "%~dp0..\.."

call backends\chrono\find_cl.bat
if errorlevel 1 exit /b 1
if not exist build mkdir build

echo === ombd_run ===
cl /nologo /std:c++17 /O2 /MD /W4 /WX /D_CRT_SECURE_NO_WARNINGS /Fobuild\ombd_run.obj /Fe"build\ombd_run.exe" drivers\batch\ombd_run.cpp
if errorlevel 1 (
    echo build_driver: ombd_run FAILED
    exit /b 1
)
echo build_driver: build\ombd_run.exe
endlocal
