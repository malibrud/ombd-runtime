@echo off
rem ---------------------------------------------------------------------------
rem  build_model.bat -- build a model's generated Chrono file into a program
rem  (Unreal.md U20). No CMake: cl, called directly.
rem
rem      build_model.bat build\chrono\pendulum_chrono.cpp
rem          -^> build\chrono\pendulum_chrono.exe, with Chrono's DLLs beside it
rem
rem  The generated file is compiled with runtime\ombd_chrono.cpp and
rem  runtime\runner.cpp. The flags match the installer's ChronoTargets.cmake,
rem  as cmake\ChronoImport.cmake does for chrono_rt_bench; keep the two in step.
rem  /arch:AVX2 is the one that matters: it changes Eigen's alignment, and
rem  Eigen types cross the DLL boundary.
rem
rem  CHRONO_ROOT  the Chrono install (default C:\dev\chrono); Release libraries only
rem  EIGEN3_DIR   the Eigen it was built with (default C:\dev\eigen-5.0.0)
rem
rem  ASCII + CRLF only: cmd mis-splits an LF-only batch file.
rem ---------------------------------------------------------------------------
setlocal
if "%~1"=="" (
    echo usage: build_model.bat model_chrono.cpp
    exit /b 2
)
if not exist "%~1" (
    echo build_model: %~1 not found
    exit /b 1
)

set "RUNTIME=%~dp0runtime"
if not defined CHRONO_ROOT set "CHRONO_ROOT=C:\dev\chrono"
if not defined EIGEN3_DIR  set "EIGEN3_DIR=C:\dev\eigen-5.0.0"
if not exist "%CHRONO_ROOT%\include\chrono\physics\ChSystem.h" (
    echo build_model: CHRONO_ROOT=%CHRONO_ROOT% does not look like a Chrono install
    exit /b 1
)
if not exist "%EIGEN3_DIR%\Eigen\Core" (
    echo build_model: EIGEN3_DIR=%EIGEN3_DIR% has no Eigen\Core
    exit /b 1
)

call "%~dp0find_cl.bat"
if errorlevel 1 exit /b 1

set "OUTDIR=%~dp1"
set "EXE=%~dpn1.exe"
set "OBJDIR=%~dpn1_obj"
if not exist "%OBJDIR%" mkdir "%OBJDIR%"

rem  From ChronoTargets.cmake (Chrono::core): defines, options and warnings.
set CHRONO_DEFINES=/D_CRT_SECURE_NO_DEPRECATE /D_SCL_SECURE_NO_DEPRECATE /DNOMINMAX /DCH_IGNORE_DEPRECATED
set CHRONO_OPTIONS=/arch:AVX2 /Zc:__cplusplus /EHsc /bigobj /wd4100 /wd4127 /wd4201 /wd4244 /wd4250 /wd4251 /wd4275 /wd4324 /wd4505 /wd5038
set CHRONO_INCLUDES=/I"%CHRONO_ROOT%\include" /I"%CHRONO_ROOT%\include\chrono" /I"%CHRONO_ROOT%\include\chrono\collision\bullet" /I"%CHRONO_ROOT%\include\chrono_thirdparty\HACDv2" /I"%CHRONO_ROOT%\include\chrono_thirdparty\yaml-cpp\include" /I"%EIGEN3_DIR%"

rem  The DLLs are Release builds, so this is always /MD /O2.
set FLAGS=/nologo /std:c++17 /O2 /MD /DNDEBUG /W3 /MP %CHRONO_DEFINES% %CHRONO_OPTIONS% %CHRONO_INCLUDES% /I"%RUNTIME%"

echo === %~nx1 ===
cl %FLAGS% /Fo"%OBJDIR%\\" /Fe"%EXE%" "%~f1" "%RUNTIME%\ombd_chrono.cpp" "%RUNTIME%\runner.cpp" /link "%CHRONO_ROOT%\lib\Chrono_core.lib"
if errorlevel 1 (
    echo build_model: %~nx1 FAILED
    exit /b 1
)

rem  Chrono_core.dll and what it loads from Chrono's bin (checked with dumpbin /dependents).
for %%d in (Chrono_core.dll yaml-cpp.dll) do (
    copy /y "%CHRONO_ROOT%\bin\%%d" "%OUTDIR%" >nul
    if errorlevel 1 (
        echo build_model: can't copy %%d
        exit /b 1
    )
)

echo build_model: %EXE%
endlocal
