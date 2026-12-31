@echo off
rem ---------------------------------------------------------------------------
rem  build_model.bat -- build a model's generated Chrono files (Unreal.md U20,
rem  U22). No CMake: cl, called directly.
rem
rem      build_model.bat build\chrono\pendulum
rem          build\chrono\pendulum_chrono.cpp + pendulum_ombd.cpp
rem          -^> build\chrono\pendulum.dll, which any driver loads through
rem             ombd_adapter.h (build_driver.bat builds ombd_run.exe)
rem
rem      build_model.bat build\chrono\pendulum static
rem          -^> build\chrono\pendulum_run.exe, the batch driver with the
rem             model linked in under OMBD_FUNCTION_PREFIX=pendulum_
rem
rem      build_model.bat build\chrono\pendulum host my_host.cpp
rem          -^> build\chrono\pendulum_host.exe, a host of your own over the
rem             engine layer alone, without the adapter
rem
rem  Either way Chrono's DLLs are copied beside the output. The flags match
rem  the installer's ChronoTargets.cmake, as cmake\ChronoImport.cmake does
rem  for chrono_rt_bench; keep the two in step. /arch:AVX2 is the one that
rem  matters: it changes Eigen's alignment, and Eigen types cross the DLL
rem  boundary.
rem
rem  A model with one of Chrono::Vehicle's tires (U38) links Chrono_vehicle too.
rem
rem  CHRONO_ROOT  the Chrono install (default C:\dev\chrono); Release libraries only
rem  EIGEN3_DIR   the Eigen it was built with (default C:\dev\eigen-5.0.0)
rem
rem  ASCII + CRLF only: cmd mis-splits an LF-only batch file.
rem ---------------------------------------------------------------------------
setlocal
if "%~1"=="" (
    echo usage: build_model.bat dir\model [static ^| host file.cpp]
    exit /b 2
)
set "BASE=%~f1"
set "NAME=%~n1"
set "OUTDIR=%~dp1"
if not exist "%BASE%_chrono.cpp" (
    echo build_model: %BASE%_chrono.cpp not found
    exit /b 1
)
if not exist "%BASE%_ombd.cpp" (
    echo build_model: %BASE%_ombd.cpp not found - write it with ombdc --backend chrono --adapter
    exit /b 1
)

set "ADAPTER=%~dp0..\..\adapter"
set "DRIVER=%~dp0..\..\drivers\batch\ombd_run.cpp"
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

rem  From ChronoTargets.cmake (Chrono::core): defines, options and warnings.
set CHRONO_DEFINES=/D_CRT_SECURE_NO_DEPRECATE /D_SCL_SECURE_NO_DEPRECATE /DNOMINMAX /DCH_IGNORE_DEPRECATED
set CHRONO_OPTIONS=/arch:AVX2 /Zc:__cplusplus /EHsc /bigobj /wd4100 /wd4127 /wd4201 /wd4244 /wd4250 /wd4251 /wd4275 /wd4324 /wd4505 /wd5038
set CHRONO_INCLUDES=/I"%CHRONO_ROOT%\include" /I"%CHRONO_ROOT%\include\chrono" /I"%CHRONO_ROOT%\include\chrono\collision\bullet" /I"%CHRONO_ROOT%\include\chrono_thirdparty\HACDv2" /I"%CHRONO_ROOT%\include\chrono_thirdparty\yaml-cpp\include" /I"%EIGEN3_DIR%"

rem  The DLLs are Release builds, so this is always /MD /O2.
set FLAGS=/nologo /std:c++17 /O2 /MD /DNDEBUG /W3 /MP %CHRONO_DEFINES% %CHRONO_OPTIONS% %CHRONO_INCLUDES% /I"%ADAPTER%"

if /i "%~2"=="static" (
    set "OBJDIR=%BASE%_run_obj"
    set "TARGET=%BASE%_run.exe"
    set MODE=/DOMBD_STATIC /DOMBD_FUNCTION_PREFIX=%NAME%_ /Fe"%BASE%_run.exe"
    set SOURCES="%BASE%_chrono.cpp" "%BASE%_ombd.cpp" "%DRIVER%"
) else if /i "%~2"=="host" (
    set "OBJDIR=%BASE%_host_obj"
    set "TARGET=%BASE%_host.exe"
    set MODE=/Fe"%BASE%_host.exe" /I"%OUTDIR%."
    set SOURCES="%BASE%_chrono.cpp" "%~3"
) else if "%~2"=="" (
    set "OBJDIR=%BASE%_obj"
    set "TARGET=%BASE%.dll"
    set MODE=/LD /DOMBD_EXPORTS /Fe"%BASE%.dll"
    set SOURCES="%BASE%_chrono.cpp" "%BASE%_ombd.cpp"
) else (
    echo usage: build_model.bat dir\model [static ^| host file.cpp]
    exit /b 2
)
if not exist "%OBJDIR%" mkdir "%OBJDIR%"

rem  Chrono_core.dll and what it loads from Chrono's bin (checked with dumpbin /dependents), and
rem  for a model that includes Chrono::Vehicle, Chrono_vehicle.dll and what that loads.
set LIBS="%CHRONO_ROOT%\lib\Chrono_core.lib"
set DLLS=Chrono_core.dll yaml-cpp.dll
findstr /c:"chrono_vehicle/" "%BASE%_chrono.h" >nul
if not errorlevel 1 (
    set LIBS=%LIBS% "%CHRONO_ROOT%\lib\Chrono_vehicle.lib"
    set DLLS=%DLLS% Chrono_vehicle.dll Chrono_fsi.dll Chrono_fsisph.dll
)

echo === %NAME% %~2 ===
cl %FLAGS% %MODE% /Fo"%OBJDIR%\\" %SOURCES% /link %LIBS%
if errorlevel 1 (
    echo build_model: %NAME% FAILED
    exit /b 1
)

for %%d in (%DLLS%) do (
    copy /y "%CHRONO_ROOT%\bin\%%d" "%OUTDIR%" >nul
    if errorlevel 1 (
        echo build_model: can't copy %%d
        exit /b 1
    )
)

echo build_model: %TARGET%
endlocal
