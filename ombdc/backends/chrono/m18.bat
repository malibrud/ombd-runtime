@echo off
rem ---------------------------------------------------------------------------
rem  m18.bat -- milestone M18 (Unreal.md U38): the basic tire, on Chrono's own tire.
rem
rem      m18.bat        (after ombdc\build.bat)
rem
rem  Six test-only models beside this script:
rem    m18_slip     18 wheels, each through its whole range of slip, against D252 to D261's rules
rem    m18_rest     two wheels parked on 10 deg, and one that coasts
rem    m18_land     two wheels dropped onto a moving road, against a spring and damper, and at half
rem                 the step
rem    m18_plane    level and sloping ground as a map, against the same without one
rem    m18_free     nothing outside acts on it, so its momentum stays zero (m18_host.cpp)
rem    m18_sunk     which must fail
rem  And both vehicles, each on the basic tire and on tire_ombd:
rem    hmmwv_basic  on M12's four drives, at 2 ms and at 1 ms. m12_check's --any checks all that isn't
rem                 about the tire: joints, gears, springs and the momentum's balance
rem    m1037_basic  settled on the flat, as in M14. Its run must agree with the statics under its own
rem                 tires' loads. How far it is from the report is printed, not judged
rem  The step times come last, one run at a time, and are printed, not judged.
rem
rem  The runs share the machine. `more` ends when all of them have, but tells nothing of how. So the
rem  outputs are deleted first, the checks reject one that's missing or short, anything said on
rem  stderr is a failure, and each check must have written PASS.
rem
rem  ASCII + CRLF only: cmd mis-splits an LF-only batch file.
rem ---------------------------------------------------------------------------
setlocal
cd /d "%~dp0..\.."
if "%~1"=="run" goto :run

set "EXAMPLES=..\..\OMBD_Specification\Examples\wheeled"
set "TESTS=backends\chrono"
set "OUT=build\chrono\m18"
set "RIGS=m18_slip m18_rest m18_land m18_plane m18_sunk"
set "VEHICLES=hmmwv_basic hmmwv_ombd m1037_basic m1037_ombd"

if not exist build\ombdc.exe (
    echo m18: build\ombdc.exe not found - run ombdc\build.bat first
    exit /b 1
)
call backends\chrono\find_cl.bat
if errorlevel 1 exit /b 1
for %%M in (%RIGS% m18_free %VEHICLES%) do (
    if not exist "%OUT%\%%M" mkdir "%OUT%\%%M"
    del /q "%OUT%\%%M\*.dll" "%OUT%\%%M\*_host.exe" 2>nul
)
del /q "%OUT%\*.csv" "%OUT%\*.txt" "%OUT%\*.err" 2>nul

echo === ombdc --backend chrono --adapter ===
for %%M in (%RIGS% m18_free) do (
    build\ombdc.exe --backend chrono --adapter -o "%OUT%\%%M" "%TESTS%\%%M.ombd" 2>"%OUT%\%%M.txt"
    if errorlevel 1 goto :refused
)
build\ombdc.exe --backend chrono --adapter -o "%OUT%\hmmwv_basic" "%EXAMPLES%\hmmwv_basic.ombd" "%TESTS%\m18_sim.ombd" 2>"%OUT%\hmmwv_basic.txt"
if errorlevel 1 goto :refused
build\ombdc.exe --backend chrono --adapter -o "%OUT%\hmmwv_ombd" "%EXAMPLES%\hmmwv.ombd" "%TESTS%\m18_sim.ombd" 2>"%OUT%\hmmwv_ombd.txt"
if errorlevel 1 goto :refused
build\ombdc.exe --backend chrono --adapter -o "%OUT%\m1037_basic" "%EXAMPLES%\m1037_basic.ombd" "%EXAMPLES%\m1037_sim.ombd" 2>"%OUT%\m1037_basic.txt"
if errorlevel 1 goto :refused
build\ombdc.exe --backend chrono --adapter -o "%OUT%\m1037_ombd" "%EXAMPLES%\m1037.ombd" "%EXAMPLES%\m1037_sim.ombd" 2>"%OUT%\m1037_ombd.txt"
if errorlevel 1 goto :refused

echo === build ===
call drivers\batch\build_driver.bat
if errorlevel 1 exit /b 1
rem  A few at a time: Chrono's headers take a lot of memory to compile, and each cl starts several more.
(
    for %%M in (%RIGS%) do start "" /b cmd /c backends\chrono\build_model.bat "%OUT%\%%M\%%M"
) 2>&1 | more
(
    start "" /b cmd /c backends\chrono\build_model.bat "%OUT%\m18_free\m18_free" host backends\chrono\m18_host.cpp
    for %%T in (basic ombd) do for %%V in (hmmwv m1037) do start "" /b cmd /c backends\chrono\build_model.bat "%OUT%\%%V_%%T\%%V"
) 2>&1 | more
rem  CL holds flags that cl adds to its own. In it, # stands for =.
(
    for %%T in (basic ombd) do for %%V in (hmmwv m1037) do (
        set "CL=/DHOST_MODEL#%%V"
        start "" /b cmd /c backends\chrono\build_model.bat "%OUT%\%%V_%%T\%%V" host backends\chrono\m17_host.cpp
    )
) 2>&1 | more
set "CL="
for %%M in (%RIGS%) do if not exist "%OUT%\%%M\%%M.dll" (
    echo m18: %%M FAILED to build
    exit /b 1
)
for %%T in (basic ombd) do for %%V in (hmmwv m1037) do for %%F in (%%V.dll %%V_host.exe) do if not exist "%OUT%\%%V_%%T\%%F" (
    echo m18: %%V_%%T FAILED to build
    exit /b 1
)
if not exist "%OUT%\m18_free\m18_free_host.exe" (
    echo m18: m18_free FAILED to build
    exit /b 1
)
for %%C in (backends\chrono\m18_check backends\chrono\m12_check validation\tacom_flat) do (
    cl /nologo /std:c++17 /O2 /W4 /WX /EHsc /D_CRT_SECURE_NO_WARNINGS /Fo"%OUT%\%%~nC.obj" /Fe"%OUT%\%%~nC.exe" %%C.cpp
    if errorlevel 1 (
        echo m18: %%~nC FAILED to build
        exit /b 1
    )
)

echo === run ===
set "GO=--input brake=1 --input brake=0@0.3"
set "RUN=start "" /b cmd /c backends\chrono\m18.bat run"
(
    %RUN% slip         m18_slip\m18_slip
    %RUN% rest         m18_rest\m18_rest
    %RUN% land         m18_land\m18_land   --step 1e-3
    %RUN% land_half    m18_land\m18_land   --step 5e-4
    %RUN% land_twice   m18_land\m18_land   --step 2e-3
    %RUN% plane        m18_plane\m18_plane
    for %%T in (basic ombd) do (
        %RUN% stand_%%T   hmmwv_%%T\hmmwv  --step 2e-3 --horizon 4 --input brake=1
        %RUN% launch_%%T  hmmwv_%%T\hmmwv  --step 2e-3 --horizon 4.2 %GO% --input pedal=1@0.3
        %RUN% brake_%%T   hmmwv_%%T\hmmwv  --step 2e-3 --horizon 7 %GO% --input pedal=1@0.3 --input pedal=0@2.5 --input brake=1@2.5
        %RUN% turn_%%T    hmmwv_%%T\hmmwv  --step 2e-3 --horizon 7 %GO% --input cruise_on=1 --input steer_to=0.4
        %RUN% flat_%%T    m1037_%%T\m1037  --step 2e-3
        %RUN% fine_%%T    m1037_%%T\m1037  --step 1e-3
    )
    %RUN% stand_half   hmmwv_basic\hmmwv --step 1e-3 --horizon 4 --input brake=1
    %RUN% launch_half  hmmwv_basic\hmmwv --step 1e-3 --horizon 4.2 %GO% --input pedal=1@0.3
    %RUN% brake_half   hmmwv_basic\hmmwv --step 1e-3 --horizon 7 %GO% --input pedal=1@0.3 --input pedal=0@2.5 --input brake=1@2.5
    %RUN% turn_half    hmmwv_basic\hmmwv --step 1e-3 --horizon 7 %GO% --input cruise_on=1 --input steer_to=0.4
) 2>&1 | more

set "FAILED="
build\ombd_run.exe "%OUT%\m18_sunk\m18_sunk.dll" --out "%OUT%\sunk.csv" 2>"%OUT%\sunk.txt"
if not errorlevel 1 (
    echo m18: m18_sunk ran to its end, and it must not
    set "FAILED=1"
)
type "%OUT%\sunk.txt"
findstr /c:"the tire little is squashed to its center" "%OUT%\sunk.txt" >nul
if errorlevel 1 (
    echo m18: m18_sunk must fail by naming its tire
    set "FAILED=1"
)
"%OUT%\m18_free\m18_free_host.exe" >"%OUT%\free.txt" 2>&1

echo === check ===
set "CHECK=%OUT%\m18_check.exe"
"%CHECK%" --slip "%OUT%\slip.csv" >"%OUT%\slip.txt" 2>&1
"%CHECK%" --rest "%OUT%\rest.csv" >"%OUT%\rest.txt" 2>&1
"%CHECK%" --land "%OUT%\land.csv" >"%OUT%\land.txt" 2>&1
"%CHECK%" --half-land "%OUT%\land_twice.csv" "%OUT%\land.csv" >"%OUT%\land_twice.txt" 2>&1
"%CHECK%" --half-land "%OUT%\land.csv" "%OUT%\land_half.csv" >"%OUT%\land_half.txt" 2>&1
"%CHECK%" --plane "%OUT%\plane.csv" >"%OUT%\plane.txt" 2>&1
for %%V in (hmmwv m1037) do "%CHECK%" --twins "%EXAMPLES%\%%V.ombd" "%EXAMPLES%\%%V_basic.ombd" >"%OUT%\twins_%%V.txt" 2>&1
for %%D in (stand launch brake turn) do (
    "%CHECK%" --half-drive "%OUT%\%%D_basic.csv" "%OUT%\%%D_half.csv" >"%OUT%\%%D_half.txt" 2>&1
    "%CHECK%" --beside "%OUT%\%%D_basic.csv" "%OUT%\%%D_ombd.csv" >"%OUT%\%%D_beside.txt" 2>&1
)
"%OUT%\m12_check.exe" --any "%OUT%\stand_basic.csv" 3.4 3.8 >"%OUT%\stand_any.txt" 2>&1
"%OUT%\m12_check.exe" --any "%OUT%\launch_basic.csv" 0.8 3.0 >"%OUT%\launch_any.txt" 2>&1
rem  The stop is checked where M12 checks its own: the check takes the pitch's slopes at both ends.
"%OUT%\m12_check.exe" --any "%OUT%\brake_basic.csv" 2.71 3.31 >"%OUT%\brake_any.txt" 2>&1
"%OUT%\m12_check.exe" --any "%OUT%\turn_basic.csv" 5.39 6.98 >"%OUT%\turn_any.txt" 2>&1

set "TEXTS=free slip rest land land_twice land_half plane twins_hmmwv twins_m1037"
for %%D in (stand launch brake turn) do call set "TEXTS=%%TEXTS%% %%D_any %%D_half %%D_beside"
for %%C in (%TEXTS%) do (
    echo --- %%C
    type "%OUT%\%%C.txt"
    findstr /r /c:"^m1[28]_[a-z]*: PASS" "%OUT%\%%C.txt" >nul
    if errorlevel 1 set "FAILED=1"
)
for %%F in ("%OUT%\*.err") do if not "%%~zF"=="0" (
    echo m18: %%~nF complained:
    type "%%F"
    set "FAILED=1"
)

for %%T in (ombd basic) do (
    "%OUT%\tacom_flat.exe" "%OUT%\flat_%%T.csv" "%OUT%\fine_%%T.csv" >"%OUT%\flat_%%T.txt" 2>&1
    echo --- flat_%%T
    type "%OUT%\flat_%%T.txt"
)
rem  Only the last word is the report's: the rest must hold for any tire.
for %%L in ("the run, against the statics: *0 wrong" "the run, against a finer step: *0 wrong" "still settling, over the last 0.5 s: .*at most 0.5$" "speed: .*within 5 of 264$") do (
    findstr /r /c:%%L "%OUT%\flat_basic.txt" >nul
    if errorlevel 1 (
        echo m18: m1037_basic doesn't settle: it must say %%L
        set "FAILED=1"
    )
)

echo === speed, one at a time ===
for %%T in (basic ombd) do for %%V in (hmmwv m1037) do (
    echo %%V on its %%T tire:
    "%OUT%\%%V_%%T\%%V_host.exe" --run new 0.002 7 "%OUT%\timed.csv"
    if errorlevel 1 set "FAILED=1"
)

if defined FAILED (
    echo m18: FAIL
    exit /b 1
)
echo m18: PASS
exit /b 0

rem  m18.bat run <name> <dll> <options>: one run, to <name>.csv, and what it says to <name>.err. The
rem  options hold =, at which cmd splits %1, %2 and so on.
:run
for /f "tokens=2,3*" %%A in ("%*") do (
    build\ombd_run.exe "%OUT%\%%B.dll" --drift %%C --out "%OUT%\%%A.csv" 2>"%OUT%\%%A.err" || echo it failed>>"%OUT%\%%A.err"
)
exit /b 0

:refused
type "%OUT%\*.txt"
echo m18: ombdc refused a model
exit /b 1
