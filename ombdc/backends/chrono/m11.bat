@echo off
rem ---------------------------------------------------------------------------
rem  m11.bat -- milestone M11 (Unreal.md U30): the first tire, on rigid ground,
rem  through ombdc, the Chrono back end and a run.
rem
rem      m11.bat        (after ombdc\build.bat)
rem
rem  Six models:
rem    Examples\wheeled\tire_slope.ombd
rem                                    a braked rig on a table that tilts to 15 degrees,
rem                                    against a separate integration of the whole rig;
rem                                    it stretches its tires, and then holds still
rem    backends\chrono\m11_press.ombd  wheels at rest under a known weight: two
rem                                    pressures, a tread profile, and a lean
rem    backends\chrono\m11_slip.ombd   steady braking, driving, cornering, both, a
rem                                    locked wheel, and camber, against a bristle
rem                                    followed through the patch
rem    backends\chrono\m11_steer.ombd  a sudden steer, and a wheel that leaves the road
rem                                    and comes back, against every bristle's tip
rem    backends\chrono\m11_free.ombd   a wheel that drives over a floating plate. It
rem                                    comes to rest; m11_host.cpp, a host of its own
rem                                    over the engine layer, finds no momentum
rem    backends\chrono\m11_sunk.ombd   a tire crushed to its center, which must fail
rem
rem  The runs share the machine, five at a time. `more` ends when all of them have, but
rem  tells nothing of how. So their CSVs are deleted first, and m11_check rejects one
rem  that's missing or short.
rem
rem  ASCII + CRLF only: cmd mis-splits an LF-only batch file.
rem ---------------------------------------------------------------------------
setlocal
cd /d "%~dp0..\.."

set "EXAMPLES=..\..\OMBD_Specification\Examples"
set "OUT=build\chrono"
set "RUN=start "" /b build\ombd_run.exe"

if not exist build\ombdc.exe (
    echo m11: build\ombdc.exe not found - run ombdc\build.bat first
    exit /b 1
)
if not exist "%OUT%" mkdir "%OUT%"
call backends\chrono\find_cl.bat
if errorlevel 1 exit /b 1

echo === ombdc --backend chrono --adapter ===
build\ombdc.exe --backend chrono --adapter -o "%OUT%" "%EXAMPLES%\wheeled\tire_slope.ombd"
if errorlevel 1 exit /b 1
for %%M in (m11_press m11_slip m11_steer m11_free m11_sunk) do (
    build\ombdc.exe --backend chrono --adapter -o "%OUT%" backends\chrono\%%M.ombd
    if errorlevel 1 exit /b 1
)

for %%M in (tireSlopeTest m11_press m11_slip m11_steer m11_free m11_sunk) do (
    call backends\chrono\build_model.bat "%OUT%\%%M"
    if errorlevel 1 exit /b 1
)
call backends\chrono\build_model.bat "%OUT%\m11_free" host backends\chrono\m11_host.cpp
if errorlevel 1 exit /b 1
call drivers\batch\build_driver.bat
if errorlevel 1 exit /b 1

echo === m11_check ===
cl /nologo /std:c++17 /O2 /W4 /WX /EHsc /D_CRT_SECURE_NO_WARNINGS /Fo"%OUT%\m11_check.obj" /Fe"%OUT%\m11_check.exe" backends\chrono\m11_check.cpp
if errorlevel 1 (
    echo m11: m11_check FAILED to build
    exit /b 1
)

echo === run ===
del /q "%OUT%\tire_slope.csv" "%OUT%\m11_*.csv" 2>nul
(
    %RUN% "%OUT%\tireSlopeTest.dll" --drift --out "%OUT%\tire_slope.csv"
    %RUN% "%OUT%\m11_press.dll" --drift --out "%OUT%\m11_press.csv"
    %RUN% "%OUT%\m11_steer.dll" --drift --out "%OUT%\m11_steer.csv"
    %RUN% "%OUT%\m11_free.dll" --drift --out "%OUT%\m11_free.csv"
    build\ombd_run.exe "%OUT%\m11_slip.dll" --drift --out "%OUT%\m11_slip.csv"
) 2>&1 | more

set "FAILED="
"build\ombd_run.exe" "%OUT%\m11_sunk.dll" --out "%OUT%\m11_sunk.csv" 2>"%OUT%\m11_sunk.txt"
if not errorlevel 1 (
    echo m11: m11_sunk ran to its end, and it must not
    set "FAILED=1"
)
type "%OUT%\m11_sunk.txt"
findstr /c:"the tire little is squashed to its center at t = 0.249" "%OUT%\m11_sunk.txt" >nul
if errorlevel 1 (
    echo m11: m11_sunk must fail at 0.249 s, by naming its tire
    set "FAILED=1"
)

echo === check ===
"%OUT%\m11_check.exe" "%OUT%\tire_slope.csv"
if errorlevel 1 set "FAILED=1"
"%OUT%\m11_check.exe" --press "%OUT%\m11_press.csv"
if errorlevel 1 set "FAILED=1"
"%OUT%\m11_check.exe" --slip "%OUT%\m11_slip.csv"
if errorlevel 1 set "FAILED=1"
"%OUT%\m11_check.exe" --steer "%OUT%\m11_steer.csv"
if errorlevel 1 set "FAILED=1"
"%OUT%\m11_check.exe" --free "%OUT%\m11_free.csv"
if errorlevel 1 set "FAILED=1"
"%OUT%\m11_free_host.exe"
if errorlevel 1 set "FAILED=1"
if defined FAILED (
    echo m11: FAIL
    exit /b 1
)
echo m11: PASS
exit /b 0
