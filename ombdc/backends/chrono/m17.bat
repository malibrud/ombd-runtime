@echo off
rem ---------------------------------------------------------------------------
rem  m17.bat -- milestone M17 (Unreal.md U36): the speed of the Chrono back end's code,
rem  and that what makes it fast doesn't change the answers.
rem
rem      m17.bat        (after ombdc\build.bat)
rem
rem  m17_host.cpp is a host over the engine layer alone. It's built for seven models:
rem    hmmwv, m1037              the whole vehicles, with the solver that configureSolver() sets
rem                              and with the one it set before U36, Chrono's SparseQR. m17_check
rem                              compares the outputs, and hmmwv with itself run again
rem    m1037_course, bump_rig, m16_press, m16_slide, and those two
rem                              the slopes each tire's tread gives the solver, against
rem                              differences: rolling, sliding, leaning, on bumps, on inserts
rem    m17_redundant.ombd        a swing with more hinges than it needs, which the solver must
rem                              leave to SparseQR, against a separate integration
rem  The solver is also run alone, on small matrices that need a new order, or have none.
rem
rem  Last, with nothing else running, each vehicle's steps are timed. hmmwv must be 8 times
rem  faster than with SparseQR. How long the steps take is printed but not judged: that depends
rem  on the machine.
rem
rem  It takes about two minutes, much of it hmmwv's run with SparseQR. Each model has a folder
rem  of its own, so the builds can share the machine, and so do the runs and the checks. `more`
rem  ends when all of them have, but tells nothing of how. So the outputs are deleted first, the
rem  checks reject one that's missing or short, and each check must have written PASS.
rem
rem  ASCII + CRLF only: cmd mis-splits an LF-only batch file.
rem ---------------------------------------------------------------------------
setlocal
cd /d "%~dp0..\.."

set "EXAMPLES=..\..\OMBD_Specification\Examples\wheeled"
set "TESTS=backends\chrono"
set "OUT=build\chrono\m17"
set "MODELS=hmmwv m1037 m1037_course bump_rig m16_press m16_slide m17_redundant"

if not exist build\ombdc.exe (
    echo m17: build\ombdc.exe not found - run ombdc\build.bat first
    exit /b 1
)
call backends\chrono\find_cl.bat
if errorlevel 1 exit /b 1
for %%M in (%MODELS%) do if not exist "%OUT%\%%M" mkdir "%OUT%\%%M"
del /q "%OUT%\*.csv" "%OUT%\*.txt" 2>nul
for %%M in (%MODELS%) do del /q "%OUT%\%%M\%%M_host.exe" 2>nul

echo === ombdc --backend chrono --adapter ===
for %%M in (hmmwv m1037 m1037_course) do (
    build\ombdc.exe --backend chrono --adapter -o "%OUT%\%%M" "%EXAMPLES%\%%M.ombd" "%EXAMPLES%\%%M_sim.ombd"
    if errorlevel 1 exit /b 1
)
build\ombdc.exe --backend chrono --adapter -o "%OUT%\bump_rig" "%EXAMPLES%\bump_rig.ombd"
if errorlevel 1 exit /b 1
for %%M in (m16_press m16_slide m17_redundant) do (
    build\ombdc.exe --backend chrono --adapter -o "%OUT%\%%M" "%TESTS%\%%M.ombd"
    if errorlevel 1 exit /b 1
)

echo === build ===
rem  CL holds flags that cl adds to its own. In it, # stands for =.
(
    for %%M in (%MODELS%) do (
        set "CL=/DHOST_MODEL#%%M"
        start "" /b cmd /c backends\chrono\build_model.bat "%OUT%\%%M\%%M" host backends\chrono\m17_host.cpp
    )
) 2>&1 | more
set "CL="
for %%M in (%MODELS%) do if not exist "%OUT%\%%M\%%M_host.exe" (
    echo m17: %%M FAILED to build
    exit /b 1
)
cl /nologo /std:c++17 /O2 /W4 /WX /EHsc /D_CRT_SECURE_NO_WARNINGS /Fo"%OUT%\m17_check.obj" /Fe"%OUT%\m17_check.exe" backends\chrono\m17_check.cpp
if errorlevel 1 (
    echo m17: m17_check FAILED to build
    exit /b 1
)

echo === run ===
(
    start "" /b "%OUT%\hmmwv\hmmwv_host.exe" --run new 0.002 8 "%OUT%\hmmwv_new.csv"
    start "" /b "%OUT%\hmmwv\hmmwv_host.exe" --run new 0.002 8 "%OUT%\hmmwv_again.csv"
    start "" /b "%OUT%\hmmwv\hmmwv_host.exe" --run new 0.001 8 "%OUT%\hmmwv_half.csv"
    start "" /b "%OUT%\m1037\m1037_host.exe" --run new 0.002 7 "%OUT%\m1037_new.csv"
    start "" /b "%OUT%\m1037\m1037_host.exe" --run old 0.002 7 "%OUT%\m1037_old.csv"
    start "" /b "%OUT%\m17_redundant\m17_redundant_host.exe" --run new 0.001 5 "%OUT%\swing.csv"
    start "" /b "%OUT%\hmmwv\hmmwv_host.exe" --slopes 0.001 8 1e-4 >"%OUT%\slopes_hmmwv.txt" 2>&1
    start "" /b "%OUT%\m1037\m1037_host.exe" --slopes 0.002 2 1e-4 >"%OUT%\slopes_m1037.txt" 2>&1
    start "" /b "%OUT%\m1037_course\m1037_course_host.exe" --slopes 0.002 12 1e-4 >"%OUT%\slopes_course.txt" 2>&1
    start "" /b "%OUT%\bump_rig\bump_rig_host.exe" --slopes 0.001 1.2 1e-4 >"%OUT%\slopes_bump.txt" 2>&1
    start "" /b "%OUT%\m16_press\m16_press_host.exe" --slopes 0.001 1 1e-3 >"%OUT%\slopes_press.txt" 2>&1
    start "" /b "%OUT%\m16_slide\m16_slide_host.exe" --slopes 0.001 2 0.02 >"%OUT%\slopes_slide.txt" 2>&1
    start "" /b "%OUT%\m17_redundant\m17_redundant_host.exe" --solver >"%OUT%\solver.txt" 2>&1
    start "" /b "%OUT%\m17_redundant\m17_redundant_host.exe" --counts 0.001 5 all >"%OUT%\counts_redundant.txt" 2>&1
    start "" /b "%OUT%\hmmwv\hmmwv_host.exe" --counts 0.001 8 none >"%OUT%\counts_hmmwv.txt" 2>&1
    "%OUT%\hmmwv\hmmwv_host.exe" --run old 0.002 8 "%OUT%\hmmwv_old.csv"
) 2>&1 | more

echo === check ===
"%OUT%\m17_check.exe" --close "%OUT%\hmmwv_new.csv" "%OUT%\hmmwv_old.csv" 1e-6 >"%OUT%\close_hmmwv.txt" 2>&1
"%OUT%\m17_check.exe" --close "%OUT%\m1037_new.csv" "%OUT%\m1037_old.csv" 1e-6 >"%OUT%\close_m1037.txt" 2>&1
"%OUT%\m17_check.exe" --close "%OUT%\hmmwv_new.csv" "%OUT%\hmmwv_half.csv" 0.05 >"%OUT%\close_half.txt" 2>&1
"%OUT%\m17_check.exe" --same "%OUT%\hmmwv_new.csv" "%OUT%\hmmwv_again.csv" >"%OUT%\same.txt" 2>&1
"%OUT%\m17_check.exe" --swing "%OUT%\swing.csv" >"%OUT%\swing.txt" 2>&1

set "FAILED="
for %%C in (close_hmmwv close_m1037 close_half same swing solver counts_redundant counts_hmmwv slopes_hmmwv slopes_m1037 slopes_course slopes_bump slopes_press slopes_slide) do (
    echo --- %%C
    type "%OUT%\%%C.txt"
    findstr /r /c:"^m17_[a-z]*: PASS" "%OUT%\%%C.txt" >nul
    if errorlevel 1 set "FAILED=1"
)

echo === speed, one at a time ===
"%OUT%\hmmwv\hmmwv_host.exe" --speed 8
if errorlevel 1 set "FAILED=1"
for %%M in (hmmwv m1037) do (
    "%OUT%\%%M\%%M_host.exe" --run new 0.001 7 "%OUT%\timed.csv"
    "%OUT%\%%M\%%M_host.exe" --run new 0.002 7 "%OUT%\timed.csv"
)
if defined FAILED (
    echo m17: FAIL
    exit /b 1
)
echo m17: PASS
exit /b 0
