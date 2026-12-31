# CLAUDE.md

Implementation repo for OMBD: the Unreal Engine plugin, the `ombdc` front end, and the tools that
size them. The specification is in the sibling repo `../OMBD_Specification`:
- `doc/Decisions.md` is authoritative on the language. When code and the log disagree, the log
  wins.
- `doc/backends/Unreal.md` (U1–U38) is the design log for this backend. Record backend decisions
  there, not here.

## Build

### `ombdc` (the front end)

- **A unity build, not CMake (Mark).** Run `ombdc\build.bat`, or `ombdc\build.bat debug`. It finds
  `cl` through vswhere when `cl` isn't on `PATH`.
  - `src\unity.cpp` `#include`s every front-end `.cpp` and builds `build\ombdc.exe`.
    `tests\unity_tests.cpp` builds `build\ombdc_tests.exe`.
  - Add a new `.cpp` to the unity file, not to a build list.
- **Linux.** `ombdc/build.sh` (or `build.sh debug`) is the POSIX twin. It uses `$CXX`, else
  `c++`, with `-Wall -Wextra -Wpedantic -Werror`, and runs the same checks.
  - It's tested with g++ 13 and clang 18 in WSL `Ubuntu-24.04`. From Git Bash, set
    `MSYS_NO_PATHCONV=1` before calling `wsl.exe --cd /mnt/c/...`.
  - Keep `build.sh` LF and `build.bat` CRLF. `ombdc/.gitattributes` pins both.
  - Keep the two scripts in step when either changes.
- **Pipeline so far.** `tryReadFile` → `tryLex` → `tryParse` → `tryLoadModel` → `tryCheckTypes` →
  `tryCheckAssembly`. `ombdc --tokens`, `--ast`, `--names`, `--types` and `--assembly` print each
  stage. The syntax tree is a flat node array linked by index (`src/ast.h`); name resolution and
  type checking keep their results in arrays parallel to it (`src/resolve.h`, `src/types.h`), and
  the assembly stage keeps a flat array of links on the model (`src/assembly.h`). `src/units.h`
  holds dimensions and unit runs, and knows nothing about the tree.
- **The catalog grows with the models** (`src/catalog.cpp`). Only §4.1's built-in names are complete,
  so until the rest is filled in, `--names`, `--types` and `--assembly` reject models for types they
  don't know yet.
- The build fails unless every check passes:
  - `/W4 /WX`;
  - the unit tests, including the golden dumps `tests\*.tokens`, `tests\*.ast`, `tests\*.names`,
    `tests\*.types`, `tests\*.assembly` and `tests\*.ir`, and the Chrono back end's golden files
    `tests\*.chrono`;
  - every `.ombd` under `../OMBD_Specification/Examples` parses.
- **Unity-build names.** Every `static` shares one translation unit, so module helpers carry a
  prefix (`Parser_peek`), and test helpers `test_`.
- **Style.** C-style C++: structs and free functions, `bool tryX(in, out*)` stages,
  `Type_function` operations. No classes, templates, exceptions or STL. No Chrono.
- **Goldens.** Regenerate a golden with `build\ombdc.exe --tokens <model> > tests\<name>.tokens`
  (or `--ast`, `--names`, `--types`, `--assembly` or `--ir` into the matching file, and
  `--backend chrono --adapter`, which prints all three files, into `tests\<name>.chrono`) from cmd
  or bash. Review it by hand before checking it in.
  PowerShell's `>` re-encodes the output, so don't use it.

### The Chrono back end (`ombdc/backends/chrono/`)

- **Three layers (U22).** `chrono_backend.cpp` is part of `ombdc`'s unity build and only writes
  text. `ombdc --backend chrono [--adapter] -o <dir> <model>.ombd` writes:
  - **the engine layer**, `<model>_chrono.h` and `<model>_chrono.cpp`: pure Chrono, in a namespace
    named after the model. It provides `build(ChSystem&, Model*)` on a system the caller owns,
    `outputs()`, `start()` and an optional `configureSolver()`. A model with controllers also has `step()`,
    which its host must call instead of `DoStepDynamics`.
  - **with `--adapter`, `<model>_ombd.cpp`**: it implements `adapter\ombd_adapter.h`, the
    hand-written standard C interface every engine's adapter shares.
- **The engine layer depends on Chrono alone.** No OMBD include or call; comments may name the
  `.ombd`. The tests check this in every emitted file. Anything the model needs at run time is
  emitted into it.
- **Drivers use only `ombd_adapter.h`.** `drivers\batch\ombd_run.cpp` is the batch driver (CSV,
  `--set`, `--input`, `--joints`, `--drift`). `drivers\batch\build_driver.bat` builds `build\ombd_run.exe`.
  Hand-written; `ombdc`'s style rules don't bind it, and it needs no engine's headers.
- **`build_model.bat <dir>\<model>`** compiles the two generated `.cpp` files into
  `<model>.dll` for `ombd_run.exe <model>.dll`. `build_model.bat <dir>\<model> static` links them
  with the driver into `<model>_run.exe`, under `OMBD_FUNCTION_PREFIX`. Plain `cl`, no CMake.
- **`build_model.bat <dir>\<model> host <file.cpp>`** builds a host of your own over the engine layer alone.
- **`build_model.bat`'s flags must match `cmake/ChronoImport.cmake`.** Both copy the installer's
  `ChronoTargets.cmake`. Keep the two in step.
- **M1 (U16).** Run `backends\chrono\m1.bat` after `ombdc\build.bat`. It emits, builds and runs
  Pendulum, and checks its period against the closed form. It's Windows only, as Chrono is.
- **M2 (U16).** `backends\chrono\m2.bat` does the same for SliderCrank. It checks the piston
  against the slider-crank formula at the crank angle the run measured, and checks joint drift
  (`ombd_run`'s `--drift`, measured from the joint frames) against 1 µm and 1 µrad.
- **M3 (U21).** `backends\chrono\m3.bat` runs SpringMass, the first TSDA, and checks its whole
  trajectory against the damped oscillator's closed form. It caught a half-step lag from zero
  starting accelerations: the engine layer's `start()` now computes them unless a `.pos <-` or
  `.vel <-` driver is present. It also runs the static build and requires the same CSV byte for
  byte.
- **M4 (U23).** `backends\chrono\m4.bat` runs the first driveline at full throttle, then closed, through
  `--input`. It checks SpinUp against its closed form, and `m4_free.ombd`, a test-only model beside the
  script whose housings turn freely, against its own and for zero total angular momentum.
- **M5 (U24).** `backends\chrono\m5.bat` runs EngineMount, the first bushing, against its closed form,
  and `m5_free.ombd`, a test-only free-floating pair, against D224's law integrated separately in
  `m5_check.cpp` and for zero total momentum. The bushing is a generated `BushingLoad`. Don't replace
  it with Chrono's own: that one puts a moment on the model that nothing reacts.
- **M6 (U25).** `backends\chrono\m6.bat` runs OpenDiff, the first differential, against its closed form,
  and `m6_free.ombd`, a test-only model whose housings turn on an oblique hinge, against its own and for
  zero angular momentum. Don't replace the generated `Differential` with Chrono's
  `ChShaftsGearboxAngled`: that one turns the case the wrong way.
- **M7 (U26).** `backends\chrono\m7.bat` runs TorqueConverter, the first torque converter, against a separate
  integration of D227's law. It also runs three test-only models: `m7_free.ombd`, whose housings turn, for
  zero angular momentum; `m7_sweep.ombd`, for every sign of the two speeds; and `m7_undefined.ombd`, which
  must fail (D73). Don't replace the generated `ConverterLoad` with Chrono's `ChShaftsTorqueConverter`: it
  has no coast curve.
- **M8 (U27).** `backends\chrono\m8.bat` runs ClutchBrake, the first clutch and brake, against its closed form. It
  also runs two test-only models against a separate integration of exact stick-slip: `m8_lockup.ombd`, a
  converter's lock-up, and `m8_free.ombd`, whose housing turns, for zero angular momentum. Don't replace the
  generated `ClutchLoad` with Chrono's `ChShaftsClutch`: under our solver it never slips. Keep the Jacobian
  update at every iteration for these models: without it the run is wrong, with no error.
- **M9 (U28).** `backends\chrono\m9.bat` runs AutoShift, the first `fsm`, `shift_logic` and gear changes, against
  its closed form. It also runs five test-only models: `m9_free.ombd`, `m9_lockup.ombd` and `m9_devices.ombd`
  against separate integrations; `m9_pair.ombd`, whose fsms read each other; and `m9_conflict.ombd`, which must
  fail (D157). Don't replace the generated `GearLoad` with Chrono's `ChShaftsGearbox`: it keeps the old speeds when
  the ratio changes. Don't remove `cleanVelocities`, `restart` or `settle`: without them a run diverges, or each
  change acts half a step late.
- **M10 (U29).** `backends\chrono\m10.bat` runs SpeedHold, the first `pid`, against its closed form, and
  `Examples\wheeled\rear_driveline.ombd` twice: with its experiment, and alone with `m10_idle_sim.ombd`. It also runs
  three test-only models: `m10_sampled.ombd` against an exact solution, `m10_limits.ombd` against a separate
  integration, and `m10_light.ombd`, a slipping gearbox whose input weighs nothing, likewise. It takes about a minute,
  with its slow runs in parallel. Don't replace `PidLoad`'s `AT_LIMIT` with a plain switch: an output that
  stays at its limit would flip at every iteration. Don't drop its `starts` either: a `pid` that starts past its limit would throw the run off (U38).
- **M11 (U30).** `backends\chrono\m11.bat` runs `Examples\wheeled\tire_slope.ombd`, the first tire, against a separate
  integration of the whole rig. It also runs five test-only models: `m11_press.ombd`, wheels at rest; `m11_slip.ombd`, steady
  slip; `m11_steer.ombd`, a sudden steer and a landing; `m11_free.ombd`, for zero momentum, through a host of its own,
  `m11_host.cpp`; and `m11_sunk.ombd`, which must fail. It takes about two minutes. Don't replace the cubics that move the
  bristles between grid points with straight lines: each step would lose some of the bend, at any step size.
- **M12 (U31).** `backends\chrono\m12.bat` runs `Examples\wheeled\hmmwv.ombd`, the first whole vehicle, on four drives chosen
  through `--input` (at rest, launch, braking, a steady turn). `m12_check.cpp` checks each layer against its own calculation. It also
  runs `m12_corner.ombd`, a test-only model of both suspensions, against the linkages solved from their points. It takes about half a minute, at 2 ms,
  with its runs in parallel. The emitted model's own experiment, `hmmwv_sim.ombd`, runs too.
- **M13 (U32).** `backends\chrono\m13.bat` runs `Examples\wheeled\rear_suspension.ombd`, TACOM report 13337's static test, in six load
  cases, and four test-only models of joint loads (`m13_joints.ombd`, `m13_switch.ombd`, `m13_driven.ombd`) and of applied loads and curved
  springs (`m13_free.ombd`), against closed forms and for zero momentum. `m13_loop.ombd` must be refused. It takes about 20 seconds.
  Don't remove `findReactions`: without it a joint's load is wrong just after a controller's change.
- **M14 (U33).** `backends\chrono\m14.bat` runs `Examples\wheeled\m1037.ombd`, the report's whole vehicle coasting on the flat, at 2 ms and
  1 ms, and compares where it settles with a statics solution and with the report's plots. It takes about 15 seconds. The rear tires' side
  force is nearly twice the report's: that is OMBD's tire, and isn't to be fitted away.
- **M15 (U34).** `backends\chrono\m15.bat` runs `Examples\wheeled\bump_rig.ombd`, the first uneven ground (D246) and the first shock on a
  measured curve (D245), against a separate integration and itself at half the step. It also runs four test-only models:
  `m15_plane.ombd`, level and sloping ground as a map against the same without one; `m15_bumps.ombd`, two guided wheels; `m15_shock.ombd`;
  and `m15_free.ombd`, for zero momentum, through `m15_host.cpp`. It takes about a minute, with its runs in parallel. Don't put the shock
  back into a `ChLinkTSDA`: Newton's method then jumps between the pieces of its curve and never settles. Don't sample the circles in
  `Terrain`: the solver takes differences of 1e-8.
- **M16 (U35).** `backends\chrono\m16.bat` runs `Examples\wheeled\m1037_course.ombd`, the report's vehicle on its obstacle course and the first
  run-flat inserts (D247), against its own forces worked out again and itself at half the step. `tacom_course` compares it with the report over
  the first bump. It also runs four test-only models: `m16_rig.ombd`, one corner at the course's speed, against a separate integration;
  `m16_press.ombd` and `m16_slide.ombd`, against closed forms; and `m16_free.ombd`, for zero momentum, through `m16_host.cpp`. It takes about
  a minute, with its runs in parallel. Don't fit the tire to the report's plots: the report's tire pushes straight up on a slope.
- **M17 (U36).** `backends\chrono\m17.bat` checks what makes the emitted code fast, through `m17_host.cpp`, a host over the engine layer alone:
  both vehicles against Chrono's SparseQR, the tread's slopes against differences, the solver alone on small matrices, and
  `m17_redundant.ombd`, a test-only swing with redundant joints. `hmmwv` must be 8 times faster than with SparseQR; the step times are
  printed, not judged. It takes about two and a half minutes. Run it with nothing else running: it measures time.
- **M18 (U38).** `backends\chrono\m18.bat` checks the basic tire, `tire { ... }`, which is Chrono's `ChTMeasyTire`: steady slip on 18 wheels, a slope, coasting,
  landings, and both vehicles as `hmmwv_basic.ombd` and `m1037_basic.ombd`. It also runs `m18_free.ombd`, for zero momentum, through `m18_host.cpp`, and
  `m18_sunk.ombd`, which must fail. It takes about a minute, with its runs in parallel. The comparison with the report and with `tire_ombd` is printed, not judged.
  - Don't take out `SetStepsize( h )`: Chrono's tire would move its bristles by 1 ms whatever the step is. Don't take out `BasicTireLoad`'s slopes: a light
    wheel then shakes at walking pace.
  - A host that moves a model after `build()` calls `placeTires( model )` before `start()`.
  - `m18_check.cpp` compares each basic vehicle with its twin, so change both files together.
  - `m12_check.cpp --any` holds the checks that don't depend on the tire. A change there means running M12 and M18.
- **`build_model.bat` links Chrono_vehicle** only for a model whose engine layer includes `chrono_vehicle/`.
- **Speed (U36): what not to undo.** `OrderedLU` in every model keeps its elimination order. Don't take out its check on each solution: a pivot
  does vanish in mid-run, and nothing else notices. Don't put it back to `ChSolverSparseQR`: that is 20 times slower.
  - The tire's force law is one template, run on `double` and on `Slope`. Change the law there, never in a second copy.
  - A law calls `ChronoEmit_read` for the signals it reads, not `Signals_evaluate`, which works out the whole graph, tires and all.
- **`validation/tacom_static.cpp`, `tacom_flat.cpp` and `tacom_course.cpp`** compare M13's six runs, M14's one and M16's one with the report. They
  read only `ombd_run`'s CSVs, so a new back end runs them as they are. Keep every engine out of them and of `tacom.h`, which they share: a change
  to it means running all three. The static report's two "slips" are its own, and aren't judged.
- **Tire text tagged `@` and letters** in `chrono_backend.cpp` is for some models only: `F` on flat ground alone, `U` with a height map, `I` with a
  run-flat insert, `N` with none. With two letters both must hold. A model with neither must get the same code as before.
- **`tire_check.h`** holds the CSV reader that `m11_check.cpp`, `m12_check.cpp`, `m13_check.cpp` and `m15_check.cpp` share, and the tire formulas of
  all but M13's. A change to it means running all four, and M16.
- **`ground_check.h`** is the separate tire on uneven ground, and the corner's integration, that `m15_check.cpp` and `m16_check.cpp` share. A change
  to it means running both. `m15_host.cpp` and `m16_host.cpp` are `m11_host.cpp` on other models.
- **The driver warns when steps didn't converge (U30).** Don't tighten `SetAbsTolerances( 1e-6, 1e-4 )`: rounding would then
  count good steps as failures.
- **HHT's alpha is −0.1 for every model (U23).** Don't set it back to 0: a body spinning fast on a
  plain revolute then goes unstable. Even so there's a speed limit, which is Open in `Unreal.md`.

### `chrono_rt_bench`

- Use CMake presets with Visual Studio 2026:
  - `cmake --preset vs2026`
  - `cmake --build --preset release`
- CMake isn't on `PATH`. Use VS's bundled copy:
  `C:/Program Files/Microsoft Visual Studio/18/Community/Common7/IDE/CommonExtensions/Microsoft/CMake/CMake/bin/cmake.exe`.
- **Chrono 10.0.0** is a prebuilt installer at `C:\dev\chrono`. It has Release libraries only.
- **Don't use `find_package(Chrono)`.** The installer's package is broken for consumers.
  `cmake/ChronoImport.cmake` imports what is used. Add a library there, with its runtime DLLs
  checked using `dumpbin /dependents`, and keep its compile options matched to the installer's
  `ChronoTargets.cmake`, especially `/arch:AVX2`.
- It has no test suite yet. `chrono_rt_bench` runs end to end.

## Conventions

- **Timing.** The benchmark reports wall time per step against the step size, judged on the tail
  (p99.9, maximum, overruns), never only the mean.
- **What a knob may change.** Only numerics and backend choices (D35, D102). A change that alters
  what the model means, such as dropping soil deformation memory (D101), isn't a knob.
- **Determinism.** Runs are single-threaded by default, and the same options must reproduce the
  same final state to 17 digits.
