// chrono_backend.h -- the Chrono reference back end (Unreal.md U14, U16, U20).
//
// `ombdc --backend chrono` lowers a model to the IR, then writes one C++
// file, <model>_chrono.cpp. It defines OmbdModel_build against
// runtime/ombd_chrono.h, and is compiled with runtime/ombd_chrono.cpp and
// runtime/runner.cpp by build_model.bat. ombdc itself never includes Chrono
// (U18): this file only writes text.
//
// The IR is SI in the root frame (U19), and so is Chrono's absolute frame
// here: the back end passes numbers through untouched.
//
// Not implemented yet, each refused by tryCheckChrono: drivers other than
// a revolute or prismatic DOF's .pos, .vel or effort; DOF reads of other
// joints; readings in a nested system's frame.

#pragma once
#include <stdint.h>
#include "../../src/ir.h"

struct BackendError
{
    char message[256];
};

// Check that the back end can realize every part of the IR. On the first
// part it can't, fills `error` and returns false.
bool tryCheckChrono( const IrModel *ir, BackendError *error );

// Write <model>_chrono.cpp for an IR that passed tryCheckChrono. Like
// snprintf: writes at most `size` bytes and returns the size of the whole
// file, NUL excluded.
uint32_t IrModel_formatChrono( const IrModel *ir, char *buffer, uint32_t size );
