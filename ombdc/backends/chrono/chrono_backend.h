// chrono_backend.h -- the Chrono back end (Unreal.md U14, U16, U20, U22).
//
// `ombdc --backend chrono` lowers a model to the IR, then writes U22's two
// generated layers for Chrono:
//
//   - the engine layer, <model>_chrono.h and <model>_chrono.cpp: pure
//     Chrono, in a namespace named after the model. build() adds the model
//     to a ChSystem the caller owns; outputs(), start() and the optional
//     configureSolver() complete it. It includes nothing of OMBD.
//   - the adapter, <model>_ombd.cpp, written with --adapter: it implements
//     the standard C interface adapter/ombd_adapter.h over the engine layer,
//     so a driver (drivers/batch/ombd_run.cpp) runs the model without
//     knowing which engine is underneath.
//
// ombdc itself never includes Chrono (U18): this file only writes text.
// The IR is SI in the root frame (U19), and so is Chrono's absolute frame
// here: the back end passes numbers through untouched.
//
// Not implemented yet, each refused by tryCheckChrono: drivers other than
// a revolute or prismatic DOF's .pos, .vel or effort; DOF reads of other
// joints; readings in a nested system's frame. Every element the IR holds
// is native on Chrono, so no gap ports are left open yet (U22).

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

enum ChronoFile
{
    CHRONO_FILE_HEADER,          // <model>_chrono.h
    CHRONO_FILE_SOURCE,          // <model>_chrono.cpp
    CHRONO_FILE_ADAPTER,         // <model>_ombd.cpp
    CHRONO_FILE_COUNT
};

// The file's name, as "pendulum_chrono.h": the root system's name, made a
// C++ identifier, and the file's suffix. Truncated to fit `size`.
void IrModel_chronoFileName( const IrModel *ir, ChronoFile file, char *buffer, uint32_t size );

// Write one file for an IR that passed tryCheckChrono. `sources` names the
// .ombd files, for the comments only. Like snprintf: writes at most `size`
// bytes and returns the size of the whole file, NUL excluded.
uint32_t IrModel_formatChrono( const IrModel *ir, const char *sources, ChronoFile file, char *buffer, uint32_t size );

// Every file in order, the adapter only if `adapter`, each after a line
// "//// <name>". What `ombdc --backend chrono` prints without -o, and what
// the golden files hold.
uint32_t IrModel_formatChronoAll( const IrModel *ir, const char *sources, bool adapter, char *buffer, uint32_t size );
