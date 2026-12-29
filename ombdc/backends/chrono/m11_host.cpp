// m11_host.cpp -- milestone M11 (Unreal.md U30): the momentum of m11_free.ombd, belt and all.
//
// A host of its own over the generated engine layer, with no adapter: the model's
// outputs can't show the tire's hidden belt, and the Chrono system has it. Nothing
// outside acts on the model, so the momentum of all its bodies stays zero, linear and
// angular, at every step. build_model.bat builds it with its `host` option.
//
// Exit status: 0 if it does, 1 if not.

#ifndef HOST_MODEL                           // m15_host.cpp runs this on another model
#include "m11_free_chrono.h"
#define HOST_MODEL m11_free
#endif

#include <math.h>
#include <stdio.h>

#include "chrono/physics/ChSystemNSC.h"

using namespace chrono;

int main()
{
    ChSystemNSC       system;
    HOST_MODEL::Model model;
    HOST_MODEL::build( system, &model );
    HOST_MODEL::configureSolver( system );
    HOST_MODEL::start( system );

    double worst[2] = {}, most[2] = {};      // of the sums, and of any one body: N s, then N m s
    for ( int step = 0 ; step < 3000 ; step++ )
    {
        ChVector3d sum[2] = { ChVector3d( 0, 0, 0 ), ChVector3d( 0, 0, 0 ) };
        system.DoStepDynamics( 1e-3 );
        for ( const auto &body : system.GetBodies() )
        {
            if ( body->IsFixed() ) continue;
            ChVector3d part[2];
            part[0] = body->GetPosDt() * body->GetMass();
            part[1] = body->GetPos().Cross( part[0] ) + body->GetRot().Rotate( body->GetInertia() * body->GetAngVelLocal() );
            for ( int k = 0 ; k < 2 ; k++ )
            {
                sum[k] += part[k];
                most[k] = fmax( most[k], part[k].Length() );
            }
        }
        for ( int k = 0 ; k < 2 ; k++ ) worst[k] = fmax( worst[k], sum[k].Length() );
    }

    bool        ok       = system.GetBodies().size() == 5;       // world, the three, and the belt
    const char *names[2] = { "momentum, N s", "angular momentum, N m s" };
    for ( int k = 0 ; k < 2 ; k++ )
    {
        bool good = most[k] > 1 && worst[k] <= 1e-4 * most[k];
        ok = ok && good;
        printf( "  %-26s largest sum %9.3g, one body's %9.3g%s\n", names[k], worst[k], most[k], good ? "" : "  <-- WRONG" );
    }
    printf( "m11_host: %s\n", ok ? "PASS" : "FAIL" );
    return ok ? 0 : 1;
}
