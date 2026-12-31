// m18_host.cpp -- milestone M18 (Unreal.md U38): the momentum of m18_free.ombd.
//
// A host of its own over the generated engine layer, with no adapter. A model with basic tires is
// stepped with its own step(), which works out the tires' forces after each of Chrono's. Nothing
// outside acts on the model, so the momentum of all its bodies stays zero, linear and angular, at
// every step. build_model.bat builds it with its `host` option.
//
// Exit status: 0 if it does, 1 if not.

#include "m18_free_chrono.h"

#include <math.h>
#include <stdio.h>

#include "chrono/physics/ChSystemNSC.h"

using namespace chrono;

int main()
{
    ChSystemNSC     system;
    m18_free::Model model;
    m18_free::build( system, &model );
    m18_free::configureSolver( system );
    m18_free::start( system );

    double worst[2] = {}, most[2] = {};      // of the sums, and of any one body: N s, then N m s
    for ( int step = 0 ; step < 3000 ; step++ )
    {
        ChVector3d sum[2] = { ChVector3d( 0, 0, 0 ), ChVector3d( 0, 0, 0 ) };
        m18_free::step( system, &model, 1e-3 );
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

    bool        ok       = system.GetBodies().size() == 4;       // world, and the three
    const char *names[2] = { "momentum, N s", "angular momentum, N m s" };
    for ( int k = 0 ; k < 2 ; k++ )
    {
        bool good = most[k] > 1 && worst[k] <= 1e-4 * most[k];
        ok = ok && good;
        printf( "  %-26s largest sum %9.3g, one body's %9.3g%s\n", names[k], worst[k], most[k], good ? "" : "  <-- WRONG" );
    }
    printf( "m18_host: %s\n", ok ? "PASS" : "FAIL" );
    return ok ? 0 : 1;
}
