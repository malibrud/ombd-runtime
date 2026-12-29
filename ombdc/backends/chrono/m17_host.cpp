// m17_host.cpp -- milestone M17 (Unreal.md U36): the speed of the Chrono back end's code.
//
// A host over the generated engine layer, for whichever model HOST_MODEL names. m17.bat sets it
// through CL, and builds this with build_model.bat's `host` option.
//
//     --run new|old <h> <horizon> <file.csv>   run it, and write every output at each 20 ms, then the
//                                              whole final state. Print how long its steps took
//     --speed <times>                          the first 0.4 s with each solver: `new` must be this
//                                              many times faster than `old`
//     --slopes <h> <horizon> <limit>           the slopes that each tire's tread gives the solver,
//                                              against differences, at 12 instants
//     --solver                                 the solver alone, on small matrices
//     --counts <h> <horizon> <fallbacks>       fallbacks: `none`, or `all`
//
// `new` is the solver that configureSolver() sets. `old` is Chrono's SparseQR, which it set before U36.
//
// Exit status: 0 if all is well, 1 if not.

#define HOST_STRING_( x ) #x
#define HOST_STRING( x ) HOST_STRING_( x )
#define HOST_PASTE_( a, b ) a##b
#define HOST_PASTE( a, b ) HOST_PASTE_( a, b )
#include HOST_STRING( HOST_PASTE( HOST_MODEL, _chrono.h ) )

#include <algorithm>
#include <chrono>
#include <math.h>
#include <memory>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <string>
#include <typeinfo>
#include <vector>

#include "chrono/physics/ChLoad.h"
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChDirectSolverLS.h"

using namespace chrono;

// A model with controllers has a step() of its own (U28), found by its Model.
template <typename M>
static auto advance( ChSystem &system, M *model, double h, int ) -> decltype( step( system, model, h ), void() ) { step( system, model, h ); }
template <typename M>
static void advance( ChSystem &system, M *, double h, long ) { system.DoStepDynamics( h ); }

struct Host
{
    ChSystemNSC       system;
    HOST_MODEL::Model model;

    explicit Host( bool old )
    {
        HOST_MODEL::build( system, &model );
        HOST_MODEL::configureSolver( system );
        if ( old ) system.SetSolver( chrono_types::make_shared<ChSolverSparseQR>() );
        HOST_MODEL::start( system );
    }

    // One step, and how long it took, ms.
    double take( double h )
    {
        auto from = std::chrono::steady_clock::now();
        advance( system, &model, h, 0 );
        return std::chrono::duration<double, std::milli>( std::chrono::steady_clock::now() - from ).count();
    }
};

static int Host_run( bool old, double h, double horizon, const char *path )
{
    Host  host( old );
    FILE *file = fopen( path, "w" );
    if ( file == NULL ) return 1;
    int                 steps = (int)( horizon / h + 0.5 ), every = (int)( 0.02 / h + 0.5 );
    std::vector<double> times, values( HOST_MODEL::outputCount + 1 );
    for ( int i = 1 ; i <= steps ; i++ )
    {
        times.push_back( host.take( h ) );
        if ( i % every != 0 ) continue;
        HOST_MODEL::outputs( &host.model, host.system.GetChTime(), values.data() );
        fprintf( file, "%.17g", host.system.GetChTime() );
        for ( int k = 0 ; k < HOST_MODEL::outputCount ; k++ ) fprintf( file, ",%.17g", values[k] );
        fprintf( file, "\n" );
    }
    ChState      x( host.system.GetNumCoordsPosLevel(), &host.system );
    ChStateDelta v( host.system.GetNumCoordsVelLevel(), &host.system );
    double       t;
    host.system.StateGather( x, v, t );
    fprintf( file, "state" );
    for ( int i = 0 ; i < x.size() ; i++ ) fprintf( file, ",%.17g", x( i ) );
    for ( int i = 0 ; i < v.size() ; i++ ) fprintf( file, ",%.17g", v( i ) );
    fprintf( file, "\n" );
    fclose( file );

    double sum = 0;
    int    late = 0;
    for ( double ms : times )
    {
        sum  += ms;
        late += ms > 1000 * h ? 1 : 0;
    }
    size_t slowest = std::max_element( times.begin(), times.end() ) - times.begin();
    double first   = times[0];                         // it finds the solver's order, and is over before a drive begins
    std::sort( times.begin(), times.end() );
    auto at = [&]( double part ) { return times[(size_t)( part * ( times.size() - 1 ) )]; };
    HOST_MODEL::SolverCounts counts = HOST_MODEL::solverCounts( host.system );
    printf( "%-12s %s, %g ms steps: mean %.3f ms, median %.3f, p99 %.3f, p99.9 %.3f, slowest %.3f at %.3f s, the first %.3f; %d of %d ran over; %lld orders, %lld fallbacks\n",
            HOST_STRING( HOST_MODEL ), old ? "old" : "new", 1000 * h, sum / steps, at( 0.5 ), at( 0.99 ), at( 0.999 ), times.back(), ( slowest + 1 ) * h, first, late, steps,
            counts.orders, counts.fallbacks );
    return 0;
}

static int Host_speed( double wanted )
{
    double mean[2];
    for ( int old = 0 ; old < 2 ; old++ )
    {
        Host   host( old != 0 );
        double sum = 0;
        for ( int i = 0 ; i < 400 ; i++ ) sum += host.take( 1e-3 );
        mean[old] = sum / 400;
    }
    bool ok = mean[1] >= wanted * mean[0];
    printf( "%-12s %.3f ms a step, and %.2f with the old solver: %.1f times faster, of %g or more%s\nm17_speed: %s\n", HOST_STRING( HOST_MODEL ), mean[0], mean[1],
            mean[1] / mean[0], wanted, ok ? "" : "  <-- WRONG", ok ? "PASS" : "FAIL" );
    return ok ? 0 : 1;
}

// Every load's K, for a tread, is minus the slopes of its forces against each body's six
// steps. Move the bodies one at a time, each way, and see. A bristle that is just about to
// slide has one slope one way and another the other way, and either will do, or one between:
// a slope is off by how far it lies outside the two. Each block of nine, forces or moments
// against displacements or turns, is judged on the largest of its kind, as the units differ.
static int Host_slopes( double h, double horizon, double limit )
{
    const double move = 1e-7;
    Host         host( false );
    int          steps = (int)( horizon / h + 0.5 ), checked = 0, sliding = 0;
    std::vector<double> errors;
    for ( int i = 1 ; i <= steps ; i++ )
    {
        host.take( h );
        if ( i % ( steps / 12 ) != 0 ) continue;
        double t = host.system.GetChTime();
        for ( const auto &item : host.system.GetOtherPhysicsItems() )
        {
            auto all = std::dynamic_pointer_cast<ChLoadContainer>( item );
            if ( !all ) continue;
            for ( const auto &one : all->GetLoadList() )
            {
                auto load = std::dynamic_pointer_cast<ChLoadCustomMultiple>( one );
                if ( !load || std::string( typeid( *load ).name() ).find( "TreadLoad" ) == std::string::npos ) continue;
                load->Update( t, UpdateFlags::UPDATE_ALL );
                load->LoadKRMMatrices( 1, 0, 0 );
                ChMatrixDynamic<> given = load->GetJacobians()->K, off = given, found = given;
                ChVectorDynamic<> here  = load->GetQ();
                for ( size_t b = 0 ; b < load->loadables.size() ; b++ )
                {
                    auto          body = std::dynamic_pointer_cast<ChBody>( load->loadables[b] );
                    ChVector3d    p    = body->GetPos();
                    ChQuaterniond q    = body->GetRot();
                    for ( int k = 0 ; k < 6 ; k++ )
                    {
                        ChVectorDynamic<> force[2];
                        for ( int s = 0 ; s < 2 ; s++ )
                        {
                            ChVector3d    step( 0, 0, 0 );
                            ChQuaterniond turn;
                            step[k % 3] = s == 0 ? -move : move;
                            turn.SetFromRotVec( step );
                            if ( k < 3 ) body->SetPos( p + step );
                            else         body->SetRot( q * turn );
                            load->Update( t, UpdateFlags::UPDATE_ALL );
                            force[s] = load->GetQ();
                            body->SetPos( p );
                            body->SetRot( q );
                        }
                        for ( int r = 0 ; r < given.rows() ; r++ )
                        {
                            double left = ( force[0]( r ) - here( r ) ) / move, right = ( here( r ) - force[1]( r ) ) / move, k0 = given( r, 6 * b + k );
                            off( r, 6 * b + k )   = fmax( 0, fmax( fmin( left, right ) - k0, k0 - fmax( left, right ) ) );
                            found( r, 6 * b + k ) = fmax( fabs( left ), fabs( right ) );
                        }
                    }
                }
                load->Update( t, UpdateFlags::UPDATE_ALL );
                if ( found.isZero() && given.isZero() ) continue;        // in the air
                double sizes[2][2] = {}, worst = 0;
                for ( int r = 0 ; r < found.rows() ; r++ )
                {
                    for ( int c = 0 ; c < found.cols() ; c++ ) sizes[r / 3 % 2][c / 3 % 2] = fmax( sizes[r / 3 % 2][c / 3 % 2], found( r, c ) );
                }
                for ( int r = 0 ; r < found.rows() ; r++ )
                {
                    for ( int c = 0 ; c < found.cols() ; c++ ) worst = fmax( worst, off( r, c ) / sizes[r / 3 % 2][c / 3 % 2] );
                }
                errors.push_back( worst );
                checked++;
                sliding += worst > 1e-4 ? 1 : 0;
            }
        }
    }
    std::sort( errors.begin(), errors.end() );
    double median = errors.empty() ? 1 : errors[errors.size() / 2], worst = errors.empty() ? 1 : errors.back();
    bool   ok     = checked >= 12 && median <= 1e-5 && worst <= limit;
    printf( "%-12s %d treads' slopes: off by %.2g at the median, %.2g at worst (limit %g), and by over 1e-4 in %d%s\nm17_slopes: %s\n", HOST_STRING( HOST_MODEL ), checked, median, worst,
            limit, sliding, ok ? "" : "  <-- WRONG", ok ? "PASS" : "FAIL" );
    return ok ? 0 : 1;
}

static int Host_counts( double h, double horizon, bool all )
{
    Host      host( false );
    long long solves = 0;
    for ( int i = 0 ; i < (int)( horizon / h + 0.5 ) ; i++ ) host.take( h );
    solves = std::dynamic_pointer_cast<ChDirectSolverLS>( host.system.GetSolver() )->GetNumSetupCalls();
    HOST_MODEL::SolverCounts counts = HOST_MODEL::solverCounts( host.system );
    bool ok = all ? counts.fallbacks == solves && counts.orders <= 10 + solves / 60 : counts.fallbacks == 0 && counts.orders >= 1 && counts.orders <= 5;
    printf( "%-12s %lld factorizations: %lld orders, %lld fallbacks%s\nm17_counts: %s\n", HOST_STRING( HOST_MODEL ), solves, counts.orders, counts.fallbacks, ok ? "" : "  <-- WRONG",
            ok ? "PASS" : "FAIL" );
    return ok ? 0 : 1;
}

// The solver on matrices of its own: `size` blocks of [ a b ; c d ], the blocks coupled in a chain.
static ChSparseMatrix Host_blocks( int size, double a, double b, double c, double d, double link )
{
    std::vector<Eigen::Triplet<double>> entries;
    for ( int i = 0 ; i < size ; i++ )
    {
        entries.push_back( { 2 * i, 2 * i, a } );
        entries.push_back( { 2 * i, 2 * i + 1, b } );
        entries.push_back( { 2 * i + 1, 2 * i, c } );
        entries.push_back( { 2 * i + 1, 2 * i + 1, d } );
        if ( i > 0 ) entries.push_back( { 2 * i, 2 * i - 2, link } );
    }
    ChSparseMatrix m( 2 * size, 2 * size );
    m.setFromTriplets( entries.begin(), entries.end() );
    return m;
}

// `size` cycles of six: `a` down the diagonal, and about `b` from each to the next. Eliminated
// down a small diagonal, each step looks sound, but the rounding grows by 1 / a each time.
static ChSparseMatrix Host_cycles( int size, double a, double b )
{
    std::vector<Eigen::Triplet<double>> entries;
    for ( int i = 0 ; i < 6 * size ; i++ )
    {
        entries.push_back( { i, i, a } );
        entries.push_back( { i % 6 == 5 ? i - 5 : i + 1, i, b * ( 1 + 0.3 * sin( i ) ) } );
    }
    ChSparseMatrix m( 6 * size, 6 * size );
    m.setFromTriplets( entries.begin(), entries.end() );
    return m;
}

static int Host_solver( void )
{
    Host host( false );
    auto solver = std::dynamic_pointer_cast<ChDirectSolverLS>( host.system.GetSolver() );
    bool ok     = true;
    auto solve  = [&]( const char *what, const ChSparseMatrix &m, int orders, int fallbacks )
    {
        HOST_MODEL::SolverCounts before = HOST_MODEL::solverCounts( host.system );
        ChVectorDynamic<>        x( m.rows() );
        for ( int i = 0 ; i < x.size() ; i++ ) x( i ) = 1 + i % 7;
        ChVectorDynamic<> right = m * x;                          // so there is a solution, even of a singular one
        solver->A() = m;
        solver->A().makeCompressed();
        solver->b() = right;
        solver->x().setZero( m.rows() );
        solver->SetupCurrent();
        solver->SolveCurrent();
        HOST_MODEL::SolverCounts after = HOST_MODEL::solverCounts( host.system );
        double left = ( m * solver->x() - right ).norm() / right.norm();
        int    o = (int)( after.orders - before.orders ), f = (int)( after.fallbacks - before.fallbacks );
        bool   good = left <= 1e-10 && o == orders && f == fallbacks;
        ok = ok && good;
        printf( "  %-46s left over %8.2g, %d new orders, %d fallbacks%s\n", what, left, o, f, good ? "" : "  <-- WRONG" );
    };
    solve( "a new matrix", Host_blocks( 20, 3, 0, 0, 2, 0.5 ), 1, 0 );
    solve( "other numbers in its places", Host_blocks( 20, 4, 1, 0.5, -2, -0.25 ), 0, 0 );
    solve( "its pivots gone to zero", Host_blocks( 20, 0, 1, 2, 0, 0.5 ), 1, 0 );
    solve( "as many entries, in other places", Host_blocks( 20, 3, 1, 1, 2, 0.5 ).transpose(), 1, 0 );
    solve( "and back", Host_blocks( 20, 3, 1, 1, 2, 0.5 ), 1, 0 );
    solve( "rows of very different sizes", Host_blocks( 20, 2e9, 1e9, 1e-9, 3e-9, 5e8 ), 0, 0 );
    solve( "another pattern", Host_blocks( 25, 3, 1, 1, 2, 0.5 ), 1, 0 );
    solve( "a third pattern", Host_cycles( 10, 3, 0.01 ), 1, 0 );
    solve( "small pivots, and an answer that is wrong", Host_cycles( 10, 1e-6, 1 ), 1, 0 );
    solve( "a singular one", Host_blocks( 25, 1, 1, 1, 1, 0 ), 1, 1 );
    solve( "it again: no search in vain", Host_blocks( 25, 1, 1, 1, 1, 0 ), 0, 1 );
    solve( "it again: a search", Host_blocks( 25, 1, 1, 1, 1, 0 ), 1, 1 );
    solve( "a sound one, before the next search", Host_blocks( 25, 3, 1, 1, 2, 0 ), 0, 1 );
    solve( "another pattern", Host_blocks( 20, 3, 1, 1, 2, 0.5 ), 1, 0 );
    printf( "m17_solver: %s\n", ok ? "PASS" : "FAIL" );
    return ok ? 0 : 1;
}

int main( int count, char **args )
{
    std::string mode = count > 1 ? args[1] : "";
    if ( mode == "--run" && count == 6 )    return Host_run( strcmp( args[2], "old" ) == 0, atof( args[3] ), atof( args[4] ), args[5] );
    if ( mode == "--speed" && count == 3 )  return Host_speed( atof( args[2] ) );
    if ( mode == "--slopes" && count == 5 ) return Host_slopes( atof( args[2] ), atof( args[3] ), atof( args[4] ) );
    if ( mode == "--counts" && count == 5 ) return Host_counts( atof( args[2] ), atof( args[3] ), strcmp( args[4], "all" ) == 0 );
    if ( mode == "--solver" )               return Host_solver();
    printf( "m17_host: see m17_host.cpp for how to call it\n" );
    return 2;
}
