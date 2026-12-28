// tire_check.h -- what the checks of models with tires share (m11_check, m12_check): the
// run's CSV, the reports, and a tire worked out apart from the back end (Unreal.md U30, U31).
//
// Define CHECK_NAME, the program's name, before including it.

#ifndef TIRE_CHECK_H
#define TIRE_CHECK_H

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <vector>

//////////////////////////////////////////////////////////////////////////////
// The CSV
//////////////////////////////////////////////////////////////////////////////

struct Table
{
    std::vector<char *>              names;
    std::vector<std::vector<double>> columns;
    size_t                           rows;
};

inline bool tryReadTable( const char *path, Table *table )
{
    static char line[16384];
    static char header[16384];
    FILE *in = fopen( path, "r" );
    if ( in == NULL || fgets( header, sizeof( header ), in ) == NULL )
    {
        fprintf( stderr, "%s: can't read %s\n", CHECK_NAME, path );
        return false;
    }
    for ( char *field = strtok( header, ",\r\n" ) ; field != NULL ; field = strtok( NULL, ",\r\n" ) ) table->names.push_back( field );
    table->columns.resize( table->names.size() );
    table->rows = 0;
    while ( fgets( line, sizeof( line ), in ) != NULL )
    {
        char *p = line;
        for ( size_t c = 0 ; c < table->columns.size() ; c++ )
        {
            char *end = NULL;
            table->columns[c].push_back( p != NULL ? strtod( p, &end ) : NAN );
            p = p != NULL ? strchr( p, ',' ) : NULL;
            if ( p != NULL ) p++;
        }
        table->rows++;
    }
    fclose( in );
    return table->rows > 1;
}

inline const std::vector<double> &Table_column( const Table &table, const char *prefix, const char *name )
{
    char whole[256];
    snprintf( whole, sizeof( whole ), "%s%s", prefix, name );
    for ( size_t c = 0 ; c < table.names.size() ; c++ )
    {
        if ( strcmp( table.names[c], whole ) == 0 ) return table.columns[c];
    }
    fprintf( stderr, "%s: the CSV has no %s column\n", CHECK_NAME, whole );
    exit( 2 );
}

//////////////////////////////////////////////////////////////////////////////
// Reporting
//////////////////////////////////////////////////////////////////////////////

inline bool allGood = true;

// `value` against `wanted`, whose difference may be `room`.
inline void expect( const char *what, double value, double wanted, double room )
{
    bool ok = fabs( value - wanted ) <= room;        // false for a NaN
    if ( !ok ) allGood = false;
    printf( "  %-34s %13.6g  wanted %13.6g  off by %9.2g  (room %8.2g)%s\n", what, value, wanted, value - wanted, room, ok ? "" : "  <-- WRONG" );
}

inline void expectBelow( const char *what, double value, double limit )
{
    bool ok = value <= limit;
    if ( !ok ) allGood = false;
    printf( "  %-34s %13.6g  at most %12.6g%s\n", what, value, limit, ok ? "" : "  <-- WRONG" );
}

inline void expectAbove( const char *what, double value, double limit )
{
    bool ok = value >= limit;
    if ( !ok ) allGood = false;
    printf( "  %-34s %13.6g  at least %11.6g%s\n", what, value, limit, ok ? "" : "  <-- WRONG" );
}

//////////////////////////////////////////////////////////////////////////////
// The tire's shape and its patch at rest
//////////////////////////////////////////////////////////////////////////////

struct Tire
{
    double        pressure, radius, width;   // Pa, m
    double        shear[2];                  // N/m3
    double        mu;
    int           points;                    // of the profile, or 0 for the round one
    const double *y;
    const double *drop;
};

inline double Tire_radiusAt( const Tire &tire, double y )
{
    if ( tire.points == 0 )
    {
        double r = tire.width / 2;
        return tire.radius - r + sqrt( r * r - y * y );
    }
    for ( int i = 1 ; i < tire.points ; i++ )
    {
        if ( y > tire.y[i] ) continue;
        double f = ( y - tire.y[i - 1] ) / ( tire.y[i] - tire.y[i - 1] );
        return tire.radius - ( tire.drop[i - 1] * ( 1 - f ) + tire.drop[i] * f );
    }
    return tire.radius - tire.drop[tire.points - 1];
}

// Half the length of the strip at y, for a center at `height` over the ground and
// a camber angle. The ground is that far below the axis in the wheel's own plane.
inline double Tire_half( const Tire &tire, double y, double height, double camber )
{
    double r = Tire_radiusAt( tire, y );
    double d = ( height + y * sin( camber ) ) / cos( camber );
    return r > d ? sqrt( r * r - d * d ) : 0;
}

struct Rest
{
    double load, tilting;                    // N, and N m about x
    double length, width, area;
};

inline Rest Tire_rest( const Tire &tire, double height, double camber, int strips = 200000 )
{
    Rest      rest   = {};
    double    dy     = tire.width / strips;
    for ( int j = 0 ; j < strips ; j++ )
    {
        double y = -tire.width / 2 + ( j + 0.5 ) * dy;
        double a = Tire_half( tire, y, height, camber );
        if ( a == 0 ) continue;
        double area = 2 * a * dy / cos( camber );
        rest.area    += area;
        rest.width   += dy / cos( camber );
        rest.length   = fmax( rest.length, 2 * a );
        rest.load    += tire.pressure * area;
        rest.tilting += tire.pressure * area * y / cos( camber );
    }
    return rest;
}

// The center's height at which the tire carries `load`.
inline double Tire_heightUnder( const Tire &tire, double load, double camber )
{
    double low = tire.radius / 2, high = tire.radius;
    for ( int i = 0 ; i < 40 ; i++ )
    {
        double middle = ( low + high ) / 2;
        if ( Tire_rest( tire, middle, camber ).load > load ) low = middle;
        else high = middle;
    }
    return ( low + high ) / 2;
}

inline double Tire_rolling( const Tire &tire, double height )
{
    return tire.radius - ( tire.radius - height ) / 3;       // D238
}

//////////////////////////////////////////////////////////////////////////////
// Bristles
//////////////////////////////////////////////////////////////////////////////

// Coulomb friction: past its limit a bristle's stress falls along its own direction,
// and the bends follow, whose stiffnesses differ. Found by bisection.
inline bool Bristle_slide( const Tire &tire, double limit, double *ex, double *ey )
{
    double tx = tire.shear[0] * *ex, ty = tire.shear[1] * *ey;
    if ( sqrt( tx * tx + ty * ty ) <= limit ) return false;
    if ( limit <= 0 )
    {
        *ex = *ey = 0;
        return true;
    }
    double low = 0, high = 1;                // of s, the distance slid over the stress
    double k   = fmin( tire.shear[0], tire.shear[1] );
    high = sqrt( tx * tx + ty * ty ) / ( limit * k );
    for ( int i = 0 ; i < 60 && high - low > 1e-14 * high ; i++ )
    {
        double s  = ( low + high ) / 2;
        double px = tx / ( 1 + s * tire.shear[0] ), py = ty / ( 1 + s * tire.shear[1] );
        if ( sqrt( px * px + py * py ) > limit ) low = s;
        else high = s;
    }
    *ex /= 1 + high * tire.shear[0];
    *ey /= 1 + high * tire.shear[1];
    return true;
}

struct Forces
{
    double fx, fy, fz, mz, sliding, area;
};

// A tire rolling steadily at (vx, vy) in its own axes. Each bristle's root moves at
// (vx - spin rolling, vy + spin sin(camber) x) over the ground, from the front to the rear.
// On a curve the whole tire also turns about the ground's normal, at `yaw`.
inline Forces Tire_steady( const Tire &tire, double height, double camber, double vx, double vy, double spin, double yaw = 0 )
{
    const int strips = 300, steps = 3000;
    Forces    f      = {};
    double    back   = spin * Tire_rolling( tire, height / cos( camber ) );
    double    dy     = tire.width / strips;
    for ( int j = 0 ; j < strips ; j++ )
    {
        double y = -tire.width / 2 + ( j + 0.5 ) * dy;
        double a = Tire_half( tire, y, height, camber );
        if ( a == 0 ) continue;
        double side = y / cos( camber );
        double dx   = 2 * a / steps;
        double cell = dx * dy / cos( camber );
        double dt   = back != 0 ? dx / back : 1;             // locked, a bristle has for ever, and slides
        double ex = 0, ey = 0;
        for ( int i = 0 ; i < steps ; i++ )
        {
            double x = a - ( i + 0.5 ) * dx;
            double u = x / a;
            ex += ( vx - back - yaw * side ) * dt;
            ey += ( vy + ( spin * sin( camber ) + yaw ) * x ) * dt;
            if ( Bristle_slide( tire, tire.mu * 1.5 * tire.pressure * ( 1 - u * u ), &ex, &ey ) ) f.sliding += cell;
            double px = -tire.shear[0] * ex * cell, py = -tire.shear[1] * ey * cell;
            f.fx   += px;
            f.fy   += py;
            f.mz   += x * py - side * px;
            f.fz   += tire.pressure * cell;
            f.area += cell;
        }
    }
    return f;
}

#endif
