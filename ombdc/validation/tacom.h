// tacom.h -- what the checks against TACOM report 13337 share (tacom_static, tacom_flat): the
// batch driver's CSV, vectors, and a linear solver. No engine is in it (Unreal.md U32, U33).

#ifndef TACOM_H
#define TACOM_H

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const double PoundForce   = 4.4482216152605;    // N
static const double Inch         = 0.0254;             // m
static const double gravityRatio = 386.1 / 386.08858267716535;       // the models' gravity over the standard one

//////////////////////////////////////////////////////////////////////////////
// The CSV
//////////////////////////////////////////////////////////////////////////////

enum { MAX_COLUMNS = 256 };

inline int CSV_split( char *line, char **fields )
{
    int count = 0;
    for ( char *field = strtok( line, ",\r\n" ) ; field != NULL && count < MAX_COLUMNS ; field = strtok( NULL, ",\r\n" ) ) fields[count++] = field;
    return count;
}

inline int CSV_find( char *const *names, int count, const char *name )
{
    for ( int i = 0 ; i < count ; i++ )
    {
        if ( strcmp( names[i], name ) == 0 ) return i;
    }
    return -1;
}

//////////////////////////////////////////////////////////////////////////////
// Vectors
//////////////////////////////////////////////////////////////////////////////

struct Vec
{
    double x, y, z;
};

inline Vec    operator+( Vec a, Vec b ) { return { a.x + b.x, a.y + b.y, a.z + b.z }; }
inline Vec    operator-( Vec a, Vec b ) { return { a.x - b.x, a.y - b.y, a.z - b.z }; }
inline Vec    operator*( double k, Vec a ) { return { k * a.x, k * a.y, k * a.z }; }
inline double dot( Vec a, Vec b ) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec    cross( Vec a, Vec b ) { return { a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x }; }
inline double length( Vec a ) { return sqrt( dot( a, a ) ); }
inline Vec    unit( Vec a ) { return ( 1 / length( a ) ) * a; }

// v turned by the rotation vector r.
inline Vec turn( Vec r, Vec v )
{
    double angle = length( r );
    if ( angle < 1e-15 ) return v;
    Vec n = ( 1 / angle ) * r;
    return cos( angle ) * v + sin( angle ) * cross( n, v ) + ( ( 1 - cos( angle ) ) * dot( n, v ) ) * n;
}

//////////////////////////////////////////////////////////////////////////////
// Numbers
//////////////////////////////////////////////////////////////////////////////

inline int compare( const void *a, const void *b )
{
    double x = *(const double *)a, y = *(const double *)b;
    return x < y ? -1 : x > y;
}

inline double median( double *values, int count )
{
    if ( count == 0 ) return 0;
    qsort( values, count, sizeof( double ), compare );
    return ( values[ ( count - 1 ) / 2 ] + values[ count / 2 ] ) / 2;
}

// Solve a x = b in place, with pivoting. `a` is n x n, row by row, and `b` becomes x.
inline void solveLinear( int n, double *a, double *b )
{
    for ( int k = 0 ; k < n ; k++ )
    {
        int best = k;
        for ( int i = k + 1 ; i < n ; i++ ) best = fabs( a[i * n + k] ) > fabs( a[best * n + k] ) ? i : best;
        for ( int j = 0 ; j < n ; j++ )
        {
            double keep     = a[k * n + j];
            a[k * n + j]    = a[best * n + j];
            a[best * n + j] = keep;
        }
        double keep = b[k];
        b[k]        = b[best];
        b[best]     = keep;
        for ( int i = k + 1 ; i < n ; i++ )
        {
            double m = a[i * n + k] / a[k * n + k];
            for ( int j = k ; j < n ; j++ ) a[i * n + j] -= m * a[k * n + j];
            b[i] -= m * b[k];
        }
    }
    for ( int k = n - 1 ; k >= 0 ; k-- )
    {
        for ( int j = k + 1 ; j < n ; j++ ) b[k] -= a[k * n + j] * b[j];
        b[k] /= a[k * n + k];
    }
}

#endif
