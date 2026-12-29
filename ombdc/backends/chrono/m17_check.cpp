// m17_check.cpp -- milestone M17 (Unreal.md U36): runs of m17_host compared.
//
//     --close <a.csv> <b.csv> <limit>      two runs' outputs, each column's difference over its largest value
//     --same <a.csv> <b.csv>               two files, byte for byte: the last line is the final state to 17 digits
//     --swing <file.csv>                   m17_redundant.ombd's seat, against a separate integration
//
// Exit status: 0 if all is well, 1 if not.

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string>
#include <string.h>
#include <vector>

typedef std::vector<std::vector<double>> Rows;

static std::string tryRead( const char *path )
{
    std::string text;
    FILE       *file = fopen( path, "rb" );
    if ( file == NULL ) return text;
    char   part[65536];
    size_t got;
    while ( ( got = fread( part, 1, sizeof( part ), file ) ) > 0 ) text.append( part, got );
    fclose( file );
    return text;
}

// The rows of numbers, without the final state. `whole` is false if that isn't there: the run stopped early.
static Rows rowsOf( const char *path, bool *whole )
{
    Rows        rows;
    std::string text = tryRead( path );
    *whole = false;
    for ( size_t at = 0 ; at < text.size() ; )
    {
        size_t      end  = text.find( '\n', at );
        std::string line = text.substr( at, end == std::string::npos ? end : end - at );
        at = end == std::string::npos ? text.size() : end + 1;
        if ( line.compare( 0, 5, "state" ) == 0 )
        {
            *whole = true;
            continue;
        }
        std::vector<double> row;
        for ( const char *c = line.c_str() ; *c != '\0' ; )
        {
            char *next;
            double value = strtod( c, &next );
            if ( next == c ) break;                    // the end of the line
            row.push_back( value );
            c = *next == ',' ? next + 1 : next;
        }
        rows.push_back( row );
    }
    return rows;
}

static bool close( const char *pathA, const char *pathB, double limit )
{
    bool wholeA, wholeB;
    Rows a = rowsOf( pathA, &wholeA ), b = rowsOf( pathB, &wholeB );
    if ( !wholeA || !wholeB || a.size() != b.size() || a.size() < 10 || a[0].size() != b[0].size() || a[0].size() < 2 )
    {
        printf( "  %s and %s: missing, short or unlike\n", pathA, pathB );
        return false;
    }
    double worst = 0;
    size_t where = 0;
    for ( size_t c = 0 ; c < a[0].size() ; c++ )
    {
        double size = 0, off = 0;
        for ( size_t r = 0 ; r < a.size() ; r++ )
        {
            size = fmax( size, fabs( a[r][c] ) );
            double one = fabs( a[r][c] - b[r][c] );
            off = one <= off ? off : one;              // keeps a NaN
        }
        double part = off / fmax( size, 1e-6 );
        if ( !( part <= worst ) )
        {
            worst = part;
            where = c;
        }
    }
    bool ok = worst <= limit;
    printf( "  %zu rows of %zu outputs: worst difference %.2g of a column's largest (output %zu; limit %g) %s\n", a.size(), a[0].size() - 1, worst, where, limit,
            ok ? "ok" : "<-- WRONG" );
    return ok;
}

static bool same( const char *pathA, const char *pathB )
{
    std::string a = tryRead( pathA ), b = tryRead( pathB );
    bool        ok = a.find( "\nstate," ) != std::string::npos && a == b;
    printf( "  the same run twice: %zu bytes, %s\n", a.size(), ok ? "the same, final state and all" : "NOT the same  <-- WRONG" );
    return ok;
}

// The arms, 2 kg each and 1 m long with their centers at the middle, and a seat of 5 kg that never turns:
// ( 2 ( I + m / 4 ) + M ) q'' = -( m + M ) g sin q, q from straight down.
static double swingRate( double q ) { return -( 2.0 + 5.0 ) * 9.81 * sin( q ) / ( 2 * ( 0.2 + 2.0 / 4 ) + 5.0 ); }

static bool swing( const char *path )
{
    bool whole;
    Rows rows = rowsOf( path, &whole );
    if ( !whole || rows.size() < 100 || rows[0].size() != 4 )
    {
        printf( "  %s: missing or short\n", path );
        return false;
    }
    const double h = 1e-4;
    double       q = atan2( 0.6, 0.8 ), w = 0, worst = 0, side = 0;
    long long    done = 0;
    for ( const std::vector<double> &row : rows )
    {
        for ( ; done < (long long)( row[0] / h + 0.5 ) ; done++ )
        {
            double k1 = w,                 l1 = swingRate( q );
            double k2 = w + 0.5 * h * l1,  l2 = swingRate( q + 0.5 * h * k1 );
            double k3 = w + 0.5 * h * l2,  l3 = swingRate( q + 0.5 * h * k2 );
            double k4 = w + h * l3,        l4 = swingRate( q + h * k3 );
            q += h / 6 * ( k1 + 2 * k2 + 2 * k3 + k4 );
            w += h / 6 * ( l1 + 2 * l2 + 2 * l3 + l4 );
        }
        double off = hypot( row[1] - sin( q ), row[3] - ( 0.9 - cos( q ) ) );
        worst = off <= worst ? worst : off;
        side  = fabs( row[2] ) <= side ? side : fabs( row[2] );
    }
    bool ok = worst <= 1e-4 && side <= 1e-9;
    printf( "  the swing: %.2g m from its separate integration at worst (limit 1e-4), %.2g m sideways (limit 1e-9) %s\n", worst, side, ok ? "ok" : "<-- WRONG" );
    return ok;
}

int main( int count, char **args )
{
    std::string mode = count > 1 ? args[1] : "";
    bool        ok   = false;
    if ( mode == "--close" && count == 5 )      ok = close( args[2], args[3], atof( args[4] ) );
    else if ( mode == "--same" && count == 4 )  ok = same( args[2], args[3] );
    else if ( mode == "--swing" && count == 3 ) ok = swing( args[2] );
    else printf( "m17_check: see m17_check.cpp for how to call it\n" );
    printf( "m17_check: %s\n", ok ? "PASS" : "FAIL" );
    return ok ? 0 : 1;
}
