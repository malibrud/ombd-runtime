// main.cpp -- the ombdc driver.
//
//     ombdc --tokens file.ombd       lex the file and print one token per line
//     ombdc --ast file.ombd          parse the file and print its syntax tree
//     ombdc --names file.ombd ...    load the files as one model and print its names
//     ombdc --types file.ombd ...    load and type-check them, and print every value's type
//     ombdc --assembly file.ombd ... load and check them through §3.7, and print the links
//     ombdc --ir file.ombd ...       lower them to the IR and print it (Unreal.md U17-U19)
//     ombdc --backend chrono [--adapter] [-o dir] file.ombd ...
//                                    write the Chrono engine layer, <model>_chrono.h and
//                                    <model>_chrono.cpp, and with --adapter its OMBD adapter,
//                                    <model>_ombd.cpp (Unreal.md U20, U22): into dir, or to
//                                    stdout, each after a "//// <name>" line
//
// Exit status: 0 on success, 1 on an error in a file, 2 on bad arguments.

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif

#include "file.h"
#include "lexer.h"
#include "parser.h"
#include "resolve.h"
#include "types.h"
#include "assembly.h"
#include "ir.h"
#include "../backends/chrono/chrono_backend.h"

static void printUsage( void )
{
    fprintf( stderr, "usage: ombdc --tokens file.ombd\n"
                     "       ombdc --ast file.ombd\n"
                     "       ombdc --names file.ombd ...\n"
                     "       ombdc --types file.ombd ...\n"
                     "       ombdc --assembly file.ombd ...\n"
                     "       ombdc --ir file.ombd ...\n"
                     "       ombdc --backend chrono [--adapter] [-o dir] file.ombd ...\n" );
}

// Write a dump to stdout as-is.
static void writeDump( const char *dump, uint32_t size )
{
#ifdef _WIN32
    // Write \n, not \r\n, so a redirected dump matches the golden files byte
    // for byte.
    _setmode( _fileno( stdout ), _O_BINARY );
#endif
    fwrite( dump, 1, size, stdout );
}

static char *allocateDump( uint32_t size )
{
    char *dump = (char *)malloc( (size_t)size + 1 );
    if ( dump == NULL )
    {
        fprintf( stderr, "ombdc: out of memory\n" );
        exit( 1 );
    }
    return dump;
}

// Read and lex one file.
static bool tryLexFile( const char *path, Source *source, TokenArray *tokens )
{
    if ( !tryReadFile( path, source ) ) return false;

    LexError error;
    if ( !tryLex( source, tokens, &error ) )
    {
        LexError_print( source, &error );
        Source_free( source );
        return false;
    }
    return true;
}

// Read, lex and parse one file.
static bool tryParseFile( const char *path, Source *source, TokenArray *tokens, Ast *ast )
{
    if ( !tryLexFile( path, source, tokens ) ) return false;

    ParseError error;
    if ( !tryParse( source, tokens, ast, &error ) )
    {
        ParseError_print( source, &error );
        TokenArray_free( tokens );
        Source_free( source );
        return false;
    }
    return true;
}

static int printTokens( const char *path )
{
    Source     source;
    TokenArray tokens;
    if ( !tryLexFile( path, &source, &tokens ) ) return 1;

    uint32_t size = TokenArray_format( &tokens, source.text, NULL, 0 );
    char    *dump = allocateDump( size );
    TokenArray_format( &tokens, source.text, dump, size + 1 );
    writeDump( dump, size );

    free( dump );
    TokenArray_free( &tokens );
    Source_free( &source );
    return 0;
}

static int printAst( const char *path )
{
    Source     source;
    TokenArray tokens;
    Ast        ast;
    if ( !tryParseFile( path, &source, &tokens, &ast ) ) return 1;

    uint32_t size = Ast_format( &ast, &tokens, source.text, NULL, 0 );
    char    *dump = allocateDump( size );
    Ast_format( &ast, &tokens, source.text, dump, size + 1 );
    writeDump( dump, size );

    free( dump );
    Ast_free( &ast );
    TokenArray_free( &tokens );
    Source_free( &source );
    return 0;
}

// How far printModel takes a model, and so which dump it prints.
enum ModelStage
{
    STAGE_NAMES,                 // tryLoadModel
    STAGE_TYPES,                 // then tryCheckTypes
    STAGE_ASSEMBLY,              // then tryCheckAssembly
    STAGE_IR,                    // then tryLowerModel
    STAGE_CHRONO,                // then tryCheckChrono, and write the Chrono back end's files
};

// The files' names without their folders, joined by ", ": what the Chrono
// back end's comments cite.
static void joinBasenames( char **paths, uint32_t count, char *buffer, uint32_t size )
{
    uint32_t used = 0;
    buffer[0] = '\0';
    for ( uint32_t i = 0 ; i < count && used < size ; i++ )
    {
        const char *name = paths[i];
        for ( const char *c = paths[i] ; *c != '\0' ; c++ )
        {
            if ( *c == '/' || *c == '\\' || *c == ':' ) name = c + 1;
        }
        int n = snprintf( buffer + used, size - used, "%s%s", i > 0 ? ", " : "", name );
        if ( n > 0 ) used += (uint32_t)n;
    }
}

// Write the Chrono back end's files for a checked IR: each into `outDir`,
// or all of them to stdout if it's NULL.
static int writeChrono( const IrModel *ir, char **paths, uint32_t count, bool adapter, const char *outDir )
{
    char sources[512];
    joinBasenames( paths, count, sources, sizeof( sources ) );

    if ( outDir == NULL )
    {
        uint32_t size = IrModel_formatChronoAll( ir, sources, adapter, NULL, 0 );
        char    *dump = allocateDump( size );
        IrModel_formatChronoAll( ir, sources, adapter, dump, size + 1 );
        writeDump( dump, size );
        free( dump );
        return 0;
    }

    int status = 0;
    for ( uint32_t f = 0 ; f < (uint32_t)( adapter ? CHRONO_FILE_COUNT : CHRONO_FILE_ADAPTER ) && status == 0 ; f++ )
    {
        char name[256];
        char path[1024];
        IrModel_chronoFileName( ir, (ChronoFile)f, name, sizeof( name ) );
        snprintf( path, sizeof( path ), "%s/%s", outDir, name );

        uint32_t size = IrModel_formatChrono( ir, sources, (ChronoFile)f, NULL, 0 );
        char    *dump = allocateDump( size );
        IrModel_formatChrono( ir, sources, (ChronoFile)f, dump, size + 1 );

        FILE *out = fopen( path, "wb" );
        if ( out == NULL || fwrite( dump, 1, size, out ) != size )
        {
            fprintf( stderr, "ombdc: can't write %s\n", path );
            status = 1;
        }
        if ( out != NULL ) fclose( out );
        free( dump );
    }
    return status;
}

// Load the files as one model, run the stages up to `stage`, and print the
// dump of the last one. The Chrono back end writes its files into `outDir`
// if it isn't NULL, and its adapter too if `adapter`.
static int printModel( char **paths, uint32_t count, ModelStage stage, const char *outDir, bool adapter )
{
    Unit *units = (Unit *)calloc( count, sizeof( Unit ) );
    if ( units == NULL )
    {
        fprintf( stderr, "ombdc: out of memory\n" );
        return 1;
    }

    for ( uint32_t i = 0 ; i < count ; i++ )
    {
        if ( !tryParseFile( paths[i], &units[i].source, &units[i].tokens, &units[i].ast ) ) return 1;
    }

    Model     model;
    LoadError error;
    if ( !tryLoadModel( units, count, &model, &error ) )
    {
        LoadError_print( units, &error );
        return 1;
    }
    if ( stage >= STAGE_TYPES && !tryCheckTypes( &model, &error ) )
    {
        LoadError_print( units, &error );
        return 1;
    }
    if ( stage >= STAGE_ASSEMBLY && !tryCheckAssembly( &model, &error ) )
    {
        LoadError_print( units, &error );
        return 1;
    }

    IrModel ir = {};
    if ( stage >= STAGE_IR && !tryLowerModel( &model, &ir, &error ) )
    {
        LoadError_print( units, &error );
        return 1;
    }

    if ( stage >= STAGE_IR )                                     // on stderr, apart from what is asked for
    {
        uint32_t size  = IrModel_formatNotes( &ir, NULL, 0 );
        char    *notes = allocateDump( size );
        IrModel_formatNotes( &ir, notes, size + 1 );
        if ( size > 0 ) fprintf( stderr, "ombdc: %s", notes );
        free( notes );
    }

    BackendError backendError;
    if ( stage == STAGE_CHRONO && !tryCheckChrono( &ir, &backendError ) )
    {
        fprintf( stderr, "ombdc: chrono back end: %s\n", backendError.message );
        return 1;
    }

    int status = 0;
    if ( stage == STAGE_CHRONO )
    {
        status = writeChrono( &ir, paths, count, adapter, outDir );
    }
    else
    {
        uint32_t size = 0;
        switch ( stage )
        {
        case STAGE_NAMES:    size = Model_format( &model, NULL, 0 );         break;
        case STAGE_TYPES:    size = Model_formatTypes( &model, NULL, 0 );    break;
        case STAGE_ASSEMBLY: size = Model_formatAssembly( &model, NULL, 0 ); break;
        case STAGE_IR:       size = IrModel_format( &ir, NULL, 0 );          break;
        case STAGE_CHRONO:   break;
        }
        char *dump = allocateDump( size );
        switch ( stage )
        {
        case STAGE_NAMES:    Model_format( &model, dump, size + 1 );         break;
        case STAGE_TYPES:    Model_formatTypes( &model, dump, size + 1 );    break;
        case STAGE_ASSEMBLY: Model_formatAssembly( &model, dump, size + 1 ); break;
        case STAGE_IR:       IrModel_format( &ir, dump, size + 1 );          break;
        case STAGE_CHRONO:   break;
        }
        writeDump( dump, size );
        free( dump );
    }

    IrModel_free( &ir );
    Model_free( &model );
    for ( uint32_t i = 0 ; i < count ; i++ )
    {
        Ast_free( &units[i].ast );
        TokenArray_free( &units[i].tokens );
        Source_free( &units[i].source );
    }
    free( units );
    return status;
}

int main( int argc, char *argv[] )
{
    if ( argc == 3 && strcmp( argv[1], "--tokens" ) == 0 ) return printTokens( argv[2] );
    if ( argc == 3 && strcmp( argv[1], "--ast" ) == 0 )    return printAst( argv[2] );
    if ( argc >= 3 && strcmp( argv[1], "--names" ) == 0 )    return printModel( &argv[2], (uint32_t)( argc - 2 ), STAGE_NAMES, NULL, false );
    if ( argc >= 3 && strcmp( argv[1], "--types" ) == 0 )    return printModel( &argv[2], (uint32_t)( argc - 2 ), STAGE_TYPES, NULL, false );
    if ( argc >= 3 && strcmp( argv[1], "--assembly" ) == 0 ) return printModel( &argv[2], (uint32_t)( argc - 2 ), STAGE_ASSEMBLY, NULL, false );
    if ( argc >= 3 && strcmp( argv[1], "--ir" ) == 0 )       return printModel( &argv[2], (uint32_t)( argc - 2 ), STAGE_IR, NULL, false );
    if ( argc >= 4 && strcmp( argv[1], "--backend" ) == 0 && strcmp( argv[2], "chrono" ) == 0 )
    {
        // [--adapter] [-o dir], in either order, then the files.
        int         next    = 3;
        bool        adapter = false;
        const char *outDir  = NULL;
        for ( ; next < argc ; next++ )
        {
            if ( strcmp( argv[next], "--adapter" ) == 0 ) adapter = true;
            else if ( strcmp( argv[next], "-o" ) == 0 && next + 1 < argc ) outDir = argv[++next];
            else break;
        }
        if ( next < argc ) return printModel( &argv[next], (uint32_t)( argc - next ), STAGE_CHRONO, outDir, adapter );
    }

    printUsage();
    return 2;
}
