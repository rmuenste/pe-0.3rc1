//=================================================================================================
/*!
 *  \file pe_coupling_lubrication_test.cpp
 *  \brief Lubrication through the typed coupling API (Engine::configureLubrication())
 *
 *  Scenario (one process): spheres A and B (radius 0.05, density 1000) at z = 1 with a gap
 *  of 0.001, approaching each other at 0.01 each; sphere C 0.0005 above the plane z = 0 at
 *  y = 1, approaching it at 0.01. No gravity, viscosity 1, 30 steps of 1e-3. The deficit model
 *  with a mesh width of 0.02 and a mesh clamp factor of 1 (outer cutoff min(0.5 a, 0.02)).
 *
 *  Modes:
 *   - api <file>: configured through the API; writes the states of every step (hexadecimal).
 *   - off <file>: configured off through the API; writes the states.
 *   - native <api file> <off file>: configured natively (SimulationConfig and
 *     applyOptionalLubricationParams(), the mesh width through setMeshDx()); the states must
 *     equal those of the api run bit for bit, and with lubrication both pairs must approach
 *     more slowly than in the off run.
 *   - models <api file>: full and legacy read back through lubrication() and give trajectories
 *     that differ from deficit's.
 *   - planecp-write/planecp-read <legacy|full> <cp> <ref>: a sphere above a plane created before
 *     it, the gap in the outer band of the plane's detection box; the first step sees the pair,
 *     a restart in a fresh process continues bit for bit.
 *   - refuse: the refusals (invalid values, a mesh clamp without a mesh width, a body exists),
 *     the store unchanged after each, the getter, buildInfo() and isSupported().
 *   - nostage: linked with a solver without the lubrication stage: isSupported() is false and
 *     an enabled model is refused, off is accepted.
 */
//=================================================================================================

#include <pe/core.h>
#include <pe/interface/coupling/BuildInfo.h>
#include <pe/interface/coupling/Engine.h>
#if PE_COUPLING_TEST_NATIVE
#include <pe/config/SimulationConfig.h>
#include <pe/interface/support/optional_collision_params.h>
#endif

#include <cmath>
#include <cstdlib>
#include <cstdio>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "pe_coupling_test_util.h"

using coupling_test::expect;
using coupling_test::expectThrows;
namespace pc = pe::coupling;

static const pc::Vec3d zero{ { 0.0, 0.0, 0.0 } };


//*************************************************************************************************
/*!\brief The API configuration of the scenario.
 */
static pc::LubricationConfig scenarioConfig()
{
   pc::LubricationConfig config;
   config.model = pc::LubricationModel::kroupaDeficit;
   config.meshWidth = 0.02;
   config.meshClampFactor = 1.0;
   return config;
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Runs the scenario; returns one line per step (hexadecimal positions and velocities).
 */
static std::vector<std::string> run( pc::Engine& engine, const std::string& material = "lubTest" )
{
   engine.setGravity( zero );
   engine.setFluidViscosity( 1.0 );
   const pc::MaterialId mat( engine.createMaterial( material, 1000.0, 0.0, 0.1, 0.1 ) );
   engine.createPlane( pc::Vec3d{ { 0.0, 0.0, 1.0 } }, 0.0, mat, 100 );
   const pc::BodyId a( engine.createSphere( pc::Vec3d{ { -0.0505, 0.0, 1.0 } }, 0.05, mat, 1 ) );
   const pc::BodyId b( engine.createSphere( pc::Vec3d{ { 0.0505, 0.0, 1.0 } }, 0.05, mat, 2 ) );
   const pc::BodyId c( engine.createSphere( pc::Vec3d{ { 0.0, 1.0, 0.0505 } }, 0.05, mat, 3 ) );
   const pc::Quatd unit{ { 1.0, 0.0, 0.0, 0.0 } };
   engine.setKinematicState( a, pc::KinematicState{ engine.state( a ).position, unit,
                                                    pc::Vec3d{ { 0.01, 0.0, 0.0 } }, zero } );
   engine.setKinematicState( b, pc::KinematicState{ engine.state( b ).position, unit,
                                                    pc::Vec3d{ { -0.01, 0.0, 0.0 } }, zero } );
   engine.setKinematicState( c, pc::KinematicState{ engine.state( c ).position, unit,
                                                    pc::Vec3d{ { 0.0, 0.0, -0.01 } }, zero } );
   std::vector<std::string> lines;
   for( int step=0; step<30; ++step ) {
      engine.advance( 1.0e-3 );
      std::ostringstream oss;
      oss << step;
      for( pc::BodyId id : { a, b, c } ) {
         const pc::BodyState s( engine.state( id ) );
         for( int k=0; k<3; ++k ) oss << ' ' << std::hexfloat << s.position[k];
         for( int k=0; k<3; ++k ) oss << ' ' << std::hexfloat << s.linearVelocity[k];
         for( int k=0; k<3; ++k ) oss << ' ' << std::hexfloat << s.angularVelocity[k];
      }
      lines.push_back( oss.str() );
   }
   return lines;
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Reads a file of lines.
 */
static std::vector<std::string> readLines( const std::string& file )
{
   std::ifstream in( file.c_str() );
   std::vector<std::string> lines;
   std::string l;
   while( std::getline( in, l ) ) lines.push_back( l );
   return lines;
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Whether a fixture holds exactly 30 well-formed lines: the step (a complete integer token
 *        equal to the row index, as run() writes it, 0-based) and 27 finite values.
 */
static bool wellFormed( const std::vector<std::string>& lines )
{
   if( lines.size() != 30 )
      return false;
   for( std::size_t row=0; row<lines.size(); ++row ) {
      const std::string& l( lines[row] );
      std::istringstream iss( l );
      std::string first;
      if( !( iss >> first ) || first != std::to_string( row ) )
         return false;
      std::size_t n( 0 );
      std::string tok;
      while( iss >> tok ) {
         char* end( nullptr );
         const double x( std::strtod( tok.c_str(), &end ) );
         if( end == tok.c_str() || *end != '\0' || !std::isfinite( x ) )
            return false;
         ++n;
      }
      if( n != 27 )
         return false;
   }
   return true;
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief The gaps of the last line: A-B surface gap and C above the plane.
 */
static void gaps( const std::string& line, double& ab, double& cz )
{
   std::istringstream iss( line );
   int step( 0 );
   iss >> step;
   std::vector<double> v;
   std::string tok;
   while( iss >> tok ) v.push_back( std::strtod( tok.c_str(), nullptr ) );
   ab = ( v.size() == 27 ) ? v[9] - v[0] - 0.1 : 0.0;   // xB - xA - 2 r
   cz = ( v.size() == 27 ) ? v[20] - 0.05 : 0.0;        // zC - r
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Whether two configurations are equal field by field.
 */
static bool same( const pc::LubricationConfig& x, const pc::LubricationConfig& y )
{
   return x.model == y.model && x.scheme == y.scheme && x.cutoffFactor == y.cutoffFactor &&
          x.absoluteCutoff == y.absoluteCutoff && x.meshWidth == y.meshWidth &&
          x.meshClampFactor == y.meshClampFactor && x.epsCritical == y.epsCritical &&
          x.minGap == y.minGap && x.alphaImpulseCap == y.alphaImpulseCap &&
          x.lubricationBlendHalfWidth == y.lubricationBlendHalfWidth &&
          x.contactBlendHalfWidth == y.contactBlendHalfWidth && x.tangential == y.tangential &&
          x.twisting == y.twisting && x.slipCorrection == y.slipCorrection &&
          x.resistSeparation == y.resistSeparation && x.wallTerms == y.wallTerms &&
          x.aabbInflation == y.aabbInflation;
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief The refusals.
 */
static void refuse( pc::Engine& engine )
{
   expect( pc::isSupported( pc::Setting::lubrication ), "isSupported( lubrication ) with HardContactAndFluid" );
   expect( pc::buildInfo().lubricationStage, "buildInfo().lubricationStage with HardContactAndFluid" );
   expect( engine.lubrication().model == pc::LubricationModel::off, "the model is off initially" );

   const pc::LubricationConfig before( engine.lubrication() );
   const auto refused = [&]( pc::LubricationConfig config, const char* what, const char* fragment ) {
      expectThrows<std::invalid_argument>( [&]() { engine.configureLubrication( config ); }, what,
                                           fragment );
      expect( same( engine.lubrication(), before ), std::string( "unchanged after: " ) + what );
   };
   pc::LubricationConfig c( scenarioConfig() );
   c.cutoffFactor = -0.5;
   refused( c, "a negative cutoff factor", "cutoffFactor is negative" );
   c = scenarioConfig(); c.epsCritical = std::numeric_limits<double>::quiet_NaN();
   refused( c, "a NaN slip scale", "not finite" );
   c = scenarioConfig(); c.minGap = 0.0;
   refused( c, "a zero gap floor", "minGap must be positive" );
   c = scenarioConfig(); c.alphaImpulseCap = 0.0;
   refused( c, "a zero impulse cap", "alphaImpulseCap must be positive" );
   c = scenarioConfig(); c.cutoffFactor = 0.0; c.absoluteCutoff = 0.0;
   refused( c, "the legacy cutoff without a positive absolute cutoff", "absolute cutoff must be positive" );
   c = scenarioConfig(); c.meshWidth = 0.0;
   refused( c, "a mesh clamp without a mesh width", "needs a positive meshWidth" );
   c = scenarioConfig(); c.lubricationBlendHalfWidth = -1e-3;
   refused( c, "a negative blend half-width", "is negative" );
   c = scenarioConfig(); c.absoluteCutoff = std::numeric_limits<double>::infinity();
   refused( c, "an infinite absolute cutoff", "not finite" );
   c = scenarioConfig(); c.model = static_cast<pc::LubricationModel>( 17 );
   refused( c, "an unknown model", "unknown lubrication model" );

#if PE_COUPLING_TEST_NATIVE
   // pe's native setup shares the checks: an enabled deck with an invalid value is refused
   {
      pe::SimulationConfig& config( pe::SimulationConfig::getInstance() );
      config.setLubricationEnabled( true );
      config.setMinEpsLub( 0.0 );
      expectThrows<std::invalid_argument>( [&]() {
         pe::applyOptionalLubricationParams( *pe::theCollisionSystem(), config ); },
         "the native setup with a zero gap floor", "minGap must be positive" );
      expect( same( engine.lubrication(), before ), "unchanged after the native refusal" );
      config.setLubricationEnabled( false );
      config.setMinEpsLub( 1e-8 );
   }
#endif

   // accepted: the getter returns what was installed
   pc::LubricationConfig ok( scenarioConfig() );
   ok.scheme = pc::LubricationScheme::explicitCapped;
   ok.tangential = false;
   ok.epsCritical = 0.05;
   engine.configureLubrication( ok );
   expect( same( engine.lubrication(), ok ), "the getter returns the installed configuration" );
   pc::LubricationConfig off;
   off.meshClampFactor = 1.0;   // the clamp rule applies to an enabled model only
   engine.configureLubrication( off );
   pc::LubricationConfig offRead( engine.lubrication() );
   expect( offRead.model == pc::LubricationModel::off && offRead.lubricationBlendHalfWidth == 0.0 &&
           offRead.contactBlendHalfWidth == 0.0, "off: disabled, blend bands zero" );

   // after the first body
   const pc::MaterialId mat( engine.createMaterial( "lubRefuse", 1000.0, 0.0, 0.1, 0.1 ) );
   engine.createSphere( pc::Vec3d{ { 0.0, 0.0, 0.0 } }, 0.05, mat, 1 );
   const pc::LubricationConfig after( engine.lubrication() );
   expectThrows<std::logic_error>( [&]() { engine.configureLubrication( scenarioConfig() ); },
                                   "configuring after the first body", "before the first body" );
   expect( same( engine.lubrication(), after ), "unchanged after the late configuration" );
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief A sphere above a plane created BEFORE it, the gap in the outer band of the plane box:
 *        between the sphere's own padding (cutoffFactor a = 0.025) and the sum of both paddings,
 *        inside the cutoff plus the blend band (0.026). Returns the sphere's state line.
 */
static pc::BodyId planeSetup( pc::Engine& engine, pc::LubricationModel model )
{
   pc::LubricationConfig config;
   config.model = model;
   engine.configureLubrication( config );
   engine.setGravity( zero );
   engine.setFluidViscosity( 1.0 );
   const pc::MaterialId mat( engine.createMaterial( "lubPlane", 1000.0, 0.0, 0.1, 0.1 ) );
   engine.createPlane( pc::Vec3d{ { 0.0, 0.0, 1.0 } }, 0.0, mat, 100 );   // before the sphere
   const pc::BodyId s( engine.createSphere( pc::Vec3d{ { 0.0, 0.0, 0.05 + 0.0255 } }, 0.05, mat, 1 ) );
   engine.setKinematicState( s, pc::KinematicState{ engine.state( s ).position,
                                                    pc::Quatd{ { 1.0, 0.0, 0.0, 0.0 } },
                                                    pc::Vec3d{ { 0.0, 0.0, -0.1 } }, zero } );
   return s;
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief The state of a body as one hexadecimal line.
 */
static std::string hexState( pc::Engine& engine, pc::BodyId id )
{
   const pc::BodyState st( engine.state( id ) );
   std::ostringstream oss;
   for( double x : st.position ) oss << ' ' << std::hexfloat << x;
   for( double x : st.linearVelocity ) oss << ' ' << std::hexfloat << x;
   for( double x : st.angularVelocity ) oss << ' ' << std::hexfloat << x;
   return oss.str();
}
//*************************************************************************************************


int main( int argc, char** argv )
{
   const std::string mode( argc > 1 ? argv[1] : "" );
   pc::Engine engine;

   if( mode == "api" && argc > 2 ) {
      engine.configureLubrication( scenarioConfig() );
      const std::vector<std::string> lines( run( engine ) );
      std::ofstream out( argv[2] );
      for( const std::string& l : lines ) out << l << '\n';
   }
   else if( mode == "off" && argc > 2 ) {
      engine.configureLubrication( pc::LubricationConfig() );
      const std::vector<std::string> lines( run( engine ) );
      std::ofstream out( argv[2] );
      for( const std::string& l : lines ) out << l << '\n';
   }
#if PE_COUPLING_TEST_NATIVE
   else if( mode == "native" && argc > 3 ) {
      pe::SimulationConfig& config( pe::SimulationConfig::getInstance() );
      config.setLubricationEnabled( true );
      config.setLubricationModel( "kroupaDeficit" );
      config.setLubricationCutoffFactor( 0.5 );
      config.setLubricationMeshClampFactor( 1.0 );
      pe::applyOptionalLubricationParams( *pe::theCollisionSystem(), config );
      pe::lubrication::setMeshDx( 0.02 );
      expect( same( engine.lubrication(), scenarioConfig() ),
              "the native configuration reads back as the API configuration" );
      const std::vector<std::string> api( readLines( argv[2] ) ), off( readLines( argv[3] ) );
      if( !wellFormed( api ) || !wellFormed( off ) ) {
         std::printf( "pe_coupling_lubrication_test native: FAILED (a reference is not 30 well-formed lines)\n" );
         return 1;
      }
      const std::vector<std::string> lines( run( engine ) );
      expect( lines == api && lines.size() == 30,
              "native and API configuration: the same trajectory bit for bit" );
      double abOn( 0 ), czOn( 0 ), abOff( 0 ), czOff( 0 );
      if( !api.empty() && !off.empty() ) {
         gaps( api.back(), abOn, czOn );
         gaps( off.back(), abOff, czOff );
      }
      std::printf( "pe_coupling_lubrication_test: final gap A-B %.6e (off %.6e), C-plane %.6e "
                   "(off %.6e)\n", abOn, abOff, czOn, czOff );
      expect( abOn > abOff && abOn > 0.0, "the pair approaches more slowly with lubrication" );
      expect( czOn > czOff && czOn > 0.0, "the sphere approaches the wall more slowly with lubrication" );
   }
#endif
   else if( mode == "models" && argc > 2 ) {
      // full and legacy: read back through lubrication(), and a trajectory that differs from deficit's
      const std::vector<std::string> deficit( readLines( argv[2] ) );
      if( !wellFormed( deficit ) ) {
         std::printf( "pe_coupling_lubrication_test models: FAILED (the deficit reference is not 30 well-formed "
                      "lines)\n" );
         return 1;
      }
      const std::pair<pc::LubricationModel, const char*> models[] = {
         { pc::LubricationModel::kroupa2016, "full" }, { pc::LubricationModel::legacy, "legacy" } };
      for( const auto& m : models ) {
         pc::LubricationConfig config( scenarioConfig() );
         config.model = m.first;
         engine.configureLubrication( config );
         expect( same( engine.lubrication(), config ), std::string( m.second ) + ": read back as installed" );
         const std::vector<std::string> lines( run( engine, std::string( "lubModel" ) + m.second ) );
         expect( wellFormed( lines ) && lines != deficit && lines.back() != deficit.back(),
                 std::string( m.second ) + ": a trajectory different from deficit's" );
         pe::theWorld()->clear();
      }
   }
   else if( ( mode == "planecp-write" || mode == "planecp-read" ) && argc > 4 &&
            !pc::buildInfo().checkpointsSupported ) {
      // a build without checkpoint support: the documented refusal, the restart is skipped
      std::stringstream cp;
      expectThrows<std::runtime_error>( [&]() { engine.writeCheckpoint( cp ); },
                                        "a checkpoint in a build without checkpoint support", "" );
      std::printf( "pe_coupling_lubrication_test %s: skipped (no checkpoint support)\n", mode.c_str() );
   }
   else if( ( mode == "planecp-write" || mode == "planecp-read" ) && argc > 4 ) {
      // a restart with a sphere-plane pair in the outer band of the plane's detection box
      const std::string name( argv[2] );
      const pc::LubricationModel model( name == "legacy" ? pc::LubricationModel::legacy
                                                         : pc::LubricationModel::kroupa2016 );
      const pc::BodyId s( planeSetup( engine, model ) );
      if( mode == "planecp-write" ) {
         engine.advance( 1.0e-3 );
         // the first step sees the pair: the lubrication impulse reduces the approach
         const double vz( engine.state( s ).linearVelocity[2] );
         std::printf( "pe_coupling_lubrication_test %s %s: after the first step u_z = %.17g (free: -0.1)\n",
                      mode.c_str(), name.c_str(), vz );
         expect( vz > -0.1, name + ": the first step sees the sphere-plane pair (lubrication impulse not zero)" );
         for( int i=1; i<5; ++i ) engine.advance( 1.0e-3 );
         {
            std::ofstream cp( argv[3] );
            engine.writeCheckpoint( cp );
         }
         for( int i=0; i<5; ++i ) engine.advance( 1.0e-3 );
         std::ofstream ref( argv[4] );
         ref << hexState( engine, s ) << '\n';
      }
      else {
         {
            std::ifstream cp( argv[3] );
            engine.readCheckpoint( cp );
         }
         for( int i=0; i<5; ++i ) engine.advance( 1.0e-3 );
         std::ifstream ref( argv[4] );
         std::string line;
         std::getline( ref, line );
         expect( !line.empty() && line == hexState( engine, s ),
                 name + ": the restart with a sphere-plane pair in the outer band continues bit for bit" );
      }
   }
   else if( mode == "refuse" ) {
      refuse( engine );
   }
   else if( mode == "nostage" ) {
      expect( !pc::isSupported( pc::Setting::lubrication ), "no lubrication stage: isSupported() is false" );
      expect( !pc::buildInfo().lubricationStage, "no lubrication stage: buildInfo()" );
      expectThrows<std::runtime_error>( [&]() { engine.configureLubrication( scenarioConfig() ); },
                                        "an enabled model without the stage", "lubrication",
                                        "not supported" );
      engine.configureLubrication( pc::LubricationConfig() );
      expect( engine.lubrication().model == pc::LubricationModel::off, "off is accepted without the stage" );
   }
   else {
      std::fprintf( stderr, "usage: %s api <file> | off <file> | native <api> <off> | models <api> | refuse | nostage\n",
                    argv[0] );
      return 2;
   }
   std::printf( "pe_coupling_lubrication_test %s: %s (%d failed checks)\n", mode.c_str(),
                coupling_test::failures() ? "FAILED" : "PASSED", coupling_test::failures() );
   return coupling_test::failures() ? 1 : 0;
}
