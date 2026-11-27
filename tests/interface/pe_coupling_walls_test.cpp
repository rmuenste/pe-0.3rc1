//=================================================================================================
/*!
 *  \file pe_coupling_walls_test.cpp
 *  \brief Cylinder walls through the typed coupling API
 *
 *  Modes (one process, HardContactAndFluid):
 *   - api: creation (shape, wall flag, fixed, orientation of the axis), isWall(), the
 *     selections, the refusals.
 *   - contact: a sphere (radius 0.05, friction 0.5) pressed by gravity against
 *       (bob)   the lateral surface of a cylinder wall (radius 0.5, axis z) from outside,
 *       (inner) the lateral surface of an inner cylinder wall (radius 1, axis z) from inside,
 *       (cap)   the bottom end cap of that inner cylinder (at x = 0.3),
 *     each with the wall at rest and rotating with +-Omega. At rest the sphere does not move
 *     sideways; rotating, it is dragged along the wall's surface velocity (never faster) and
 *     spins as the friction at the contact point demands (the cap case checks the contact
 *     point's height through the sign of the spin), mirrored for -Omega.
 *   - cpwrite <cp> <ref> / cpread <cp> <ref>: a rotating bob with two spheres against it; 10
 *     steps, checkpoint, 10 more steps (reference); a fresh process recreates the walls and the
 *     spheres, sets the rotation, reads the checkpoint and must continue bit for bit.
 */
//=================================================================================================

#include <pe/core.h>
#include <pe/interface/coupling/Engine.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "pe_coupling_test_util.h"

using coupling_test::expect;
using coupling_test::expectThrows;
namespace pc = pe::coupling;

static const pc::Vec3d zero{ { 0.0, 0.0, 0.0 } };
static const pc::Vec3d zAxis{ { 0.0, 0.0, 1.0 } };


//*************************************************************************************************
/*!\brief Rotates a vector by a unit quaternion (r, i, j, k).
 */
static pc::Vec3d rotate( const pc::Quatd& q, const pc::Vec3d& v )
{
   const double w( q[0] ), x( q[1] ), y( q[2] ), z( q[3] );
   const double m[3][3] = { { 1 - 2*( y*y + z*z ), 2*( x*y - w*z ), 2*( x*z + w*y ) },
                            { 2*( x*y + w*z ), 1 - 2*( x*x + z*z ), 2*( y*z - w*x ) },
                            { 2*( x*z - w*y ), 2*( y*z + w*x ), 1 - 2*( x*x + y*y ) } };
   pc::Vec3d r{};
   for( int i=0; i<3; ++i )
      r[i] = m[i][0]*v[0] + m[i][1]*v[1] + m[i][2]*v[2];
   return r;
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Creation, flags, selections, refusals.
 */
static void api( pc::Engine& engine )
{
   const pc::MaterialId mat( engine.createMaterial( "wallsApi", 1000.0, 0.0, 0.5, 0.5 ) );
   const pc::BodyId plane( engine.createPlane( zAxis, -2.0, mat, 7 ) );
   const pc::BodyId bob( engine.createCylinderWall( zero, zAxis, 0.5, 2.0, mat, 8 ) );
   const pc::BodyId outer( engine.createInnerCylinderWall( zero, pc::Vec3d{ { 0.0, 0.0, 3.0 } }, 1.0,
                                                           2.0, mat, 9 ) );
   const pc::BodyId sphere( engine.createSphere( pc::Vec3d{ { 0.75, 0.0, 0.0 } }, 0.05, mat, 10 ) );

   const pc::BodyState sb( engine.state( bob ) ), so( engine.state( outer ) ),
                       sp( engine.state( plane ) ), ss( engine.state( sphere ) );
   expect( sb.shape == pc::ShapeKind::cylinder && sb.wall && sb.fixed && sb.userId == 8,
           "the bob: a fixed cylinder reported as a wall" );
   expect( so.shape == pc::ShapeKind::innerCylinder && so.wall && so.fixed && so.userId == 9,
           "the outer wall: a fixed inner cylinder reported as a wall" );
   expect( sp.wall && !ss.wall, "a plane is a wall, a sphere is not" );
   expect( engine.isWall( bob ) && engine.isWall( outer ) && engine.isWall( plane ) &&
           !engine.isWall( sphere ), "isWall()" );
   const pc::Vec3d ab( rotate( sb.orientation, pc::Vec3d{ { 1.0, 0.0, 0.0 } } ) );
   expect( std::fabs( ab[0] ) < 1e-15 && std::fabs( ab[1] ) < 1e-15 && std::fabs( ab[2] - 1.0 ) < 1e-15,
           "the cylinder's axis (pe's local x) is the given axis" );
   std::vector<pc::BodyId> ids;
   engine.bodyIds( pc::Selection::movable, ids );
   expect( ids.size() == 1 && ids[0] == sphere, "the walls are not movable bodies" );
   engine.bodyIds( pc::Selection::all, ids );
   expect( ids.size() == 4, "all bodies include the walls" );

   // further axes: opposite to pe's x axis, along it, inclined
   for( const pc::Vec3d& axis : { pc::Vec3d{ { -2.0, 0.0, 0.0 } }, pc::Vec3d{ { 3.0, 0.0, 0.0 } },
                                  pc::Vec3d{ { 1.0, 1.0, 0.0 } }, pc::Vec3d{ { 0.0, -1.0, 0.0 } } } ) {
      const pc::BodyId w( engine.createCylinderWall( pc::Vec3d{ { 5.0, 5.0, 5.0 } }, axis, 0.1, 0.2,
                                                     mat ) );
      const pc::Vec3d a( rotate( engine.state( w ).orientation, pc::Vec3d{ { 1.0, 0.0, 0.0 } } ) );
      const double n( std::sqrt( axis[0]*axis[0] + axis[1]*axis[1] + axis[2]*axis[2] ) );
      expect( std::fabs( a[0] - axis[0]/n ) < 1e-15 && std::fabs( a[1] - axis[1]/n ) < 1e-15 &&
              std::fabs( a[2] - axis[2]/n ) < 1e-15, "a cylinder wall along a further axis" );
   }

   // refusals
   const double nan( std::numeric_limits<double>::quiet_NaN() );
   expectThrows<std::invalid_argument>( [&]() { engine.createCylinderWall( zero, zAxis, 0.0, 1.0, mat ); },
                                        "a zero radius", "must be positive" );
   expectThrows<std::invalid_argument>( [&]() { engine.createInnerCylinderWall( zero, zAxis, 1.0, -1.0, mat ); },
                                        "a negative length", "must be positive" );
   expectThrows<std::invalid_argument>( [&]() { engine.createCylinderWall( zero, zero, 1.0, 1.0, mat ); },
                                        "a zero axis", "cannot be normalized" );
   expectThrows<std::invalid_argument>( [&]() { engine.createCylinderWall( pc::Vec3d{ { nan, 0, 0 } }, zAxis,
                                                                           1.0, 1.0, mat ); },
                                        "a NaN centre", "not finite" );
   expectThrows<std::invalid_argument>( [&]() { engine.createCylinderWall( zero, zAxis, 1.0, 1.0, 9999 ); },
                                        "an invalid material", "invalid material" );
   expectThrows<std::invalid_argument>( [&]() { engine.setWallRotation( sphere, 1.0 ); },
                                        "rotating a sphere", "is not a cylinder wall" );
   expectThrows<std::invalid_argument>( [&]() { engine.setWallRotation( plane, 1.0 ); },
                                        "rotating a plane", "is not a cylinder wall" );
   expectThrows<std::invalid_argument>( [&]() { engine.setWallRotation( bob, nan ); },
                                        "a NaN angular speed", "not finite" );
   engine.setWallRotation( bob, 2.0 );
   const pc::BodyState rb( engine.state( bob ) );
   expect( rb.angularVelocity[0] == 0.0 && rb.angularVelocity[1] == 0.0 && rb.angularVelocity[2] == 2.0 &&
           rb.linearVelocity == zero, "setWallRotation(): Omega times the unit axis, no translation" );
   engine.setWallRotation( outer, -1.5 );
   expect( engine.state( outer ).angularVelocity[2] == -1.5, "an inner cylinder wall rotates as well" );
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief One contact case; returns the sphere's state after 20 steps of 1e-3.
 */
static pc::BodyState contactCase( const std::string& which, double omega )
{
   std::unique_ptr<pc::Engine> handle( new pc::Engine() );
   pc::Engine& engine( *handle );
   static int count( 0 );
   const pc::MaterialId mat( engine.createMaterial( "walls" + std::to_string( count++ ),
                                                    1000.0, 0.0, 0.5, 0.5 ) );
   pc::BodyId wall( 0 ), sphere( 0 );
   if( which == "bob" ) {
      engine.setGravity( pc::Vec3d{ { -9.81, 0.0, 0.0 } } );
      wall = engine.createCylinderWall( zero, zAxis, 0.5, 2.0, mat );
      sphere = engine.createSphere( pc::Vec3d{ { 0.55, 0.0, 0.0 } }, 0.05, mat );
   }
   else if( which == "inner" ) {
      engine.setGravity( pc::Vec3d{ { 9.81, 0.0, 0.0 } } );
      wall = engine.createInnerCylinderWall( zero, zAxis, 1.0, 2.0, mat );
      sphere = engine.createSphere( pc::Vec3d{ { 0.95, 0.0, 0.0 } }, 0.05, mat );
   }
   else if( which == "shifted" ) {   // the inner case with the cylinder away from the origin
      engine.setGravity( pc::Vec3d{ { 9.81, 0.0, 0.0 } } );
      wall = engine.createInnerCylinderWall( pc::Vec3d{ { 2.0, 3.0, 0.5 } }, zAxis, 1.0, 2.0, mat );
      sphere = engine.createSphere( pc::Vec3d{ { 2.95, 3.0, 0.5 } }, 0.05, mat );
   }
   else {
      engine.setGravity( pc::Vec3d{ { 0.0, 0.0, -9.81 } } );
      wall = engine.createInnerCylinderWall( zero, zAxis, 1.0, 2.0, mat );
      sphere = engine.createSphere( pc::Vec3d{ { 0.3, 0.0, -0.95 } }, 0.05, mat );
   }
   engine.setWallRotation( wall, omega );
   for( int i=0; i<20; ++i )
      engine.advance( 1.0e-3 );
   const pc::BodyState s( engine.state( sphere ) );
   pe::theWorld()->clear();
   return s;
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief The contact cases.
 */
static void contact()
{
   const double omega( 2.0 );
   for( const std::string which : { "bob", "inner", "cap" } ) {
      const pc::BodyState rest( contactCase( which, 0.0 ) ), plus( contactCase( which, omega ) ),
                          minus( contactCase( which, -omega ) );
      // the wall's surface speed at the contact (radius of the contact point about the axis)
      const double arm( which == "bob" ? 0.5 : which == "inner" ? 1.0 : 0.3 );
      std::printf( "pe_coupling_walls_test %s: v_y rest %.3e, +Omega %.6e, -Omega %.6e "
                   "(surface speed %.3e); w = (%.3e, %.3e, %.3e) for +Omega\n", which.c_str(),
                   rest.linearVelocity[1], plus.linearVelocity[1], minus.linearVelocity[1],
                   arm * omega, plus.angularVelocity[0], plus.angularVelocity[1],
                   plus.angularVelocity[2] );
      expect( std::fabs( rest.linearVelocity[1] ) < 1e-12, which + ": at rest the wall does not drag" );
      expect( plus.linearVelocity[1] > 1e-3 && plus.linearVelocity[1] <= arm * omega * ( 1 + 1e-12 ),
              which + ": the rotating wall drags the sphere along its surface velocity, never faster" );
      expect( std::fabs( plus.linearVelocity[1] + minus.linearVelocity[1] ) <= 1e-12 * plus.linearVelocity[1],
              which + ": -Omega mirrors +Omega" );
      if( which == "bob" )
         expect( plus.angularVelocity[2] < 0.0, "bob: the friction at the contact spins the sphere (w_z < 0)" );
      else if( which == "inner" )
         expect( plus.angularVelocity[2] > 0.0, "inner: the friction at the contact spins the sphere (w_z > 0)" );
      else
         expect( plus.angularVelocity[0] > 0.0,
                 "cap: the friction acts at the sphere's bottom (contact point on the cap: w_x > 0)" );
   }
   // an inner cylinder away from the origin acts as the centred one (contact points relative to
   // the cylinder's position)
   const pc::BodyState centred( contactCase( "inner", omega ) ), shifted( contactCase( "shifted", omega ) );
   double diff( 0.0 );
   for( int k=0; k<3; ++k )
      diff = std::max( { diff, std::fabs( centred.linearVelocity[k] - shifted.linearVelocity[k] ),
                         std::fabs( centred.angularVelocity[k] - shifted.angularVelocity[k] ) } );
   std::printf( "pe_coupling_walls_test shifted: largest velocity difference to the centred case %.3e\n", diff );
   expect( diff < 1e-9, "an inner cylinder away from the origin: the same response as the centred one" );
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief The checkpoint scenario up to the checkpoint; returns the two sphere ids.
 */
static void cpSetup( pc::Engine& engine, pc::BodyId& a, pc::BodyId& b )
{
   engine.setGravity( pc::Vec3d{ { -9.81, 0.0, 0.0 } } );
   const pc::MaterialId mat( engine.createMaterial( "wallsCp", 1000.0, 0.0, 0.5, 0.5 ) );
   engine.createInnerCylinderWall( zero, zAxis, 1.0, 2.0, mat, 1 );
   const pc::BodyId bob( engine.createCylinderWall( zero, zAxis, 0.5, 2.0, mat, 2 ) );
   a = engine.createSphere( pc::Vec3d{ { 0.55, 0.0, 0.0 } }, 0.05, mat, 3 );
   b = engine.createSphere( pc::Vec3d{ { 0.0, 0.551, 0.1 } }, 0.05, mat, 4 );
   engine.setWallRotation( bob, 3.0 );
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief The states of all bodies as one hexadecimal line.
 */
static std::string stateLine( pc::Engine& engine )
{
   std::vector<pc::BodyState> states;
   engine.states( pc::Selection::all, states );
   std::ostringstream oss;
   for( const pc::BodyState& s : states ) {
      oss << s.id;
      for( double x : s.position ) oss << ' ' << std::hexfloat << x;
      for( double x : s.orientation ) oss << ' ' << std::hexfloat << x;
      for( double x : s.linearVelocity ) oss << ' ' << std::hexfloat << x;
      for( double x : s.angularVelocity ) oss << ' ' << std::hexfloat << x;
      oss << ';';
   }
   return oss.str();
}
//*************************************************************************************************


int main( int argc, char** argv )
{
   const std::string mode( argc > 1 ? argv[1] : "" );
   if( mode == "api" ) {
      pc::Engine engine;
      api( engine );
   }
   else if( mode == "contact" ) {
      contact();
   }
   else if( ( mode == "cpwrite" || mode == "cpread" ) && argc > 3 ) {
      pc::Engine engine;
      pc::BodyId a( 0 ), b( 0 );
      cpSetup( engine, a, b );
      if( mode == "cpwrite" ) {
         for( int i=0; i<10; ++i ) engine.advance( 1.0e-3 );
         {
            std::ofstream cp( argv[2] );
            engine.writeCheckpoint( cp );
         }
         for( int i=0; i<10; ++i ) engine.advance( 1.0e-3 );
         std::ofstream ref( argv[3] );
         ref << stateLine( engine ) << '\n';
         expect( engine.state( a ).linearVelocity[1] > 0.0, "the rotating bob drags the sphere" );
      }
      else {
         {
            std::ifstream cp( argv[2] );
            engine.readCheckpoint( cp );
         }
         for( int i=0; i<10; ++i ) engine.advance( 1.0e-3 );
         std::ifstream ref( argv[3] );
         std::string line;
         std::getline( ref, line );
         expect( !line.empty() && line == stateLine( engine ),
                 "the restart with a rotating bob continues bit for bit (walls and spheres)" );
      }
   }
   else {
      std::fprintf( stderr, "usage: %s api | contact | cpwrite <cp> <ref> | cpread <cp> <ref>\n", argv[0] );
      return 2;
   }
   std::printf( "pe_coupling_walls_test %s: %s (%d failed checks)\n", mode.c_str(),
                coupling_test::failures() ? "FAILED" : "PASSED", coupling_test::failures() );
   return coupling_test::failures() ? 1 : 0;
}
