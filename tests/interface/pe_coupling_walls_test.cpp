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
 *   - lubwalls: the contact cases with the wall rotating, 60 steps, are bit for bit the same with
 *     lubrication off and with kroupaDeficit (pe's add-on has no sphere-cylinder pair; the inner
 *     cylinder's positive-gap contacts stay ordinary hard contacts).
 *   - shortcap: a sphere in a container hardly longer than its diameter (both end caps within the
 *     contact band), pushed by gravity towards either cap, stays inside.
 *   - positivegap: a sphere moving towards an inner cylinder's lateral surface from a gap between
 *     contactThreshold and wallThreshold: the contact acts in that step, the same bit for bit with
 *     lubrication off and kroupaDeficit.
 *   Without MOBILE_INFINITE the rotating cases are skipped (the refusal is checked); without
 *   checkpoint support the checkpoint modes are skipped.
 *   - cpwrite <cp> <ref> / cpread <cp> <ref>: a rotating bob with two spheres against it; 10
 *     steps, checkpoint, 10 more steps (reference); a fresh process recreates the walls and the
 *     spheres, sets the rotation, reads the checkpoint and must continue bit for bit.
 */
//=================================================================================================

#include <pe/core.h>
#include <pe/interface/coupling/Engine.h>
#include <pe/util/Checkpointer.h>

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

   const bool mobile( pc::buildInfo().mobileInfinite );
   // the axis of the orientation: R e_x equals the unit axis to 4 eps for axes close to +x and -x,
   // along z, along the other axes and inclined; setWallRotation() turns about R e_x
   const double tol( 4.0 * std::numeric_limits<double>::epsilon() );
   double worst( 0.0 ), worstW( 0.0 ), zErr( 0.0 );
   const std::vector<pc::Vec3d> axes{ pc::Vec3d{ { 1.0, 1e-8, 0.0 } }, pc::Vec3d{ { 1.0, 0.0, 1e-5 } },
                                      pc::Vec3d{ { -1.0, 1e-8, 0.0 } }, pc::Vec3d{ { -1.0, 0.0, 1e-5 } },
                                      pc::Vec3d{ { 0.0, 0.0, 1.0 } }, pc::Vec3d{ { 0.0, 0.0, -1.0 } },
                                      pc::Vec3d{ { 1.0, 1.0, 0.0 } }, pc::Vec3d{ { 0.0, -1.0, 0.0 } },
                                      pc::Vec3d{ { -2.0, 0.0, 0.0 } }, pc::Vec3d{ { 3.0, 0.0, 0.0 } },
                                      pc::Vec3d{ { 0.3, -0.4, 0.866 } }, pc::Vec3d{ { -0.7, 0.2, -0.1 } } };
   for( std::size_t i=0; i<axes.size(); ++i ) {
      const pc::Vec3d& axis( axes[i] );
      const pc::BodyId w( ( i % 2 == 0 )
                          ? engine.createCylinderWall( pc::Vec3d{ { 5.0, 5.0, 5.0 } }, axis, 0.1, 0.2, mat )
                          : engine.createInnerCylinderWall( pc::Vec3d{ { 5.0, 5.0, 5.0 } }, axis, 0.1, 0.2, mat ) );
      if( mobile )
         engine.setWallRotation( w, 2.0 );
      const pc::BodyState st( engine.state( w ) );
      const pc::Vec3d a( rotate( st.orientation, pc::Vec3d{ { 1.0, 0.0, 0.0 } } ) );
      const double n( std::sqrt( axis[0]*axis[0] + axis[1]*axis[1] + axis[2]*axis[2] ) );
      // Euclidean norms of |R e_x - u| and |w / Omega - R e_x|
      double err( 0.0 ), errW( 0.0 );
      for( int k=0; k<3; ++k ) {
         err  += ( a[k] - axis[k]/n ) * ( a[k] - axis[k]/n );
         errW += ( st.angularVelocity[k] / 2.0 - a[k] ) * ( st.angularVelocity[k] / 2.0 - a[k] );
      }
      err = std::sqrt( err );
      errW = mobile ? std::sqrt( errW ) : 0.0;
      worst = std::max( worst, err );
      worstW = std::max( worstW, errW );
      if( i == 4 ) zErr = err;
      expect( std::isfinite( err ) && err <= tol,
              "the cylinder's axis R e_x is the given axis to 4 eps, Euclidean (axis " + std::to_string( i ) + ")" );
      expect( std::isfinite( errW ) && errW <= tol,
              "setWallRotation() turns about R e_x to 4 eps, Euclidean (axis " + std::to_string( i ) + ")" );
   }
   std::printf( "pe_coupling_walls_test api: largest Euclidean |R e_x - u| %.3e, |w/Omega - R e_x| %.3e, z axis "
                "%.3e (4 eps = %.3e)%s\n", worst, worstW, zErr, tol,
                mobile ? "" : "; no MOBILE_INFINITE: the rotation axis is not checked" );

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
   if( mobile ) {
      engine.setWallRotation( bob, 2.0 );
      const pc::BodyState rb( engine.state( bob ) );
      expect( rb.angularVelocity[0] == 0.0 && rb.angularVelocity[1] == 0.0 && rb.angularVelocity[2] == 2.0 &&
              rb.linearVelocity == zero, "setWallRotation(): Omega times the unit axis, no translation" );
      engine.setWallRotation( outer, -1.5 );
      expect( engine.state( outer ).angularVelocity[2] == -1.5, "an inner cylinder wall rotates as well" );
   }
   else {
      expectThrows<std::runtime_error>( [&]() { engine.setWallRotation( bob, 2.0 ); },
                                        "rotation without MOBILE_INFINITE", "MOBILE_INFINITE" );
   }

   // a registry entry matches only its own body: after the world is cleared, natively created fixed
   // cylinders are not walls (pe's ids grow monotonically; only its native binary reader restores
   // the id counter, and then the record's body address no longer matches)
   {
      const pe::id_t old( static_cast<pe::id_t>( bob ) );
      pe::theWorld()->clear();
      bool anyWall( false ), reused( false );
      for( int i=0; i<4; ++i ) {
         pe::CylinderID c( pe::createCylinder( 900 + i, pe::Vec3( 0, 0, 0 ), 0.5, 2.0,
                                               static_cast<pe::MaterialID>( mat ) ) );
         c->setFixed( true );
         anyWall = anyWall || engine.isWall( c->getSystemID() );
         reused = reused || ( c->getSystemID() == old );
      }
      expect( !anyWall, "native fixed cylinders created after the world was cleared are not walls" );
      std::printf( "pe_coupling_walls_test api: an id of a destroyed wall was %sreused\n", reused ? "" : "not " );
      // a new wall prunes the records of destroyed bodies; the new one is a wall
      const pc::BodyId fresh( engine.createCylinderWall( zero, zAxis, 0.5, 2.0, mat ) );
      expect( engine.isWall( fresh ), "a wall created after the clear is a wall" );
      expectThrows<std::invalid_argument>( [&]() { engine.setWallRotation( static_cast<pc::BodyId>( old ), 1.0 ); },
                                           "rotating a destroyed wall", "" );
   }

   // an id reused after a native reload (pe's binary reader restores the id counter): the
   // native-reload procedure ends with acknowledgeWorldReload(), which drops the wall records, so
   // a native fixed cylinder with the id of a destroyed wall is not a wall
   {
      pe::theWorld()->clear();
      const pc::MaterialId m2( engine.createMaterial( "wallsReload", 1000.0, 0.0, 0.5, 0.5 ) );
      engine.createSphere( pc::Vec3d{ { 3.0, 0.0, 0.0 } }, 0.05, m2 );
      const std::string dir( "./_coupling_walls_reload" ), name( "walls" );
      pe::writeCheckpoint( dir, name );
      const pc::BodyId w( engine.createCylinderWall( zero, zAxis, 0.5, 2.0, m2 ) );
      expect( engine.isWall( w ), "the wall before the reload" );
      pe::readCheckpoint( dir, name );   // destroys the wall, restores the id counter
      engine.acknowledgeWorldReload();
      pe::CylinderID c( pe::createCylinder( 950, pe::Vec3( 0, 0, 0 ), 0.5, 2.0,
                                            static_cast<pe::MaterialID>( m2 ) ) );
      c->setFixed( true );
      std::printf( "pe_coupling_walls_test api: after a native reload a new cylinder got %s id\n",
                   static_cast<pc::BodyId>( c->getSystemID() ) == w ? "the wall's" : "another" );
      expect( static_cast<pc::BodyId>( c->getSystemID() ) == w, "the native reload reuses the wall's id" );
      expect( !engine.isWall( c->getSystemID() ), "a native cylinder with the reused id of a wall is not a wall" );
      expectThrows<std::invalid_argument>( [&]() { engine.setWallRotation( c->getSystemID(), 1.0 ); },
                                           "rotating the native cylinder with the reused id", "is not a cylinder wall" );
   }
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief One contact case; returns the sphere's state after 20 steps of 1e-3.
 */
static pc::BodyState contactCase( const std::string& which, double omega, int steps = 20,
                                  bool lubrication = false, std::string* trace = nullptr )
{
   std::unique_ptr<pc::Engine> handle( new pc::Engine() );
   pc::Engine& engine( *handle );
   engine.setFluidViscosity( 1.0 );
   pc::LubricationConfig lub;
   if( lubrication )
      lub.model = pc::LubricationModel::kroupaDeficit;
   engine.configureLubrication( lub );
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
   if( omega != 0.0 || pc::buildInfo().mobileInfinite )
      engine.setWallRotation( wall, omega );
   std::ostringstream oss;
   for( int i=0; i<steps; ++i ) {
      engine.advance( 1.0e-3 );
      const pc::BodyState t( engine.state( sphere ) );
      for( double x : t.position ) oss << ' ' << std::hexfloat << x;
      for( double x : t.linearVelocity ) oss << ' ' << std::hexfloat << x;
      for( double x : t.angularVelocity ) oss << ' ' << std::hexfloat << x;
      oss << '\n';
   }
   if( trace != nullptr )
      *trace = oss.str();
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
   if( !pc::buildInfo().mobileInfinite ) {
      // without MOBILE_INFINITE a wall cannot rotate: only the cases at rest
      for( const std::string which : { "bob", "inner", "cap" } )
         expect( std::fabs( contactCase( which, 0.0 ).linearVelocity[1] ) < 1e-12,
                 which + ": at rest the wall does not drag" );
      std::printf( "pe_coupling_walls_test contact: no MOBILE_INFINITE, the rotating cases are skipped\n" );
      return;
   }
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
/*!\brief pe's lubrication add-on does not act on cylinder walls: the contact cases with the wall
 *        rotating are bit for bit the same with lubrication off and with kroupaDeficit (60 steps).
 */
static void lubwalls()
{
   // the wall rotates (at rest without MOBILE_INFINITE)
   const double omega( pc::buildInfo().mobileInfinite ? 2.0 : 0.0 );
   for( const std::string which : { "bob", "inner", "cap", "shifted" } ) {
      std::string off, on;
      contactCase( which, omega, 60, false, &off );
      contactCase( which, omega, 60, true, &on );
      expect( !off.empty() && off == on, which + ": with a rotating wall, lubrication off and kroupaDeficit give the "
              "same 60 steps bit for bit (no lubrication on cylinder walls)" );
   }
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
/*!\brief A sphere in a container hardly longer than its diameter: both end caps are within the
 *        contact band; pushed by gravity towards either cap, it must not pass through it.
 */
static void shortcap()
{
   for( const double g : { 9.81, -9.81 } ) {
      std::unique_ptr<pc::Engine> handle( new pc::Engine() );
      pc::Engine& engine( *handle );
      static int count( 0 );
      const pc::MaterialId mat( engine.createMaterial( "wallsShort" + std::to_string( count++ ), 1000.0, 0.0,
                                                       0.5, 0.5 ) );
      engine.setGravity( pc::Vec3d{ { g, 0.0, 0.0 } } );
      const double r( 0.0075 ), length( 0.015020 );
      engine.createInnerCylinderWall( zero, pc::Vec3d{ { 1.0, 0.0, 0.0 } }, 0.05, length, mat );
      const pc::BodyId sphere( engine.createSphere( zero, r, mat ) );
      double worst( -1.0 );
      bool finite( true );
      for( int i=0; i<10; ++i ) {
         engine.advance( 5.0e-3 );
         // how far the sphere's surface passes the cap it is pushed towards (negative: inside)
         const pc::Vec3d p( engine.state( sphere ).position );
         finite = finite && std::isfinite( p[0] ) && std::isfinite( p[1] ) && std::isfinite( p[2] );
         worst = std::max( worst, ( g > 0.0 ? p[0] : -p[0] ) + r - 0.5 * length );
      }
      expect( finite, "a short container: the position is finite in every step" );
      std::printf( "pe_coupling_walls_test shortcap: gravity %+.2f, the sphere's surface passes the cap by at most "
                   "%.3e\n", g, worst );
      expect( std::isfinite( worst ) && worst <= 1.0e-8, std::string( "a short container, gravity " ) +
              ( g > 0.0 ? "+x" : "-x" ) + ": the sphere stays inside (surface beyond the cap by at most 1e-8)" );
      pe::theWorld()->clear();
   }
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief A sphere moving towards the lateral surface of an inner cylinder from a gap between
 *        contactThreshold and wallThreshold: pe's positive-gap contact acts in that step, the same
 *        bit for bit with lubrication off and with kroupaDeficit.
 */
static void positivegap()
{
   std::string trace[2];
   for( int lub=0; lub<2; ++lub ) {
      std::unique_ptr<pc::Engine> handle( new pc::Engine() );
      pc::Engine& engine( *handle );
      engine.setFluidViscosity( 1.0 );
      pc::LubricationConfig config;
      if( lub == 1 )
         config.model = pc::LubricationModel::kroupaDeficit;
      engine.configureLubrication( config );
      engine.setGravity( zero );
      const pc::MaterialId mat( engine.createMaterial( "wallsGap" + std::to_string( lub ), 1000.0, 0.0, 0.5, 0.5 ) );
      engine.createInnerCylinderWall( zero, zAxis, 1.0, 2.0, mat );
      const double r( 0.05 ), gap( 1.0e-3 ), v( 2.0 ), dt( 1.0e-3 );   // v dt = 2 gap
      const pc::BodyId sphere( engine.createSphere( pc::Vec3d{ { 1.0 - r - gap, 0.0, 0.0 } }, r, mat ) );
      engine.setKinematicState( sphere, pc::KinematicState{ engine.state( sphere ).position,
                                                            pc::Quatd{ { 1.0, 0.0, 0.0, 0.0 } },
                                                            pc::Vec3d{ { v, 0.0, 0.0 } }, zero } );
      engine.advance( dt );
      const pc::BodyState st( engine.state( sphere ) );
      std::ostringstream oss;
      for( double x : st.position ) oss << ' ' << std::hexfloat << x;
      for( double x : st.linearVelocity ) oss << ' ' << std::hexfloat << x;
      trace[lub] = oss.str();
      const double beyond( st.position[0] + r - 1.0 );
      if( lub == 0 )
         std::printf( "pe_coupling_walls_test positivegap: gap %.1e, v dt %.1e: after the step u_x = %.6e, the "
                      "surface is %.3e from the wall (free flight: %.1e beyond it)\n", gap, v * dt,
                      st.linearVelocity[0], -beyond, v * dt - gap );
      expect( gap > pe::contactThreshold && gap < pe::wallThreshold, "the gap lies between contactThreshold and "
              "wallThreshold" );
      expect( beyond <= 1.0e-8 && st.linearVelocity[0] < v,
              "the positive-gap contact acts in the step: the sphere does not pass the wall, its normal velocity "
              "is reduced" );
      pe::theWorld()->clear();
   }
   expect( !trace[0].empty() && trace[0] == trace[1],
           "the positive-gap contact with lubrication off and kroupaDeficit: the same step bit for bit" );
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
   else if( mode == "lubwalls" ) {
      lubwalls();
   }
   else if( mode == "shortcap" ) {
      shortcap();
   }
   else if( mode == "positivegap" ) {
      positivegap();
   }
   else if( ( mode == "cpwrite" || mode == "cpread" ) && argc > 3 &&
            !( pc::buildInfo().mobileInfinite && pc::buildInfo().checkpointsSupported ) ) {
      // the restart with a rotating bob needs MOBILE_INFINITE and checkpoint support
      pc::Engine engine;
      if( !pc::buildInfo().checkpointsSupported ) {
         std::stringstream cp;
         expectThrows<std::runtime_error>( [&]() { engine.writeCheckpoint( cp ); },
                                           "a checkpoint in a build without checkpoint support", "" );
      }
      std::printf( "pe_coupling_walls_test %s: skipped (mobile infinite %d, checkpoints %d)\n", mode.c_str(),
                   int( pc::buildInfo().mobileInfinite ), int( pc::buildInfo().checkpointsSupported ) );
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
      std::fprintf( stderr, "usage: %s api | contact | lubwalls | shortcap | positivegap | cpwrite <cp> <ref> | cpread <cp> <ref>\n", argv[0] );
      return 2;
   }
   std::printf( "pe_coupling_walls_test %s: %s (%d failed checks)\n", mode.c_str(),
                coupling_test::failures() ? "FAILED" : "PASSED", coupling_test::failures() );
   return coupling_test::failures() ? 1 : 0;
}
