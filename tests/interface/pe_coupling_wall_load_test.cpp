//=================================================================================================
/*!
 *  \file pe_coupling_wall_load_test.cpp
 *  \brief The load on a wall (Engine::wallLoad()) and the sphere-cylinder lubrication
 *         (LubricationConfig::cylinderWallTerms) through the typed coupling API
 *
 *  Modes:
 *   - weight: a sphere settled on a plane under gravity: the wall force equals its weight, with
 *     one and with four substeps; zero before the first advance(); the refusals of wallLoad().
 *   - angmom: a sphere pressed (by a radial load, no torque about the axis) against a rotating
 *     bob, no fluid: per step and summed, the bob's axial torque impulse plus the change of the
 *     sphere's angular momentum about the axis is zero to round-off.
 *   - lubplane: a sphere approaching a plane with lubrication: the wall's lubrication force equals
 *     minus the sphere's momentum change per time (one and four substeps), the torque is about
 *     the plane's anchor point, the contact part is zero.
 *   - cylformula: the one-step lubrication impulse of a sphere approaching the bob (convex) and
 *     the outer wall (concave) at a prescribed gap and speed against 6 pi mu V a^2 g / h0 (the
 *     tolerance: the logarithmic terms and the exponential update, stated); a slower approach
 *     than without the cylinder terms; g -> 1 for a large wall radius against a plane; the
 *     exclusion rule (2 a > R: no pair); the wall load holds the lubrication part with the
 *     opposite sign.
 *   - cyltangential: a sphere at rest next to a rotating bob: the lubrication drags it along the
 *     surface velocity (none without the cylinder terms); the wall's lubrication torque equals
 *     minus the change of the sphere's angular momentum about the axis per time.
 *   - cylband: both edges of the blend band of a sphere-cylinder pair (convex and concave walls,
 *     f = 0.2 and 0.5, the bob created before the sphere): just inside the end of the ramp the
 *     pair is lubricated, just beyond it the step equals lubrication off bit for bit; just below
 *     the start of the ramp the step equals a sharp band at full weight bit for bit, just above
 *     it differs.
 *   - cpwrite/cpread <cp> <ref>: a rotating bob, a plane and a sphere with the cylinder terms:
 *     the restart in a fresh process continues the states and the wall loads bit for bit; the
 *     wall load is not available after readCheckpoint() until the next advance().
 *   - api <file> / native <api file> <deck>: the cylinder terms configured through the API and
 *     natively (a JSON deck with lubricationCylinderWallTerms_): the same trajectory bit for bit.
 *   - plainweight: as weight, with HardContactSemiImplicitTimesteppingSolvers (second binary).
 *   - cylsliding: the sliding resistance of a rotating wall (its surface velocity as a translation):
 *     the force on a sphere and the torque about its centre (equal magnitude, the outer wall's with
 *     the opposite sign) against independent values of the deck, for both models and both schemes.
 *   - symmetry: symmetry walls (no lubrication pair, frictionless hard contacts); symkeep: the
 *     attribute kept across the replacement of the Engine handle, the records of destroyed walls
 *     dropped when the attribute is set.
 *   - opnormal / plainopnormal (HardContactAndFluid / ...SemiImplicitTimesteppingSolvers; compiled
 *     with PE_COUPLING_TEST_OP into these two targets only), both orthogonal-projection relaxation
 *     models: a purely normal impact on a symmetry plane (positive material friction): finite, the
 *     normal velocity stopped to the relaxation's convergence (below 1e-3 of the impact speed), no
 *     tangential velocity; a sphere touching the plane and leaving it (purely normal, and sliding
 *     and spinning), on a symmetry plane and on a plane of friction 0: its velocity and spin kept
 *     exactly, no wall load (the frictionless contact gets no tensile impulse).
 *   - nativefirst: the first native world step (no Engine::advance()) with a cylinder wall created
 *     first; planefirst-native / planefirst-engine (each in a fresh process): a plane z = 0 created
 *     before the first sphere, the pair near the end of the blend band of f = 0.5: missed by the
 *     first native step, found from the second on; found by the first Engine::advance(); the plane's
 *     box stays bounded (the contact threshold at creation, padded after the first step).
 *   - refuse (a build whose configured solver honours neither wall loads nor symmetry walls, e.g.
 *     pe's default HardContactEulerLagrange): wallLoad() and setSymmetryWall() refuse.
 */
//=================================================================================================

#include <pe/core.h>
#include <pe/interface/coupling/BuildInfo.h>
#include <pe/interface/coupling/Engine.h>
#include <pe/core/lubrication/LubricationStage.h>
#include <pe/core/response/WallAttributes.h>
#if PE_COUPLING_TEST_NATIVE
#include <pe/config/SimulationConfig.h>
#include <pe/interface/support/optional_collision_params.h>
#endif

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>

#include "pe_coupling_test_util.h"

#ifndef PE_COUPLING_WALL_LOADS
#error "pe_coupling_wall_load_test needs PE_COUPLING_WALL_LOADS"
#endif

using coupling_test::expect;
using coupling_test::expectThrows;
namespace pc = pe::coupling;
typedef std::remove_reference<decltype( *pe::theCollisionSystem() )>::type CollisionSystemType;

static const pc::Vec3d zero{ { 0.0, 0.0, 0.0 } };
static const pc::Vec3d zAxis{ { 0.0, 0.0, 1.0 } };
static const pc::Quatd unit{ { 1.0, 0.0, 0.0, 0.0 } };

static double rel( double a, double b ) { return std::fabs( a - b ) / std::max( std::fabs( b ), 1e-300 ); }

static std::string uniqueName( const std::string& base )
{
   static int count( 0 );
   return base + std::to_string( count++ );
}

static std::string hex( const pc::Vec3d& v )
{
   std::ostringstream oss;
   for( double x : v ) oss << ' ' << std::hexfloat << x;
   return oss.str();
}

//! Angular momentum of a sphere about the z axis through the origin.
static double angularMomentumZ( const pc::BodyState& s )
{
   const double inertia( 0.4 * s.mass * s.radius * s.radius );
   return s.mass * ( s.position[0] * s.linearVelocity[1] - s.position[1] * s.linearVelocity[0] )
          + inertia * s.angularVelocity[2];
}


//*************************************************************************************************
/*!\brief A sphere settled on a plane: the wall force is the weight (substeps 1 and 4).
 */
static void weight( const char* solver )
{
   for( const unsigned int substeps : { 1u, 4u } ) {
      std::unique_ptr<pc::Engine> handle( new pc::Engine() );
      pc::Engine& engine( *handle );
      engine.setGravity( pc::Vec3d{ { 0.0, 0.0, -9.81 } } );
      const pc::MaterialId mat( engine.createMaterial( uniqueName( "wlWeight" ), 1000.0, 0.0, 0.5, 0.5 ) );
      const pc::BodyId plane( engine.createPlane( zAxis, 0.0, mat ) );
      const pc::BodyId sphere( engine.createSphere( pc::Vec3d{ { 0.3, 0.2, 0.0505 } }, 0.05, mat ) );
      expect( pc::buildInfo().wallLoads, "BuildInfo::wallLoads is true for this solver" );
      expect( pc::buildInfo().symmetryWalls, "BuildInfo::symmetryWalls is true for this solver" );
      const pc::WallLoad before( engine.wallLoad( plane ) );
      expect( !before.available && before.force[2] == 0.0 && before.time == 0.0,
              "before the first advance(): no wall load, zero" );
      expectThrows<std::invalid_argument>( [&]() { engine.wallLoad( sphere ); }, "wallLoad() of a sphere",
                                           "not a wall" );
      expectThrows<std::invalid_argument>( [&]() { engine.wallLoad( 987654321u ); }, "wallLoad() of no body" );
      const double m( engine.state( sphere ).mass ), w( 9.81 * m );
      double worst( 0.0 );
      for( int i=0; i<400; ++i ) {
         engine.advance( 2.0e-3, substeps );
         if( i >= 380 ) {
            const pc::WallLoad l( engine.wallLoad( plane ) );
            worst = std::max( worst, rel( l.force[2], -w ) );
            expect( l.available && l.time == 2.0e-3, "after advance(): the load is available, time = dt" );
            expect( std::fabs( l.force[0] ) < 1e-9 * w && std::fabs( l.force[1] ) < 1e-9 * w,
                    "settled: no tangential wall force" );
            expect( l.lubricationForce[2] == 0.0 && l.contactForce[2] == l.force[2],
                    "without lubrication: the contact part is the total" );
            // the torque about the plane's anchor point (the origin): r x F, r = (0.3, 0.2, 0)
            expect( rel( l.torque[0], 0.2 * l.force[2] ) < 1e-9 && rel( l.torque[1], -0.3 * l.force[2] ) < 1e-9,
                    "the torque is about the plane's anchor point" );
         }
      }
      std::printf( "pe_coupling_wall_load_test %s: substeps %u, settled wall force vs weight: relative "
                   "deviation %.3e\n", solver, substeps, worst );
      if( pc::buildInfo().checkpointsSupported ) {
         // a checkpoint read back: the load refers to the step before it, not available until advance()
         std::stringstream cp;
         engine.writeCheckpoint( cp );
         expect( engine.wallLoad( plane ).available, "before readCheckpoint(): available" );
         engine.readCheckpoint( cp );
         const pc::WallLoad after( engine.wallLoad( plane ) );
         expect( !after.available && after.force[2] == 0.0, "after readCheckpoint(): not available until advance()" );
         engine.advance( 2.0e-3, substeps );
         expect( engine.wallLoad( plane ).available && rel( engine.wallLoad( plane ).force[2], -w ) < 1e-9,
                 "after readCheckpoint() and advance(): the weight again" );
      }
      expect( worst < 1e-9, std::string( solver ) + ", substeps " + std::to_string( substeps ) +
              ": the settled sphere's wall force equals its weight" );
      pe::theWorld()->clear();
   }
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Angular momentum about the axis: the bob's torque impulse balances the sphere's change.
 */
static void angmom()
{
   if( !pc::buildInfo().mobileInfinite ) {
      std::printf( "pe_coupling_wall_load_test angmom: skipped (no MOBILE_INFINITE)\n" );
      return;
   }
   std::unique_ptr<pc::Engine> handle( new pc::Engine() );
   pc::Engine& engine( *handle );
   engine.setGravity( zero );
   const pc::MaterialId mat( engine.createMaterial( uniqueName( "wlAngmom" ), 1000.0, 0.0, 0.5, 0.5 ) );
   const pc::BodyId bob( engine.createCylinderWall( zero, zAxis, 0.5, 2.0, mat ) );
   const pc::BodyId sphere( engine.createSphere( pc::Vec3d{ { 0.55, 0.0, 0.0 } }, 0.05, mat ) );
   engine.setWallRotation( bob, 2.0 );
   const double dt( 1.0e-3 );
   double sum( 0.0 ), scale( 0.0 ), worst( 0.0 );
   for( int i=0; i<40; ++i ) {
      const pc::BodyState s0( engine.state( sphere ) );
      // a radial load towards the axis through the sphere's centre: no torque about the axis
      const double rho( std::hypot( s0.position[0], s0.position[1] ) ), k( 9.81 * s0.mass );
      engine.addLoad( sphere, pc::Vec3d{ { -k * s0.position[0] / rho, -k * s0.position[1] / rho, 0.0 } }, zero );
      engine.applyLoads( 1.0, dt );
      engine.advance( dt );
      const pc::BodyState s1( engine.state( sphere ) );
      const pc::WallLoad l( engine.wallLoad( bob ) );
      const double dL( angularMomentumZ( s1 ) - angularMomentumZ( s0 ) ), Tdt( l.torque[2] * dt );
      // the residual of the radial load's (zero) torque: x_old x F dt in round-off
      const double balance( dL + Tdt );
      sum += balance;
      scale = std::max( scale, std::fabs( dL ) );
      worst = std::max( worst, std::fabs( balance ) );
   }
   std::printf( "pe_coupling_wall_load_test angmom: max |dL + T dt| per step %.3e, summed %.3e (largest |dL| "
                "%.3e), sphere u_y %.6e\n", worst, sum, scale, engine.state( sphere ).linearVelocity[1] );
   expect( scale > 0.0 && engine.state( sphere ).linearVelocity[1] > 0.0, "the rotating bob drags the sphere" );
   expect( worst <= 1e-12 * scale && std::fabs( sum ) <= 1e-11 * scale,
           "the bob's axial torque impulse balances the sphere's angular momentum change (per step and summed)" );
   pe::theWorld()->clear();
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Lubrication with a plane: the wall's lubrication force is minus the sphere's.
 */
static void lubplane()
{
   for( const pc::LubricationModel model : { pc::LubricationModel::kroupa2016, pc::LubricationModel::legacy } )
   for( const unsigned int substeps : { 1u, 4u } ) {
      std::unique_ptr<pc::Engine> handle( new pc::Engine() );
      pc::Engine& engine( *handle );
      engine.setFluidViscosity( 1.0 );
      pc::LubricationConfig config;
      config.model = model;
      engine.configureLubrication( config );
      engine.setGravity( zero );
      const pc::MaterialId mat( engine.createMaterial( uniqueName( "wlLub" ), 1000.0, 0.0, 0.5, 0.5 ) );
      const pc::BodyId plane( engine.createPlane( zAxis, 0.0, mat ) );
      const pc::BodyId sphere( engine.createSphere( pc::Vec3d{ { 0.3, 0.0, 0.06 } }, 0.05, mat ) );
      engine.setKinematicState( sphere, pc::KinematicState{ engine.state( sphere ).position, unit,
                                                            pc::Vec3d{ { 0.0, 0.0, -0.1 } }, zero } );
      const double dt( 1.0e-3 );
      double worst( 0.0 ), worstT( 0.0 );
      bool contactZero( true ), acted( false );
      for( int i=0; i<20; ++i ) {
         const pc::BodyState s0( engine.state( sphere ) );
         engine.advance( dt, substeps );
         const pc::BodyState s1( engine.state( sphere ) );
         const pc::WallLoad l( engine.wallLoad( plane ) );
         const double Fz( -s0.mass * ( s1.linearVelocity[2] - s0.linearVelocity[2] ) / dt );
         acted = acted || l.lubricationForce[2] != 0.0;
         worst = std::max( worst, rel( l.lubricationForce[2], Fz ) );
         // the contact point lies below the centre on the plane: torque about the anchor (origin)
         worstT = std::max( worstT, rel( l.lubricationTorque[1], -0.3 * l.lubricationForce[2] ) );
         contactZero = contactZero && l.contactForce[2] == 0.0 && l.force[2] == l.lubricationForce[2];
      }
      std::printf( "pe_coupling_wall_load_test lubplane: %s, substeps %u, wall lubrication force vs -m dv/dt: "
                   "relative deviation %.3e (torque %.3e)\n",
                   model == pc::LubricationModel::legacy ? "legacy" : "kroupa2016", substeps, worst, worstT );
      expect( acted, "the lubrication acts on the approaching sphere" );
      expect( worst < 1e-10 && worstT < 1e-12, "the wall's lubrication force (and torque) is minus the sphere's" );
      expect( contactZero, "before contact the contact part is zero, the total is the lubrication part" );
      pe::theWorld()->clear();
   }
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief The one-step result of a sphere approaching a wall radially.
 *
 * \param kind "bob" (cylinder wall of radius R, sphere outside), "outer" (inner cylinder wall,
 *        sphere inside), "plane".
 */
struct OneStep {
   double force;       //!< -m dv / dt along the approach direction (positive: resisting)
   double wallForce;   //!< the wall's lubrication force along the approach direction (the
                       //!< reaction: equal to force)
   double mass;
};

struct OneStepOptions {
   bool lubrication = true;
   pc::LubricationModel model = pc::LubricationModel::kroupa2016;
   pc::LubricationScheme scheme = pc::LubricationScheme::semiImplicit;
   bool wallTerms = true;
   double axialOffset = 0.0;   //!< the sphere's centre z (the wall spans [-10 a, 10 a])
   double density = 3.0;
   double cutoffFactor = 0.5;
   pc::Vec3d* box = nullptr;   //!< out: the wall's box (aabbMax) after the step
};

static OneStep oneStep( const std::string& kind, double a, double R, double gap, double V, bool cylTerms,
                        const OneStepOptions& opt = OneStepOptions() )
{
   const bool lubrication( opt.lubrication );
   const double density( opt.density );
   std::unique_ptr<pc::Engine> handle( new pc::Engine() );
   pc::Engine& engine( *handle );
   engine.setFluidViscosity( 0.2 );
   pc::LubricationConfig config;
   config.cylinderWallTerms = cylTerms;   // installed off with the model off
   if( lubrication ) {
      config.model = opt.model;
      config.scheme = opt.scheme;
      config.wallTerms = opt.wallTerms;
      config.cutoffFactor = opt.cutoffFactor;
      config.slipCorrection = false;
      config.epsCritical = 1.0e-6;   // no saturation at the gaps used
   }
   engine.configureLubrication( config );
   expect( engine.lubrication().cylinderWallTerms == ( lubrication && cylTerms ),
           "cylinderWallTerms reads back as installed" );
   engine.setGravity( zero );
   const pc::MaterialId mat( engine.createMaterial( uniqueName( "wlOne" ), density, 0.0, 0.5, 0.5 ) );
   pc::BodyId wall( 0 ), sphere( 0 );
   double dir( 0.0 );   // the approach direction along x
   if( kind == "bob" ) {
      wall = engine.createCylinderWall( zero, zAxis, R, 20.0 * a, mat );
      sphere = engine.createSphere( pc::Vec3d{ { R + a + gap, 0.0, opt.axialOffset } }, a, mat );
      dir = -1.0;
   }
   else if( kind == "outer" ) {
      wall = engine.createInnerCylinderWall( zero, zAxis, R, 20.0 * a, mat );
      sphere = engine.createSphere( pc::Vec3d{ { R - a - gap, 0.0, opt.axialOffset } }, a, mat );
      dir = 1.0;
   }
   else {
      wall = engine.createPlane( pc::Vec3d{ { 1.0, 0.0, 0.0 } }, 0.0, mat );
      sphere = engine.createSphere( pc::Vec3d{ { a + gap, 0.0, 0.0 } }, a, mat );
      dir = -1.0;
   }
   engine.setKinematicState( sphere, pc::KinematicState{ engine.state( sphere ).position, unit,
                                                         pc::Vec3d{ { dir * V, 0.0, 0.0 } }, zero } );
   const double dt( 1.0e-3 );
   engine.advance( dt );
   const pc::BodyState s( engine.state( sphere ) );
   OneStep r;
   r.mass = s.mass;
   r.force = -dir * s.mass * ( s.linearVelocity[0] - dir * V ) / dt;
   r.wallForce = dir * engine.wallLoad( wall ).lubricationForce[0];
   if( opt.box != nullptr )
      *opt.box = engine.state( wall ).aabbMax;
   pe::theWorld()->clear();
   return r;
}

static void cylformula()
{
   const double mu( 0.2 ), a( 50.0 ), V( 1.0e-3 ), h0( 1.0e-3 * a ), dt( 1.0e-3 );
   for( const std::string kind : { "bob", "outer" } ) {
      for( const double R : { 500.0, 1000.0 } ) {
         const bool concave( kind == "outer" );
         const double lambda( concave ? R / ( R - a ) : R / ( R + a ) );
         const double g( 2.0 * std::pow( lambda, 1.5 ) / ( 1.0 + lambda ) );
         const double F0( 6.0 * pe::M_PI * mu * V * a * a / h0 * g );
         const OneStep on( oneStep( kind, a, R, h0, V, true ) );
         const OneStep off( oneStep( kind, a, R, h0, V, false ) );
         // the logarithmic terms of the wall coefficient relative to g/eps, and the exponential
         // update (1 - exp(-x))/x = 1 - x/2 + ..., x = K dt / m
         const double eps( h0 / a ), L( std::log( eps ) );
         const double logTerms( ( -L / 5.0 - eps * L / 21.0 ) * eps / g );
         const double x( F0 / V * dt / on.mass );
         const double tol( std::fabs( logTerms ) + x + 1e-12 );
         // the full wall coefficient with the factor: within the exponential update only
         const double Ffull( 6.0 * pe::M_PI * mu * V * a * ( g / eps - L / 5.0 - eps * L / 21.0 ) );
         std::printf( "pe_coupling_wall_load_test cylformula: %s R/a %.0f: g %.6f, F %.9e, formula 6 pi mu V a^2 g/h0 "
                      "%.9e (rel %.3e, tolerance %.3e from the log terms), full coefficient %.9e (rel %.3e)\n",
                      kind.c_str(), R / a, g, on.force, F0, rel( on.force, F0 ), tol, Ffull, rel( on.force, Ffull ) );
         expect( rel( on.force, F0 ) <= tol, kind + ": the one-step force matches 6 pi mu V a^2 g / h0 within the "
                 "stated tolerance" );
         expect( rel( on.force, Ffull ) <= x + 1e-12, kind + ": the one-step force matches the wall coefficient with "
                 "the curvature factor" );
         expect( off.force == 0.0 && on.force > 0.0, kind + ": without the cylinder terms no lubrication, with them a "
                 "slower approach" );
         // the wall is pushed along the approach direction by what resists the sphere's approach
         expect( rel( on.wallForce, on.force ) < 1e-10, kind + ": the wall's lubrication force is minus the sphere's" );
      }
   }
   // g -> 1: a large wall radius against a plane, same gap and speed
   for( const std::string kind : { "bob", "outer" } ) {
      const double R( 1.0e3 * a );
      const OneStep cyl( oneStep( kind, a, R, h0, V, true ) );
      const OneStep plane( oneStep( "plane", a, R, h0, V, true ) );
      const double d( rel( cyl.force, plane.force ) );
      std::printf( "pe_coupling_wall_load_test cylformula: %s R/a = 1000 against a plane: relative difference %.3e "
                   "(a/R = %.1e)\n", kind.c_str(), d, a / R );
      expect( d > 0.0 && d <= 2.0 * a / R, kind + ": a large wall radius approaches the plane, |difference| <= 2 a/R" );
   }
   // the exclusion rule: 2 a > R gives no pair
   {
      const OneStep big( oneStep( "bob", a, 1.9 * a, h0, V, true ) );
      expect( big.force == 0.0, "2 a > R: the sphere-cylinder pair is excluded (no lubrication)" );
      const OneStep ok( oneStep( "bob", a, 2.0 * a, h0, V, true ) );
      expect( ok.force > 0.0, "2 a = R: the pair exists" );
   }
   const double R( 500.0 ), lambdaC( R / ( R - a ) ), gC( 2.0 * std::pow( lambdaC, 1.5 ) / ( 1.0 + lambdaC ) );
   const double eps( h0 / a ), L( std::log( eps ) );
   // the other integration scheme and the other models carry the factor as well
   {
      OneStepOptions o;
      o.scheme = pc::LubricationScheme::explicitCapped;
      const OneStep ex( oneStep( "outer", a, R, h0, V, true, o ) );
      const double Ffull( 6.0 * pe::M_PI * mu * V * a * ( gC / eps - L / 5.0 - eps * L / 21.0 ) );
      expect( rel( ex.force, Ffull ) < 1e-9, "explicit-capped: the force has the wall coefficient with the curvature "
              "factor" );
      o = OneStepOptions();
      o.model = pc::LubricationModel::legacy;
      const OneStep leg( oneStep( "outer", a, R, h0, V, true, o ) );
      expect( rel( leg.force, 6.0 * pe::M_PI * mu * V * a * a / h0 * gC ) < 1e-9, "legacy: 6 pi mu V a^2 g / h" );
      o = OneStepOptions();
      o.wallTerms = false;   // the pair coefficient on a wall pair: the factor on its leading term
      const OneStep nw( oneStep( "outer", a, R, h0, V, true, o ) );
      const double Fpair( 6.0 * pe::M_PI * mu * V * a * ( 0.25 * gC / eps - 9.0 / 40.0 * L - 3.0 / 112.0 * eps * L ) );
      expect( rel( nw.force, Fpair ) < 1e-3, "wallTerms off: the pair coefficient with the factor on its leading term" );
      // the deficit stays zero at the cutoff (the factor also multiplies the subtracted term)
      o = OneStepOptions();
      o.model = pc::LubricationModel::kroupaDeficit;
      const double hCut( 0.5 * a );
      const OneStep atCut( oneStep( "outer", a, R, hCut * ( 1.0 - 1e-7 ), V, true, o ) );
      const OneStep half( oneStep( "outer", a, R, 0.5 * hCut, V, true, o ) );
      std::printf( "pe_coupling_wall_load_test cylformula: deficit, concave: force just inside the cutoff %.3e, at "
                   "half the cutoff %.3e\n", atCut.force, half.force );
      expect( half.force > 0.0 && atCut.force >= 0.0 && atCut.force < 1e-5 * half.force,
              "deficit: the force vanishes continuously at the cutoff" );
   }
   // only the lateral surface: a sphere beyond the end of the bob (no pair); a sphere on the axis of
   // an inner cylinder (no radial direction, no pair)
   {
      OneStepOptions o;
      o.axialOffset = 10.0 * a + 2.0 * a;
      const OneStep beyond( oneStep( "bob", a, R, h0, V, true, o ) );
      expect( beyond.force == 0.0, "beyond the end of the cylinder: no lateral pair" );
      o = OneStepOptions();
      o.cutoffFactor = 4.0;   // a band that reaches the axis of a container of radius 2 a
      const OneStep axis( oneStep( "outer", a, 2.0 * a, a, V, true, o ) );
      expect( axis.force == 0.0 && std::isfinite( axis.wallForce ), "a sphere on the axis of an inner cylinder: no pair, "
              "finite" );
   }
   // the box of a cylinder wall: padded by the band of the largest sphere with the cylinder terms only
   {
      pc::Vec3d off, on;
      OneStepOptions o;
      o.box = &off;
      oneStep( "bob", a, R, h0, V, false, o );
      o.box = &on;
      oneStep( "bob", a, R, h0, V, true, o );
      const double pad( 0.5 * a );   // aabbPadding(a) = cutoffFactor a (no clamp)
      std::printf( "pe_coupling_wall_load_test cylformula: bob box x_max without %.12g, with the cylinder terms "
                   "%.12g\n", off[0], on[0] );
      expect( rel( off[0], R + pe::contactThreshold ) < 1e-14 && rel( on[0], R + pe::contactThreshold + pad ) < 1e-14,
              "the bob's box: unpadded without the cylinder terms, padded by the band of the largest sphere with them" );
   }
   // the model functions directly: g = 1 leaves the coefficient unchanged, the legacy wrench carries the factor
   {
      // independent references (long double, the printed coefficients of Kroupa et al. 2016)
      double worstRef( 0.0 );
      for( const double e : { 1e-4, 1e-2, 0.3 } ) {
         const long double L( std::log( (long double)e ) );
         const long double cw( 1.0L / e - L / 5.0L - e * L / 21.0L );
         const long double cp( 0.25L / e - 9.0L / 40.0L * L - 3.0L / 112.0L * e * L );
         worstRef = std::max( worstRef, double( std::fabs( pe::lubrication::detail::coeffNormal( e, true, 1.0 ) - cw ) / cw ) );
         worstRef = std::max( worstRef, double( std::fabs( pe::lubrication::detail::coeffNormal( e, false, 1.0 ) - cp ) / cp ) );
         worstRef = std::max( worstRef, double( std::fabs( pe::lubrication::detail::coeffNormal( e, true, 0.9 ) -
                                                           ( 0.9L / e - L / 5.0L - e * L / 21.0L ) ) / cw ) );
      }
      std::printf( "pe_coupling_wall_load_test cylformula: coeffNormal against independent references: %.2e\n", worstRef );
      expect( worstRef < 1e-14, "coeffNormal (factor 1 and 0.9) matches the printed wall and pair coefficients" );
      pe::lubrication::ModelConfig cfg = pe::lubrication::currentModelConfig();
      cfg.enabled = true;
      cfg.model = pe::lubrication::modelLegacy;
      cfg.viscosity = 0.2;
      pe::lubrication::PairKinematics k;
      k.n = pe::Vec3( 1, 0, 0 );  k.h = 0.01;  k.r1 = pe::Vec3( -1, 0, 0 );  k.r2 = pe::Vec3( 0, 0, 0 );
      k.v1 = pe::Vec3( -1e-3, 0, 0 );  k.v2 = pe::Vec3();  k.w1 = pe::Vec3();  k.w2 = pe::Vec3();
      k.aRef = 1.0;  k.wall = true;
      const pe::lubrication::PairWrench w1( pe::lubrication::computeWrench( k, cfg ) );
      k.curvature = 0.9;
      const pe::lubrication::PairWrench w9( pe::lubrication::computeWrench( k, cfg ) );
      expect( w1.Fn[0] > 0.0 && rel( w9.Fn[0], 0.9 * w1.Fn[0] ) < 1e-15, "computeWrench (legacy): the force carries "
              "the curvature factor" );
   }
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief A sphere at rest next to a rotating bob: the tangential lubrication drags it.
 */
static void cyltangential()
{
   if( !pc::buildInfo().mobileInfinite ) {
      std::printf( "pe_coupling_wall_load_test cyltangential: skipped (no MOBILE_INFINITE)\n" );
      return;
   }
   double uy[2] = { 0.0, 0.0 };
   for( int on=0; on<2; ++on ) {
      std::unique_ptr<pc::Engine> handle( new pc::Engine() );
      pc::Engine& engine( *handle );
      engine.setFluidViscosity( 0.2 );
      pc::LubricationConfig config;
      config.model = pc::LubricationModel::kroupaDeficit;
      config.cylinderWallTerms = ( on == 1 );
      engine.configureLubrication( config );
      engine.setGravity( zero );
      const pc::MaterialId mat( engine.createMaterial( uniqueName( "wlTan" ), 1.0, 0.0, 0.5, 0.5 ) );
      const pc::BodyId bob( engine.createCylinderWall( zero, zAxis, 5.0, 20.0, mat ) );
      const pc::BodyId sphere( engine.createSphere( pc::Vec3d{ { 5.0 + 0.5 + 0.02, 0.0, 0.0 } }, 0.5, mat ) );
      engine.setWallRotation( bob, 0.1 );
      const double dt( 1.0e-3 );
      double worst( 0.0 ), scale( 0.0 );
      for( int i=0; i<5; ++i ) {
         const pc::BodyState s0( engine.state( sphere ) );
         engine.advance( dt );
         const pc::BodyState s1( engine.state( sphere ) );
         const pc::WallLoad l( engine.wallLoad( bob ) );
         const double dL( angularMomentumZ( s1 ) - angularMomentumZ( s0 ) );
         worst = std::max( worst, std::fabs( dL + l.lubricationTorque[2] * dt ) );
         scale = std::max( scale, std::fabs( dL ) );
         expect( l.contactTorque[2] == 0.0, "no hard contact at this gap" );
      }
      uy[on] = engine.state( sphere ).linearVelocity[1];
      if( on == 1 ) {
         std::printf( "pe_coupling_wall_load_test cyltangential: u_y after 5 steps %.6e, |dL + T_lub dt| %.3e "
                      "(|dL| %.3e)\n", uy[1], worst, scale );
         expect( scale > 0.0 && worst <= 1e-12 * scale, "the bob's lubrication torque is minus the sphere's "
                 "angular momentum change" );
      }
      pe::theWorld()->clear();
   }
   expect( uy[0] == 0.0, "without the cylinder terms a sphere at rest next to the rotating bob stays at rest" );
   expect( uy[1] > 0.0, "with them the lubrication drags it along the bob's surface velocity" );
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief One step of a sphere next to a cylinder wall at a gap; returns the velocity (hex).
 */
static std::string bandStep( bool concave, double gap, bool lub, double fraction, double absBlend )
{
   std::string out;
   {
      std::unique_ptr<pc::Engine> handle( new pc::Engine() );
      pc::Engine& engine( *handle );
      engine.setFluidViscosity( 1.0 );
      pc::LubricationConfig config;
      if( lub ) {
         config.model = pc::LubricationModel::kroupa2016;
         config.cylinderWallTerms = true;
         config.lubricationBlendFraction = fraction;
         config.lubricationBlendHalfWidth = absBlend;
      }
      engine.configureLubrication( config );
      engine.setGravity( zero );
      const pc::MaterialId mat( engine.createMaterial( uniqueName( "wlBand" ), 1000.0, 0.0, 0.1, 0.1 ) );
      const double a( 0.05 ), R( 0.5 );
      // the wall first (its box is computed before the sphere exists), the sphere on the x axis,
      // where the wall's box is tightest
      const pc::BodyId wall( concave ? engine.createInnerCylinderWall( zero, zAxis, R, 2.0, mat )
                                     : engine.createCylinderWall( zero, zAxis, R, 2.0, mat ) );
      (void)wall;
      const double x( concave ? R - a - gap : R + a + gap );
      const pc::BodyId sphere( engine.createSphere( pc::Vec3d{ { x, 0.0, 0.0 } }, a, mat ) );
      engine.setKinematicState( sphere, pc::KinematicState{ engine.state( sphere ).position, unit,
                                                            pc::Vec3d{ { concave ? 1.0e-6 : -1.0e-6, 0.0, 0.0 } },
                                                            zero } );
      engine.advance( 1.0e-3 );
      out = hex( engine.state( sphere ).linearVelocity );
   }
   pe::theWorld()->clear();
   return out;
}

//*************************************************************************************************
/*!\brief One step of a sphere next to a rotating cylinder wall or a plane; returns the tangential
 *        force (along +y) and the torque about the sphere's centre (z) from m dv / dt and I dw / dt.
 *
 * \param kind "bob" (cylinder wall, radius R, rotating with U / R; the sphere outside on +x), "outer"
 *        (inner cylinder wall rotating with U / R; the sphere inside on +x), "plane" (plane x = 0 at
 *        rest; the sphere moves with -U along y).
 */
struct Slide { double force, torque, mass; };

static Slide slideStep( const std::string& kind, double R, double U, double v1, pc::LubricationModel model,
                        pc::LubricationScheme scheme, double density = 1.0e5 )
{
   const double a( 0.5 ), gap( 0.02 ), dt( 1.0e-3 );
   std::unique_ptr<pc::Engine> handle( new pc::Engine() );
   pc::Engine& engine( *handle );
   engine.setFluidViscosity( 0.2 );
   pc::LubricationConfig config;
   config.model = model;
   config.scheme = scheme;
   config.slipCorrection = false;
   config.epsCritical = 1.0e-6;
   config.cylinderWallTerms = true;
   engine.configureLubrication( config );
   engine.setGravity( zero );
   const pc::MaterialId mat( engine.createMaterial( uniqueName( "wlSlide" ), density, 0.0, 0.0, 0.0 ) );
   pc::BodyId sphere( 0 );
   double vy( v1 );
   if( kind == "plane" ) {
      engine.createPlane( pc::Vec3d{ { 1.0, 0.0, 0.0 } }, 0.0, mat );
      sphere = engine.createSphere( pc::Vec3d{ { a + gap, 0.0, 0.0 } }, a, mat );
      vy = -U + v1;
   }
   else {
      const bool outer( kind == "outer" );
      const pc::BodyId wall( outer ? engine.createInnerCylinderWall( zero, zAxis, R, 20.0, mat )
                                   : engine.createCylinderWall( zero, zAxis, R, 20.0, mat ) );
      engine.setWallRotation( wall, U / R );
      sphere = engine.createSphere( pc::Vec3d{ { outer ? R - a - gap : R + a + gap, 0.0, 0.0 } }, a, mat );
   }
   engine.setKinematicState( sphere, pc::KinematicState{ engine.state( sphere ).position, unit,
                                                         pc::Vec3d{ { 0.0, vy, 0.0 } }, zero } );
   const pc::BodyState s0( engine.state( sphere ) );
   engine.advance( dt );
   const pc::BodyState s1( engine.state( sphere ) );
   Slide r;
   r.mass = s0.mass;
   r.force = s0.mass * ( s1.linearVelocity[1] - s0.linearVelocity[1] ) / dt;
   r.torque = 0.4 * s0.mass * a * a * ( s1.angularVelocity[2] - s0.angularVelocity[2] ) / dt;
   pe::theWorld()->clear();
   return r;
}

//! The force on the sphere and the torque about its centre of the sliding deck (a = 0.5, gap 0.02, mu = 0.2, U = 0.1,
//! the default cutoff h_cut = 0.5 a, no slip correction), the bob side, computed here from the wall's resistance
//! coefficients of a translation v_s (Kroupa 2016, eqs 17/18; long double): force 6 pi mu a U C_F(eps) with
//! C_F = 8/15 L + 64/375 eps L, L = -ln eps; torque about the centre -(8 pi mu a^2 U C_T(eps) + (a + gap) F) with
//! C_T = 2/15 L + 86/375 eps L (the model's pure torque n x v_s and the force acting at the wall point, (a + gap)
//! from the centre); the deficit form subtracts C_F, C_T at eps_cut = h_cut / a.
struct SlidingReference { double forceFull, forceDeficit, torqueFull, torqueDeficit; };

static SlidingReference slidingReference()
{
   const long double pi( 3.141592653589793238462643383279502884L );
   const long double a( 0.5L ), gap( 0.02L ), mu( 0.2L ), U( 0.1L ), eps( gap / a ), epsCut( 0.5L );
   const auto cF = []( long double e ) { const long double L( -std::log( e ) ); return 8.0L / 15.0L * L + 64.0L / 375.0L * e * L; };
   const auto cT = []( long double e ) { const long double L( -std::log( e ) ); return 2.0L / 15.0L * L + 86.0L / 375.0L * e * L; };
   const long double fFull( 6.0L * pi * mu * a * U * cF( eps ) );
   const long double fDef( 6.0L * pi * mu * a * U * ( cF( eps ) - cF( epsCut ) ) );
   const long double tFull( -( 8.0L * pi * mu * a * a * U * cT( eps ) + ( a + gap ) * fFull ) );
   const long double tDef( -( 8.0L * pi * mu * a * a * U * ( cT( eps ) - cT( epsCut ) ) + ( a + gap ) * fDef ) );
   SlidingReference r = { double( fFull ), double( fDef ), double( tFull ), double( tDef ) };
   std::printf( "pe_coupling_wall_load_test cylsliding: independent values: force %.10e (full), %.10e (deficit); torque about "
                "the sphere's centre, bob side, %.10e (full), %.10e (deficit)\n", r.forceFull, r.forceDeficit, r.torqueFull,
                r.torqueDeficit );
   // the values of the review (eight digits, i.e. to half a unit of the last digit: 4e-8 relative), as a check of the
   // expressions above
   expect( rel( r.forceFull, 0.32773873 ) < 4e-8 && rel( r.forceDeficit, 0.24690673 ) < 4e-8 &&
           rel( r.torqueFull, -0.22806750 ) < 4e-8 && rel( r.torqueDeficit, -0.16443321 ) < 4e-8,
           "the independent sliding values of the deck (0.32773873 / 0.24690673, -0.22806750 / -0.16443321)" );
   return r;
}

//! The sliding resistance of a rotating wall: its surface velocity is a translation past the sphere.
static void cylsliding()
{
   if( !pc::buildInfo().mobileInfinite ) {
      std::printf( "pe_coupling_wall_load_test cylsliding: skipped (no MOBILE_INFINITE)\n" );
      return;
   }
   const SlidingReference ref( slidingReference() );
   const double a( 0.5 ), U( 0.1 );   // the deck of slidingReference()
   for( const pc::LubricationModel model : { pc::LubricationModel::kroupa2016, pc::LubricationModel::kroupaDeficit } )
   for( const pc::LubricationScheme scheme : { pc::LubricationScheme::semiImplicit, pc::LubricationScheme::explicitCapped } ) {
      const std::string tag( std::string( model == pc::LubricationModel::kroupa2016 ? "full" : "deficit" ) + ", " +
                             ( scheme == pc::LubricationScheme::semiImplicit ? "semi-implicit" : "explicit-capped" ) );
      const Slide plane( slideStep( "plane", 0.0, U, 0.0, model, scheme ) );
      const Slide big( slideStep( "bob", 1000.0 * a, U, 0.0, model, scheme ) );
      const Slide bob( slideStep( "bob", 10.0 * a, U, 0.0, model, scheme ) );
      const Slide outer( slideStep( "outer", 20.0 * a, U, 0.0, model, scheme ) );
      const Slide co( slideStep( "bob", 10.0 * a, U, U, model, scheme ) );   // the sphere moving with the surface
      std::printf( "pe_coupling_wall_load_test cylsliding: %s: force on the sphere: plane %.6e, bob R/a 1000 %.6e, "
                   "bob R/a 10 %.6e, outer R/a 20 %.6e, co-moving %.3e; torque: plane %.6e, bob R/a 1000 %.6e, R/a 10 "
                   "%.6e, outer %.6e, co-moving %.3e\n", tag.c_str(), plane.force, big.force, bob.force, outer.force,
                   co.force, plane.torque, big.torque, bob.torque, outer.torque, co.torque );
      // the independent values of the deck (see slidingReference()); the outer wall touches the sphere on its other
      // side: the torque about the sphere's centre has the same magnitude and the opposite sign
      const bool full( model == pc::LubricationModel::kroupa2016 );
      const double fRef( full ? ref.forceFull : ref.forceDeficit ), tRef( full ? ref.torqueFull : ref.torqueDeficit );
      std::printf( "   reference: force %.8e, torque (bob side) %.8e; relative deviations: force plane %+.1e, R/a 1000 "
                   "%+.1e, R/a 10 %+.1e, outer %+.1e; torque plane %+.1e, R/a 1000 %+.1e, R/a 10 %+.1e, outer (-) %+.1e\n",
                   fRef, tRef, plane.force / fRef - 1.0, big.force / fRef - 1.0, bob.force / fRef - 1.0,
                   outer.force / fRef - 1.0, plane.torque / tRef - 1.0, big.torque / tRef - 1.0, bob.torque / tRef - 1.0,
                   -outer.torque / tRef - 1.0 );
      const double tol( 1e-6 );   // the exponential update of the semi-implicit scheme: K dt / (2 m) = O(1e-8) here
      expect( rel( plane.force, fRef ) < tol && rel( big.force, fRef ) < tol && rel( bob.force, fRef ) < tol &&
              rel( outer.force, fRef ) < tol, tag + ": the sliding force on the sphere (plane, bob R/a = 1000 and 10, "
              "rotating outer wall R/a = 20) equals the independent value" );
      expect( rel( plane.torque, tRef ) < tol && rel( big.torque, tRef ) < tol && rel( bob.torque, tRef ) < tol &&
              rel( -outer.torque, tRef ) < tol, tag + ": the torque about the sphere's centre equals the independent "
              "value (equal magnitude; the outer wall's with the opposite sign)" );
      expect( co.force == 0.0 && std::fabs( co.torque ) < 1e-12 * std::fabs( tRef ), tag + ": a sphere moving with the "
              "wall's surface: no sliding force or torque (round-off)" );
   }
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Symmetry walls: no lubrication pair, frictionless hard contacts; ordinary walls unchanged.
 */
static std::string symmetryWorld( bool lub, pc::LubricationModel model, bool sym, std::vector<pc::Vec3d>* planeLoad )
{
   std::string out;
   {
      std::unique_ptr<pc::Engine> handle( new pc::Engine() );
      pc::Engine& engine( *handle );
      engine.setFluidViscosity( 0.2 );
      pc::LubricationConfig config;
      if( lub ) {
         config.model = model;
         config.cylinderWallTerms = true;
      }
      engine.configureLubrication( config );
      engine.setGravity( zero );
      const pc::MaterialId mat( engine.createMaterial( uniqueName( "wlSym" ), 1000.0, 0.0, 0.5, 0.5 ) );
      // the symmetry plane z = 0 with a sphere sliding, spinning and approaching inside its band; an ordinary
      // plane y = -5 and a rotating bob with a sphere inside each band
      const pc::BodyId sp( engine.createPlane( zAxis, 0.0, mat, 1 ) );
      const pc::BodyId op( engine.createPlane( pc::Vec3d{ { 0.0, 1.0, 0.0 } }, -5.0, mat, 2 ) );
      const pc::BodyId bob( engine.createCylinderWall( pc::Vec3d{ { 20.0, 0.0, 0.0 } }, zAxis, 5.0, 40.0, mat, 3 ) );
      if( sym )
         engine.setSymmetryWall( sp );
      if( pc::buildInfo().mobileInfinite )
         engine.setWallRotation( bob, 0.1 );
      const pc::BodyId s1( engine.createSphere( pc::Vec3d{ { 0.0, 0.0, 0.5 + 0.05 } }, 0.5, mat, 4 ) );
      const pc::BodyId s2( engine.createSphere( pc::Vec3d{ { -10.0, -5.0 + 0.5 + 0.05, 3.0 } }, 0.5, mat, 5 ) );
      const pc::BodyId s3( engine.createSphere( pc::Vec3d{ { 20.0 + 5.55, 0.0, 3.0 } }, 0.5, mat, 6 ) );
      engine.setKinematicState( s1, pc::KinematicState{ engine.state( s1 ).position, unit,
                                                        pc::Vec3d{ { 0.3, 0.1, -0.05 } }, pc::Vec3d{ { 0.2, 0.5, 0.7 } } } );
      engine.setKinematicState( s2, pc::KinematicState{ engine.state( s2 ).position, unit,
                                                        pc::Vec3d{ { 0.3, -0.05, 0.0 } }, pc::Vec3d{ { 0.0, 0.5, 0.7 } } } );
      engine.advance( 1.0e-3 );
      out = hex( engine.state( s1 ).linearVelocity ) + hex( engine.state( s1 ).angularVelocity ) + " |" +
            hex( engine.state( s2 ).linearVelocity ) + hex( engine.state( s2 ).angularVelocity ) + " |" +
            hex( engine.state( s3 ).linearVelocity ) + hex( engine.state( s3 ).angularVelocity );
      if( planeLoad != nullptr ) {
         planeLoad->push_back( engine.wallLoad( sp ).force );
         planeLoad->push_back( engine.wallLoad( op ).force );
      }
      expect( engine.isSymmetryWall( sp ) == sym && !engine.isSymmetryWall( op ), "isSymmetryWall() reads back" );
      expectThrows<std::invalid_argument>( [&]() { engine.setSymmetryWall( s1 ); }, "setSymmetryWall() of a sphere",
                                           "not a wall" );
   }
   pe::theWorld()->clear();
   return out;
}

static std::vector<std::string> split3( const std::string& s )
{
   std::vector<std::string> v;
   std::size_t a( 0 );
   for( int k=0; k<3; ++k ) {
      const std::size_t b( s.find( '|', a ) );
      v.push_back( s.substr( a, b == std::string::npos ? std::string::npos : b - a ) );
      a = ( b == std::string::npos ) ? s.size() : b + 1;
   }
   return v;
}

//! A sphere pressed by gravity against a plane, sliding with 0.3: returns u_x after 20 steps and the plane's load.
static double slideOnPlane( bool sym, pc::Vec3d& load )
{
   double ux( 0.0 );
   {
      std::unique_ptr<pc::Engine> handle( new pc::Engine() );
      pc::Engine& engine( *handle );
      engine.setGravity( pc::Vec3d{ { 0.0, 0.0, -9.81 } } );
      const pc::MaterialId mat( engine.createMaterial( uniqueName( "wlSymF" ), 1000.0, 0.0, 0.5, 0.5 ) );
      const pc::BodyId plane( engine.createPlane( zAxis, 0.0, mat ) );
      if( sym )
         engine.setSymmetryWall( plane );
      const pc::BodyId s( engine.createSphere( pc::Vec3d{ { 0.0, 0.0, 0.05 } }, 0.05, mat ) );
      engine.setKinematicState( s, pc::KinematicState{ engine.state( s ).position, unit,
                                                       pc::Vec3d{ { 0.3, 0.0, 0.0 } }, zero } );
      load = pc::Vec3d{ { 0.0, 0.0, 0.0 } };
      for( int i=0; i<20; ++i ) {
         engine.advance( 1.0e-3 );
         // the largest tangential wall load of the steps (a rolling sphere has none) and the normal load
         const pc::Vec3d f( engine.wallLoad( plane ).force );
         if( std::fabs( f[0] ) > std::fabs( load[0] ) ) load[0] = f[0];
         if( std::fabs( f[1] ) > std::fabs( load[1] ) ) load[1] = f[1];
         load[2] = f[2];
      }
      ux = engine.state( s ).linearVelocity[0];
   }
   pe::theWorld()->clear();
   return ux;
}

static void symmetry()
{
   for( const pc::LubricationModel model : { pc::LubricationModel::kroupa2016, pc::LubricationModel::kroupaDeficit } ) {
      const std::string tag( model == pc::LubricationModel::kroupa2016 ? "full" : "deficit" );
      std::vector<pc::Vec3d> loads;
      const std::vector<std::string> on( split3( symmetryWorld( true, model, true, &loads ) ) );
      const std::vector<std::string> off( split3( symmetryWorld( false, model, true, nullptr ) ) );
      const std::vector<std::string> ordinary( split3( symmetryWorld( true, model, false, nullptr ) ) );
      expect( on[0] == off[0], tag + ": a sphere sliding, spinning and approaching inside the band of a symmetry plane: "
              "bit for bit as lubrication off" );
      expect( on[1] != off[1] && on[2] != off[2], tag + ": an ordinary plane and a cylinder wall in the same world still "
              "lubricate" );
      expect( ordinary[0] != off[0], tag + ": the same plane without the attribute lubricates" );
      expect( loads.size() == 2 && loads[0][0] == 0.0 && loads[0][1] == 0.0 && loads[0][2] == 0.0 && loads[1][1] != 0.0,
              tag + ": the symmetry plane has no lubrication load, the ordinary plane has" );
   }
   pc::Vec3d ls, lo;
   const double us( slideOnPlane( true, ls ) ), uo( slideOnPlane( false, lo ) );
   std::printf( "pe_coupling_wall_load_test symmetry: friction 0.5, sliding with 0.3 for 20 steps: u_x %.17g on the "
                "symmetry plane (load %g %g %g), %.6g on an ordinary plane (load %g %g %g)\n", us, ls[0], ls[1], ls[2], uo,
                lo[0], lo[1], lo[2] );
   expect( us == 0.3 && ls[0] == 0.0 && ls[1] == 0.0 && ls[2] < 0.0, "a symmetry plane: frictionless contact, the "
           "tangential velocity kept, a normal wall load only" );
   expect( uo < 0.3 && lo[0] != 0.0, "an ordinary plane with friction 0.5 brakes the sliding sphere" );
}

//! The attribute across the replacement of the Engine handle, and the records of destroyed walls.
static void symkeep()
{
   // (a) a symmetry plane, a sphere pressed by gravity and sliding with 0.3 (friction 0.5); the handle is replaced
   //     before stepping: the attribute stays with the living wall
   pc::BodyId plane( 0 ), sphere( 0 );
   {
      std::unique_ptr<pc::Engine> handle( new pc::Engine() );
      pc::Engine& engine( *handle );
      engine.setGravity( pc::Vec3d{ { 0.0, 0.0, -9.81 } } );
      const pc::MaterialId mat( engine.createMaterial( uniqueName( "wlKeep" ), 1000.0, 0.0, 0.5, 0.5 ) );
      plane = engine.createPlane( zAxis, 0.0, mat );
      engine.setSymmetryWall( plane );
      sphere = engine.createSphere( pc::Vec3d{ { 0.0, 0.0, 0.05 } }, 0.05, mat );
      engine.setKinematicState( sphere, pc::KinematicState{ engine.state( sphere ).position, unit,
                                                            pc::Vec3d{ { 0.3, 0.0, 0.0 } }, zero } );
   }
   {
      std::unique_ptr<pc::Engine> handle( new pc::Engine() );
      pc::Engine& engine( *handle );
      expect( engine.isSymmetryWall( plane ), "the attribute is kept across the replacement of the Engine handle" );
      double ft( 0.0 ), fn( 0.0 );
      for( int i=0; i<20; ++i ) {
         engine.advance( 1.0e-3 );
         const pc::WallLoad l( engine.wallLoad( plane ) );
         ft = std::max( ft, std::max( std::fabs( l.force[0] ), std::fabs( l.force[1] ) ) );
         fn = l.contactForce[2];
      }
      std::printf( "pe_coupling_wall_load_test symkeep: after the handle replacement u_x %.17g, largest tangential wall "
                   "load %g, normal %g\n", engine.state( sphere ).linearVelocity[0], ft, fn );
      expect( engine.state( sphere ).linearVelocity[0] == 0.3 && ft == 0.0 && fn < 0.0, "after the handle replacement: "
              "the contact with the plane is frictionless (the velocity kept, a normal load only)" );
   }
   pe::theWorld()->clear();
   // (b) the record of a wall destroyed natively is dropped when the attribute is next set
   {
      std::unique_ptr<pc::Engine> handle( new pc::Engine() );
      pc::Engine& engine( *handle );
      const pc::MaterialId mat( engine.createMaterial( uniqueName( "wlPrune" ), 1000.0, 0.0, 0.5, 0.5 ) );
      pe::PlaneID native( pe::createPlane( 901, pe::Vec3( 0, 0, 1 ), -3.0, pe::MaterialID( mat ) ) );
      const pc::BodyId gone( native->getSystemID() );
      engine.setSymmetryWall( gone );
      pe::destroy( native );
      const bool stale( pe::wallattr::anySymmetry() );
      const pc::BodyId other( engine.createPlane( zAxis, 0.0, mat ) );
      engine.setSymmetryWall( other );
      const std::vector<pe::id_t> marked( pe::wallattr::symmetryWalls() );
      engine.setSymmetryWall( other, false );
      std::printf( "pe_coupling_wall_load_test symkeep: after a native destroy the stale record %s; marking another "
                   "wall leaves %zu record(s); unmarking it, anySymmetry() %d\n", stale ? "remains" : "is gone",
                   marked.size(), int( pe::wallattr::anySymmetry() ) );
      expect( marked.size() == 1 && marked[0] == pe::id_t( other ), "the record of the destroyed wall is dropped when "
              "the attribute is set" );
      expect( !pe::wallattr::anySymmetry(), "no record left: the hot paths skip the lookup again" );
   }
   pe::theWorld()->clear();
}
//*************************************************************************************************


//*************************************************************************************************
#if PE_COUPLING_TEST_OP
/*!\brief A sphere touching a plane (gap 0) with pe's orthogonal-projection relaxation models: the
 *        frictionless contact (mu == 0) of a symmetry plane or of a material with friction 0.
 *
 * Incoming (v_z = -1): the first sweep's trial impulse is purely normal (tangential components
 * exactly zero) and positive; with mu = 0 the cone test 0 < 0 fails and the dynamic branch must not
 * divide by the zero tangential magnitude. The result equals that of an ordinary plane (friction
 * 0.5: the static branch) bit for bit.
 * Separating (v_z = +1, without and with tangential motion and spin): the trial impulse is tensile;
 * the frictionless cone is the half-line p_n >= 0, so the projection is zero: the sphere leaves with
 * its velocity unchanged and the wall takes no load (pe's dual-cone test divides by mu^2 = 0 and
 * never holds; before, the dynamic branch kept the tensile impulse).
 * Returns the hexfloat state and wall load; \a st and \a l receive them.
 */
static std::string opImpact( bool sym, double friction, const pc::Vec3d& v0, const pc::Vec3d& w0, bool approximate,
                             pc::BodyState& st, pc::WallLoad& l )
{
   std::string out;
   {
      std::unique_ptr<pc::Engine> handle( new pc::Engine() );
      pc::Engine& engine( *handle );
      engine.setGravity( zero );
      pe::theCollisionSystem()->setRelaxationModel( approximate
         ? CollisionSystemType::ApproximateInelasticCoulombContactByOrthogonalProjections
         : CollisionSystemType::InelasticCoulombContactByOrthogonalProjections );
      const pc::MaterialId mat( engine.createMaterial( uniqueName( "wlOp" ), 1000.0, 0.0, friction, friction ) );
      const pc::BodyId plane( engine.createPlane( zAxis, 0.0, mat ) );
      if( sym )
         engine.setSymmetryWall( plane );
      const pc::BodyId s( engine.createSphere( pc::Vec3d{ { 0.0, 0.0, 0.05 } }, 0.05, mat ) );
      engine.setKinematicState( s, pc::KinematicState{ engine.state( s ).position, unit, v0, w0 } );
      engine.advance( 1.0e-3 );
      st = engine.state( s );
      l = engine.wallLoad( plane );
      out = hex( st.position ) + hex( st.linearVelocity ) + hex( st.angularVelocity ) + hex( l.force ) + hex( l.torque );
      // back to the solver's default for the next case
      pe::theCollisionSystem()->setRelaxationModel( CollisionSystemType::ApproximateInelasticCoulombContactByDecoupling );
   }
   pe::theWorld()->clear();
   return out;
}

static std::string opTag( bool sym, double friction, bool approximate )
{
   return std::string( sym ? "symmetry plane (friction 0.5)" : ( friction == 0.0 ? "ordinary plane, friction 0"
                                                                                 : "ordinary plane, friction 0.5" ) ) +
          ", " + ( approximate ? "ApproximateInelasticCoulombContactByOrthogonalProjections"
                               : "InelasticCoulombContactByOrthogonalProjections" );
}

static bool finiteState( const pc::BodyState& st, const pc::WallLoad& l )
{
   bool finite( true );
   for( int k=0; k<3; ++k )
      finite = finite && std::isfinite( st.position[k] ) && std::isfinite( st.linearVelocity[k] ) &&
               std::isfinite( st.angularVelocity[k] ) && std::isfinite( l.force[k] ) && std::isfinite( l.torque[k] );
   return finite;
}

//! The incoming normal impact (v_z = -1).
static std::string normalImpact( bool sym, bool approximate )
{
   pc::BodyState st;
   pc::WallLoad l;
   const std::string out( opImpact( sym, 0.5, pc::Vec3d{ { 0.0, 0.0, -1.0 } }, zero, approximate, st, l ) );
   const std::string tag( opTag( sym, 0.5, approximate ) );
   std::printf( "pe_coupling_wall_load_test opnormal: incoming, %s: v %g %g %g, w %g %g %g, wall force %g %g %g\n",
                tag.c_str(), st.linearVelocity[0], st.linearVelocity[1], st.linearVelocity[2], st.angularVelocity[0],
                st.angularVelocity[1], st.angularVelocity[2], l.force[0], l.force[1], l.force[2] );
   expect( finiteState( st, l ), tag + ": a purely normal impact gives a finite state and wall load" );
   // (the iterative relaxation stops at its convergence threshold: |v_z| about 8e-5 of the impact speed 1)
   expect( std::fabs( st.linearVelocity[2] ) < 1e-3, tag + ": the normal velocity is stopped (to the relaxation's "
           "convergence, 1e-3 of the impact speed)" );
   expect( st.linearVelocity[0] == 0.0 && st.linearVelocity[1] == 0.0 && st.angularVelocity[0] == 0.0 &&
           st.angularVelocity[1] == 0.0 && st.angularVelocity[2] == 0.0 && l.force[0] == 0.0 && l.force[1] == 0.0,
           tag + ": no tangential velocity, spin or tangential wall load" );
   return out;
}

//! A sphere touching the plane and leaving it with \a v0, \a w0 (frictionless: a symmetry plane, or friction 0).
static std::string separating( bool sym, const pc::Vec3d& v0, const pc::Vec3d& w0, bool approximate, const char* what )
{
   const double friction( sym ? 0.5 : 0.0 );
   pc::BodyState st;
   pc::WallLoad l;
   const std::string out( opImpact( sym, friction, v0, w0, approximate, st, l ) );
   const std::string tag( std::string( what ) + ", " + opTag( sym, friction, approximate ) );
   std::printf( "pe_coupling_wall_load_test opnormal: %s: v %.17g %.17g %.17g, w %g %g %g, wall force %g %g %g, "
                "torque %g %g %g\n", tag.c_str(), st.linearVelocity[0], st.linearVelocity[1], st.linearVelocity[2],
                st.angularVelocity[0], st.angularVelocity[1], st.angularVelocity[2], l.force[0], l.force[1], l.force[2],
                l.torque[0], l.torque[1], l.torque[2] );
   expect( l.available && finiteState( st, l ), tag + ": finite, the wall load available" );
   bool kept( true ), unloaded( true );
   for( int k=0; k<3; ++k ) {
      kept = kept && st.linearVelocity[k] == v0[k] && st.angularVelocity[k] == w0[k];
      unloaded = unloaded && l.force[k] == 0.0 && l.torque[k] == 0.0 && l.contactForce[k] == 0.0 &&
                 l.contactTorque[k] == 0.0;
   }
   expect( kept, tag + ": the separating sphere keeps its velocity and spin exactly (no tensile impulse)" );
   expect( unloaded, tag + ": the wall takes no load" );
   return out;
}

static void opnormal( const char* solver )
{
   const pc::Vec3d up{ { 0.0, 0.0, 1.0 } }, slideUp{ { 0.3, -0.2, 1.0 } }, spin{ { 0.4, 0.7, 0.5 } };
   for( const bool approximate : { true, false } ) {
      const std::string mode( std::string( solver ) + ( approximate ? ", approximate" : ", exact" ) +
                              " orthogonal projections: " );
      const std::string sym( normalImpact( true, approximate ) ), ordinary( normalImpact( false, approximate ) );
      expect( sym == ordinary, mode + "the normal impact on the symmetry plane equals that on an ordinary plane bit "
              "for bit" );
      const std::string symUp( separating( true, up, zero, approximate, "separating" ) );
      const std::string zeroUp( separating( false, up, zero, approximate, "separating" ) );
      expect( symUp == zeroUp, mode + "a sphere leaving the symmetry plane equals one leaving a plane of friction 0 bit "
              "for bit" );
      const std::string symSlide( separating( true, slideUp, spin, approximate, "separating, sliding and spinning" ) );
      const std::string zeroSlide( separating( false, slideUp, spin, approximate, "separating, sliding and spinning" ) );
      expect( symSlide == zeroSlide, mode + "a sliding, spinning sphere leaving the symmetry plane equals one leaving a "
              "plane of friction 0 bit for bit" );
   }
}
#endif
//*************************************************************************************************


//*************************************************************************************************
/*!\brief The first native world step (no Engine::advance()) with the wall created before the sphere: a
 *        cylinder pair just inside the end of its blend band (f = 0.5) is found (the plane: planefirst()).
 */
static void nativeFirst( const std::string& kind, double gap, bool lub, std::string& out, double& weightEnd )
{
   const double a( 0.5 );
   {
      std::unique_ptr<pc::Engine> handle( new pc::Engine() );
      pc::Engine& engine( *handle );
      engine.setFluidViscosity( 0.2 );
      pc::LubricationConfig config;
      if( lub ) {
         config.model = pc::LubricationModel::kroupa2016;
         config.cylinderWallTerms = true;
         config.lubricationBlendFraction = 0.5;
      }
      engine.configureLubrication( config );
      engine.setGravity( zero );
      const pc::MaterialId mat( engine.createMaterial( uniqueName( "wlNat" ), 1000.0, 0.0, 0.1, 0.1 ) );
      pc::BodyId sphere( 0 );
      if( kind == "bob" ) {
         engine.createCylinderWall( zero, zAxis, 5.0, 20.0, mat );
         sphere = engine.createSphere( pc::Vec3d{ { 5.0 + a + gap, 0.0, 0.0 } }, a, mat );
      }
      else {
         engine.createPlane( pc::Vec3d{ { 1.0, 0.0, 0.0 } }, 0.0, mat );
         sphere = engine.createSphere( pc::Vec3d{ { a + gap, 0.0, 0.0 } }, a, mat );
      }
      engine.setKinematicState( sphere, pc::KinematicState{ engine.state( sphere ).position, unit,
                                                            pc::Vec3d{ { -1.0e-6, 0.0, 0.0 } }, zero } );
      pe::theWorld()->simulationStep( 1.0e-3 );   // a native world step: no Engine::advance()
      out = hex( engine.state( sphere ).linearVelocity );
   }
   pe::theWorld()->clear();
   weightEnd = 0.0;
}

static void nativefirst()
{
   const double ct( pe::contactThreshold ), h( 0.25 ), f( 0.5 ), end( ct + ( 1.0 + f ) * h ), delta( 1e-4 * f * h );
   double w( 0.0 );
   std::string inL, inO, outL, outO;
   nativeFirst( "bob", end - delta, true, inL, w );
   nativeFirst( "bob", end - delta, false, inO, w );
   nativeFirst( "bob", end + delta, true, outL, w );
   nativeFirst( "bob", end + delta, false, outO, w );
   expect( inL != inO, "native first step, bob created first: the pair just inside the end of the ramp (f = 0.5) is "
           "lubricated" );
   expect( outL == outO, "native first step, bob created first: just beyond the end of the ramp bit for bit as off" );
}

//! The upper z bound of the (only) plane's detection box.
static double planeBoxTop()
{
   for( pe::World::Iterator b = pe::theWorld()->begin(); b != pe::theWorld()->end(); ++b )
      if( b->getType() == pe::planeType )
         return b->getAABB()[5];
   return std::nan( "" );
}

//! A fresh process (no sphere radius registered yet), a plane z = 0 created before the first sphere, f = 0.5 (a = 0.5,
//! h_cut = 0.25), the sphere just inside the end of the ramp (gap 0.375): native world steps (\a native) or
//! Engine::advance(); the velocities after the first and the second step, lubrication on and off. A +z plane: its
//! orientation is the unit quaternion, so the normal rebuilt from it after a step is (0, 0, 1) exactly and the box
//! stays bounded (a +x plane's rebuilt normal can get a round-off z component, and PlaneBase::calcBoundingBox() then
//! makes the box unbounded, which would find the pair without any padding). The box's upper bound is asserted finite.
static void planefirst( bool native )
{
   const double a( 0.5 ), h( 0.25 ), f( 0.5 ), gap( pe::contactThreshold + ( 1.0 + f ) * h - 1e-4 * f * h );
   expect( pe::lubrication::getMaxSphereRadius() == 0.0, "a fresh process: no sphere radius registered yet" );
   std::vector<std::string> on, off;
   std::vector<double> box;   // the plane's box top of the lubrication-on run: at creation and after each step
   for( const bool lub : { true, false } ) {   // lubrication on first: its plane is created before any sphere exists
      {
         std::unique_ptr<pc::Engine> handle( new pc::Engine() );
         pc::Engine& engine( *handle );
         engine.setFluidViscosity( 0.2 );
         pc::LubricationConfig config;
         if( lub ) {
            config.model = pc::LubricationModel::kroupa2016;
            config.lubricationBlendFraction = f;
         }
         engine.configureLubrication( config );
         engine.setGravity( zero );
         const pc::MaterialId mat( engine.createMaterial( uniqueName( "wlPlaneFirst" ), 1000.0, 0.0, 0.1, 0.1 ) );
         engine.createPlane( zAxis, 0.0, mat );
         if( lub )
            box.push_back( planeBoxTop() );
         const pc::BodyId sphere( engine.createSphere( pc::Vec3d{ { 0.0, 0.0, a + gap } }, a, mat ) );
         engine.setKinematicState( sphere, pc::KinematicState{ engine.state( sphere ).position, unit,
                                                               pc::Vec3d{ { 0.0, 0.0, -1.0e-6 } }, zero } );
         for( int i=0; i<2; ++i ) {
            if( native )
               pe::theWorld()->simulationStep( 1.0e-3 );   // a native world step: no Engine::advance()
            else
               engine.advance( 1.0e-3 );
            ( lub ? on : off ).push_back( hex( engine.state( sphere ).linearVelocity ) );
            if( lub )
               box.push_back( planeBoxTop() );
         }
      }
      pe::theWorld()->clear();
   }
   std::printf( "pe_coupling_wall_load_test planefirst-%s: a plane created before the first sphere, the pair just inside "
                "the end of the ramp of f = 0.5: first step %s, second step %s; the plane's box top %g at creation, "
                "%g and %g after the steps\n", native ? "native" : "engine", on[0] != off[0] ? "found" : "missed",
                on[1] != off[1] ? "found" : "missed", box[0], box[1], box[2] );
   expect( box.size() == 3 && std::isfinite( box[0] ) && std::isfinite( box[1] ) && std::isfinite( box[2] ),
           "the plane's box stays bounded (the pair is found through the padding, not through an unbounded box)" );
   expect( box[0] == pe::contactThreshold && box[1] > box[0] && box[2] == box[1], "the plane's box: the contact "
           "threshold only at its creation (no sphere registered), padded from the end of the first step on" );
   if( native ) {
      // pe's accepted native behaviour: the plane's box is computed at its creation (no sphere registered: no film
      // padding) and again at the end of every pe step (with the sphere's radius)
      expect( on[0] == off[0], "native: the first world step misses the pair (bit for bit as lubrication off)" );
      expect( on[1] != off[1], "native: from the second world step on the pair is found (the box recomputed at the end "
              "of the first step)" );
   }
   else {
      expect( on[0] != off[0], "Engine::advance() (the plane boxes refreshed before stepping): the first step finds "
              "the pair" );
   }
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief A movable cylinder (not a wall): no sphere-cylinder lubrication pair.
 */
static std::string movableStep( bool cyl, double* boxY = nullptr )
{
   std::string out;
   {
      std::unique_ptr<pc::Engine> handle( new pc::Engine() );
      pc::Engine& engine( *handle );
      engine.setFluidViscosity( 0.2 );
      pc::LubricationConfig config;
      config.model = pc::LubricationModel::kroupa2016;
      config.cylinderWallTerms = cyl;
      engine.configureLubrication( config );
      engine.setGravity( zero );
      const pc::MaterialId mat( engine.createMaterial( uniqueName( "wlMov" ), 1000.0, 0.0, 0.1, 0.1 ) );
      // a native, movable cylinder along x (radius 2, length 4) and a sphere at a gap of 0.02 from its lateral surface
      const pe::CylinderID c( pe::createCylinder( 900, pe::Vec3( 0, 0, 0 ), 2.0, 4.0, pe::MaterialID( mat ) ) );
      const pc::BodyId cid( c->getSystemID() );
      const pc::BodyId s( engine.createSphere( pc::Vec3d{ { 0.0, 2.0 + 0.5 + 0.02, 0.0 } }, 0.5, mat ) );
      engine.setKinematicState( s, pc::KinematicState{ engine.state( s ).position, unit,
                                                       pc::Vec3d{ { 0.0, -1.0e-3, 0.0 } }, zero } );
      engine.advance( 1.0e-3 );
      out = hex( engine.state( s ).linearVelocity );
      if( boxY != nullptr )
         *boxY = engine.state( cid ).aabbMax[1];   // the box after the step (recomputed by the integration)
   }
   pe::theWorld()->clear();
   return out;
}
//*************************************************************************************************


//! A fresh process: the bob is created before any sphere exists (its box without the band), the sphere just inside
//! the end of the ramp of f = 0.5: the box recomputed by advance() finds the pair in the first step.
static void cylfirst()
{
   const double a( 0.05 ), R( 0.5 ), h( 0.5 * a ), f( 0.5 );
   std::unique_ptr<pc::Engine> handle( new pc::Engine() );
   pc::Engine& engine( *handle );
   engine.setFluidViscosity( 1.0 );
   pc::LubricationConfig config;
   config.model = pc::LubricationModel::kroupa2016;
   config.cylinderWallTerms = true;
   config.lubricationBlendFraction = f;
   engine.configureLubrication( config );
   engine.setGravity( zero );
   const pc::MaterialId mat( engine.createMaterial( "wlFirst", 1000.0, 0.0, 0.1, 0.1 ) );
   const pc::BodyId bob( engine.createCylinderWall( zero, zAxis, R, 2.0, mat ) );
   const double gap( pe::contactThreshold + ( 1.0 + f ) * h - 1e-4 * f * h );
   const pc::BodyId sphere( engine.createSphere( pc::Vec3d{ { R + a + gap, 0.0, 0.0 } }, a, mat ) );
   engine.setKinematicState( sphere, pc::KinematicState{ engine.state( sphere ).position, unit,
                                                         pc::Vec3d{ { -1.0e-6, 0.0, 0.0 } }, zero } );
   engine.advance( 1.0e-3 );
   expect( engine.wallLoad( bob ).lubricationForce[0] != 0.0, "the bob created before the first sphere: the pair "
           "just inside the end of the ramp is found in the first step" );
   pe::theWorld()->clear();
}

static void cylband()
{
   const double ct( pe::contactThreshold ), a( 0.05 ), h( 0.5 * a );
   for( const bool concave : { false, true } ) {
      for( const double f : { 0.2, 0.5 } ) {
         const std::string tag( std::string( concave ? "outer wall" : "bob" ) + ", f = " + std::to_string( f ) );
         const double end( ct + ( 1.0 + f ) * h ), delta( 1e-4 * f * h );
         expect( bandStep( concave, end - delta, true, f, 1e-3 ) != bandStep( concave, end - delta, false, 0.0, 1e-3 ),
                 tag + ": just inside the end of the ramp the pair is found and lubricated" );
         expect( bandStep( concave, end + delta, true, f, 1e-3 ) == bandStep( concave, end + delta, false, 0.0, 1e-3 ),
                 tag + ": just beyond the end of the ramp the step equals lubrication off bit for bit" );
         const double start( ct + ( 1.0 - f ) * h );
         expect( bandStep( concave, start - delta, true, f, 1e-3 ) == bandStep( concave, start - delta, true, 0.0, 0.0 ),
                 tag + ": just below the start of the ramp the full weight, bit for bit as a sharp band" );
         expect( bandStep( concave, start + delta, true, f, 1e-3 ) != bandStep( concave, start + delta, true, 0.0, 0.0 ),
                 tag + ": just above the start of the ramp the weight is below 1" );
      }
   }
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief The restart scenario: a plane, a rotating bob, a sphere next to both (cylinder terms).
 */
static pc::BodyId cpSetup( pc::Engine& engine, pc::BodyId& plane, pc::BodyId& bob )
{
   engine.setFluidViscosity( 0.5 );
   pc::LubricationConfig config;
   config.model = pc::LubricationModel::kroupaDeficit;
   config.cylinderWallTerms = true;
   config.lubricationBlendFraction = 0.1;
   engine.configureLubrication( config );
   engine.setGravity( pc::Vec3d{ { 0.0, 0.0, -9.81 } } );
   const pc::MaterialId mat( engine.createMaterial( "wlCp", 1000.0, 0.0, 0.5, 0.5 ) );
   plane = engine.createPlane( zAxis, 0.0, mat, 1 );
   engine.setSymmetryWall( plane );   // not part of the checkpoint: set again by the restart
   bob = engine.createCylinderWall( pc::Vec3d{ { 0.0, 0.0, 0.5 } }, zAxis, 0.5, 1.0, mat, 2 );
   const pc::BodyId sphere( engine.createSphere( pc::Vec3d{ { 0.56, 0.0, 0.06 } }, 0.05, mat, 3 ) );
   engine.setWallRotation( bob, 3.0 );
   return sphere;
}

static std::string cpLine( pc::Engine& engine, pc::BodyId sphere, pc::BodyId plane, pc::BodyId bob )
{
   const pc::BodyState s( engine.state( sphere ) );
   const pc::WallLoad lp( engine.wallLoad( plane ) ), lb( engine.wallLoad( bob ) );
   return hex( s.position ) + hex( s.linearVelocity ) + hex( s.angularVelocity ) + " |" + hex( lp.force ) +
          hex( lp.torque ) + hex( lp.lubricationForce ) + " |" + hex( lb.force ) + hex( lb.torque ) +
          hex( lb.lubricationTorque );
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief The cylinder-terms scenario of the api/native equivalence (30 steps, hexadecimal).
 */
static std::vector<std::string> nativeScenario( pc::Engine& engine )
{
   engine.setGravity( zero );
   engine.setFluidViscosity( 0.5 );
   const pc::MaterialId mat( engine.createMaterial( "wlNative", 1000.0, 0.0, 0.5, 0.5 ) );
   const pc::BodyId bob( engine.createCylinderWall( zero, zAxis, 0.5, 2.0, mat, 1 ) );
   engine.createInnerCylinderWall( zero, zAxis, 1.0, 2.0, mat, 2 );
   const pc::BodyId s1( engine.createSphere( pc::Vec3d{ { 0.56, 0.0, 0.0 } }, 0.05, mat, 3 ) );
   const pc::BodyId s2( engine.createSphere( pc::Vec3d{ { -0.94, 0.0, 0.0 } }, 0.05, mat, 4 ) );
   engine.setKinematicState( s1, pc::KinematicState{ engine.state( s1 ).position, unit,
                                                     pc::Vec3d{ { -0.1, 0.0, 0.0 } }, zero } );
   engine.setKinematicState( s2, pc::KinematicState{ engine.state( s2 ).position, unit,
                                                     pc::Vec3d{ { -0.1, 0.0, 0.0 } }, zero } );
   if( pc::buildInfo().mobileInfinite )
      engine.setWallRotation( bob, 2.0 );
   std::vector<std::string> lines;
   for( int i=0; i<30; ++i ) {
      engine.advance( 1.0e-3 );
      lines.push_back( hex( engine.state( s1 ).position ) + hex( engine.state( s1 ).linearVelocity ) +
                       hex( engine.state( s2 ).position ) + hex( engine.state( s2 ).linearVelocity ) +
                       hex( engine.wallLoad( bob ).torque ) );
   }
   return lines;
}

static pc::LubricationConfig nativeConfig()
{
   pc::LubricationConfig config;
   config.model = pc::LubricationModel::kroupaDeficit;
   config.cylinderWallTerms = true;
   return config;
}
//*************************************************************************************************


int main( int argc, char** argv )
{
   const std::string mode( argc > 1 ? argv[1] : "" );
   if( mode == "weight" ) {
      weight( "HardContactAndFluid" );
   }
   else if( mode == "plainweight" ) {
      weight( "HardContactSemiImplicitTimesteppingSolvers" );
   }
   else if( mode == "angmom" ) {
      angmom();
   }
   else if( mode == "lubplane" ) {
      lubplane();
   }
   else if( mode == "cylformula" ) {
      cylformula();
   }
   else if( mode == "cyltangential" ) {
      cyltangential();
   }
   else if( mode == "cylband" ) {
      cylband();
   }
   else if( mode == "cylfirst" ) {
      cylfirst();
   }
   else if( mode == "cylsliding" ) {
      cylsliding();
   }
   else if( mode == "symmetry" ) {
      symmetry();
   }
   else if( mode == "nativefirst" ) {
      nativefirst();
   }
   else if( mode == "planefirst-native" || mode == "planefirst-engine" ) {
      planefirst( mode == "planefirst-native" );
   }
   else if( mode == "symkeep" ) {
      symkeep();
   }
#if PE_COUPLING_TEST_OP
   else if( mode == "opnormal" ) {
      opnormal( "HardContactAndFluid" );
   }
   else if( mode == "plainopnormal" ) {
      opnormal( "HardContactSemiImplicitTimesteppingSolvers" );
   }
#endif
   else if( mode == "movable" ) {
      double box( 0.0 );
      expect( movableStep( true, &box ) == movableStep( false ), "a movable cylinder forms no sphere-cylinder pair (bit "
              "for bit as without the cylinder terms)" );
      expect( rel( box, 2.0 + pe::contactThreshold ) < 1e-12, "a movable cylinder's box is not padded by the band" );
   }
   else if( mode == "refuse" ) {
      // a build whose constraint solver does not record the impulses walls receive
      pc::Engine engine;
      const pc::MaterialId mat( engine.createMaterial( "wlRefuse", 1000.0, 0.0, 0.1, 0.1 ) );
      const pc::BodyId plane( engine.createPlane( zAxis, 0.0, mat ) );
      engine.createSphere( pc::Vec3d{ { 0.0, 0.0, 0.05 } }, 0.05, mat );
      engine.advance( 1.0e-3 );
      expect( pc::buildInfo().wallLoads == false, "BuildInfo::wallLoads is false for this solver" );
      expectThrows<std::runtime_error>( [&]() { engine.wallLoad( plane ); }, "wallLoad() with a solver that records "
                                        "nothing", "HardContactAndFluid" );
      expect( pc::buildInfo().symmetryWalls == false, "BuildInfo::symmetryWalls is false for this solver" );
      expectThrows<std::runtime_error>( [&]() { engine.setSymmetryWall( plane ); }, "setSymmetryWall() with a solver "
                                        "that keeps the material friction", "HardContactSemiImplicitTimesteppingSolvers" );
      expect( !engine.isSymmetryWall( plane ) && !pe::wallattr::anySymmetry(), "the refused wall is not marked" );
      engine.setSymmetryWall( plane, false );   // unmarking is accepted
      expect( !engine.isSymmetryWall( plane ), "unmarking is accepted" );
   }
   else if( ( mode == "cpwrite" || mode == "cpread" ) && argc > 3 &&
            !( pc::buildInfo().mobileInfinite && pc::buildInfo().checkpointsSupported ) ) {
      std::printf( "pe_coupling_wall_load_test %s: skipped (mobile infinite %d, checkpoints %d)\n", mode.c_str(),
                   int( pc::buildInfo().mobileInfinite ), int( pc::buildInfo().checkpointsSupported ) );
   }
   else if( ( mode == "cpwrite" || mode == "cpread" ) && argc > 3 ) {
      pc::Engine engine;
      pc::BodyId plane( 0 ), bob( 0 );
      const pc::BodyId sphere( cpSetup( engine, plane, bob ) );
      if( mode == "cpwrite" ) {
         for( int i=0; i<8; ++i ) engine.advance( 1.0e-3 );
         {
            std::ofstream cp( argv[2] );
            engine.writeCheckpoint( cp );
         }
         std::ofstream ref( argv[3] );
         bool lubBob( false );
         for( int i=0; i<8; ++i ) {
            engine.advance( 1.0e-3 );
            ref << cpLine( engine, sphere, plane, bob ) << '\n';
            lubBob = lubBob || engine.wallLoad( bob ).lubricationTorque[2] != 0.0;
         }
         expect( lubBob, "the restart scenario has a lubricated sphere-cylinder pair after the checkpoint" );
      }
      else {
         {
            std::ifstream cp( argv[2] );
            engine.readCheckpoint( cp );
         }
         const pc::WallLoad none( engine.wallLoad( bob ) );
         expect( !none.available && none.torque[2] == 0.0, "after readCheckpoint() no wall load until advance()" );
         std::ifstream ref( argv[3] );
         int lines( 0 );
         for( int i=0; i<8; ++i ) {
            engine.advance( 1.0e-3 );
            std::string line;
            std::getline( ref, line );
            lines += ( !line.empty() && line == cpLine( engine, sphere, plane, bob ) ) ? 1 : 0;
         }
         expect( lines == 8, "the restart continues the states and the wall loads bit for bit (" +
                 std::to_string( lines ) + " of 8 steps)" );
      }
   }
   else if( mode == "api" && argc > 2 ) {
      pc::Engine engine;
      engine.configureLubrication( nativeConfig() );
      const std::vector<std::string> lines( nativeScenario( engine ) );
      std::ofstream out( argv[2] );
      for( const std::string& l : lines ) out << l << '\n';
   }
#if PE_COUPLING_TEST_NATIVE
   else if( mode == "native" && argc > 3 ) {
      {
         std::ofstream deck( argv[3] );
         deck << "{\n  \"lubricationEnabled_\": true,\n  \"lubricationModel_\": \"kroupaDeficit\",\n"
                 "  \"lubricationCylinderWallTerms_\": true\n}\n";
      }
      pe::SimulationConfig::loadFromFile( argv[3] );
      pe::SimulationConfig& config( pe::SimulationConfig::getInstance() );
      expect( config.getLubricationCylinderWallTerms(), "the deck's lubricationCylinderWallTerms_ is read" );
      pe::applyOptionalLubricationParams( *pe::theCollisionSystem(), config );
      pc::Engine engine;
      expect( engine.lubrication().cylinderWallTerms, "the deck's switch reads back through lubrication()" );
      const std::vector<std::string> lines( nativeScenario( engine ) );
      std::ifstream in( argv[2] );
      std::vector<std::string> api;
      for( std::string l; std::getline( in, l ); ) api.push_back( l );
      expect( api.size() == 30 && lines == api, "native and API configuration of the cylinder terms: the same "
              "trajectory bit for bit" );
   }
#endif
   else {
      std::fprintf( stderr, "usage: %s weight | plainweight | angmom | lubplane | cylformula | cyltangential | "
                    "cylband | cylfirst | cylsliding | symmetry | symkeep | opnormal | plainopnormal | nativefirst | "
                    "planefirst-native | planefirst-engine | movable | refuse | cpwrite <cp> <ref> | cpread <cp> <ref> | "
                    "api <file> | native <api> <deck>\n", argv[0] );
      return 2;
   }
   std::printf( "pe_coupling_wall_load_test %s: %s (%d failed checks)\n", mode.c_str(),
                coupling_test::failures() ? "FAILED" : "PASSED", coupling_test::failures() );
   return coupling_test::failures() ? 1 : 0;
}
