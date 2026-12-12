//=================================================================================================
/*!
 *  \file pe/core/lubrication/Params.h
 *  \brief Lightweight access to runtime lubrication parameters and switches
 *
 *  CONCURRENCY CONTRACT: this is process-global mutable state with no synchronization.
 *  Writes are SETUP-TIME ONLY and single-threaded -- applyOptionalLubricationParams once
 *  after SimulationConfig::loadFromFile, plus the setters an example/tool calls before
 *  stepping. The one write that happens outside setup is registerSphereRadius(), invoked
 *  from SphereBase's constructor; creating bodies concurrently is therefore a data race.
 *  This matters because FeatFloWer builds with OpenMP. Reads during the timestep (the
 *  detection gate, aabbPadding, the stage's per-step snapshot) are safe precisely because
 *  nothing writes then.
 *
 *  Free-function global store so detection code (MaxContacts), bounding-box code
 *  (SphereBase/PlaneBase) and the lubrication stage can read runtime-configured
 *  lubrication parameters without depending on the CollisionSystem or SimulationConfig
 *  headers. Values are pushed in from the interface layer (applyOptionalLubricationParams)
 *  after SimulationConfig::loadFromFile, or set programmatically.
 */
//=================================================================================================

#ifndef _PE_CORE_LUBRICATION_PARAMS_H_
#define _PE_CORE_LUBRICATION_PARAMS_H_

#include <pe/system/Precision.h>
#include <string>

namespace pe {
namespace lubrication {

// Getter/setter pair for contact hysteresis half-width
real getContactHysteresisDelta();
void setContactHysteresisDelta( real delta );

// Getter/setter pair for lubrication hysteresis half-width
real getLubricationHysteresisDelta();
void setLubricationHysteresisDelta( real delta );
real getLubricationBlendFraction();
void setLubricationBlendFraction( real fraction );
real lubricationBlendHalfWidth( real cutoff );

// Getter/setter pair for lubrication threshold distance (legacy absolute outer cutoff)
real getLubricationThreshold();
void setLubricationThreshold( real threshold );

//=================================================================================================
// Model switches and parameters (see doc/technical-notes/lubrication-production-design.md).
// Enum values for model/scheme are ModelKind/SchemeKind from LubricationModel.h.
//=================================================================================================

//=================================================================================================
// HOT-PATH GATE
//
// isEnabled() and getSecurityZone() are read by MaxContacts::collideSphereSphere /
// collideSpherePlane once per CANDIDATE PAIR fed by the HashGrids broad phase -- the
// hottest loop the add-on touches, and the one the compile-time macro used to cost
// nothing at all (D2.2 §8). Out-of-line definitions in Params.cpp would put two real
// function calls there in any build without LTO.
//
// The two flags are therefore extern variables read through inline accessors, so the
// disabled path compiles to a single predictable branch on a hot global. Writes still
// go through the out-of-line setters in Params.cpp, which stay the only mutation point.
//=================================================================================================

namespace detail {
extern bool enabledFlag;        //!< Mirror of the master switch; write via setEnabled()
extern bool securityZoneFlag;   //!< Mirror of the security zone; write via setSecurityZone()
}  // namespace detail

// Master switch for lubrication contacts/forces
inline bool isEnabled() { return detail::enabledFlag; }
void setEnabled( bool enabled );

// Force model: 0 = Kroupa 2016, 1 = legacy, 2 = kroupaDeficit (ModelKind)
int  getModel();
void setModel( int model );

// Integration scheme: 0 = semi-implicit, 1 = explicit-capped (SchemeKind)
int  getScheme();
void setScheme( int scheme );

// Tangential terms (sliding force + sliding torque)
bool getTangential();
void setTangential( bool on );

// Twisting torque
bool getTwisting();
void setTwisting( bool on );

// Vinogradova slip correction f*
bool getSlipCorrection();
void setSlipCorrection( bool on );

// Resist separating motion (normal suction) as well as approach
bool getResistSeparation();
void setResistSeparation( bool on );

// Use the dedicated wall resistance set for sphere-plane pairs
bool getWallTerms();
void setWallTerms( bool on );

// Sphere-cylinder lubrication: pairs of a sphere and the lateral surface of a Cylinder (sphere
// outside, convex wall) or an InnerCylinder (sphere inside, concave wall), treated as wall pairs
// with the curvature factor of the leading normal term (cylinderCurvatureFactor() in
// LubricationModel.h). Off by default: every result without it is unchanged bit for bit.
bool getCylinderWallTerms();
void setCylinderWallTerms( bool on );

// True if a sphere of radius a and a cylinder wall of radius R form a lubrication pair at all:
// the curvature factor is exact to leading order in a / R only, so a pair with 2 a > R (a sphere
// not small against the wall's radius) is excluded (hard contacts only)
inline bool cylinderPairAdmissible( real a, real R ) { return real(2) * a <= R; }

// eps_c = h_c / a_ref: saturation distance / slip length scale
real getEpsCritical();
void setEpsCritical( real eps );

// eps_cut = h_cut / a_ref relative outer cutoff; 0 = legacy absolute threshold
real getCutoffFactor();
void setCutoffFactor( real factor );

// Mesh clamp factor c: caps h_cut at c * dx in resolved CFD-coupled runs; 0 = off
real getMeshClampFactor();
void setMeshClampFactor( real factor );

// CFD mesh width dx used by the mesh clamp; 0 = unknown/off (set by the interface layer)
real getMeshDx();
void setMeshDx( real dx );

// Grow AABBs by the lubrication cutoff so coarse detection sees pre-contact pairs
bool getAabbInflation();
void setAabbInflation( bool on );

// Numerical gap floor used by the stage (legacy minEpsLub_)
real getMinGap();
void setMinGap( real gap );

// Impulse cap factor relative to approach momentum (schemeExplicitCapped and the
// legacy model only; the semi-implicit normal mode is unconditionally stable)
real getAlphaImpulseCap();
void setAlphaImpulseCap( real alpha );

//=================================================================================================
// Security-zone co-tenancy
//
// The extended-range ("pre-contact") branch of fine detection is shared with the
// ShortRangeRepulsion solver, which reuses the same addLubricationContact channel to
// realize its Pan et al. security zone and sets the legacy absolute threshold to its
// rho. That consumer is independent of the lubrication master switch: SRR needs the
// pre-contact pairs whether or not lubrication forces are active. It is therefore set
// programmatically by the solver, never from json, and applyOptionalLubricationParams
// deliberately does not touch it.
//=================================================================================================

inline bool getSecurityZone() { return detail::securityZoneFlag; }
void setSecurityZone( bool on );

// True when fine detection must run its extended-range branch at all: either
// lubrication forces are active, or a security-zone consumer needs pre-contact pairs.
inline bool contactGenerationEnabled()
{
   return isEnabled() || getSecurityZone();
}

// Largest sphere radius registered so far (used for plane AABB padding)
real getMaxSphereRadius();
void registerSphereRadius( real radius );

//=================================================================================================
// Derived helpers
//=================================================================================================

// Effective outer cutoff distance for a pair with reference radius aRef:
//   cutoffFactor > 0 : min( cutoffFactor*aRef, meshClampFactor*meshDx if both > 0 )
//   cutoffFactor == 0: getLubricationThreshold()  (legacy absolute)
real lubricationCutoff( real aRef );

// AABB padding for a body of the given radius: the MAXIMUM of the bands the active
// consumers need, so neither can silently drop the other's pairs from the broad phase.
//   security-zone band : getLubricationThreshold() when a consumer is registered, else 0
//   lubrication band   : 0 when disabled or inflation off; getLubricationThreshold() in
//                        legacy absolute-cutoff mode; otherwise the EFFECTIVE cutoff
//                        min( cutoffFactor*bodyRadius, meshClampFactor*meshDx ), so
//                        detection never inflates beyond what the model can act on
// With everything off this is exactly 0 -- see pe_lubrication_aabb_neutrality_test.
real aabbPadding( real bodyRadius );
// Getter/setter pair for the domain-decomposition shadow-copy margin.
// Default 0 (no behavior change). When pairwise lubrication is enabled the
// EL setup sets this to the lubrication cutoff so that any pair with a
// surface gap below the cutoff has both partners shadow-copied across the
// process boundary (HalfSpace::intersectsWith adds it to the overlap test).
real getShadowCopyMargin();
void setShadowCopyMargin( real margin );


//*************************************************************************************************
/*!\brief The complete set of runtime lubrication parameters, as one value.
 *
 * Shared by the native setup (applyOptionalLubricationParams() in
 * pe/interface/support/optional_collision_params.h) and the typed coupling API
 * (pe::coupling::Engine::configureLubrication()): both check a set with checkParameters() and
 * install it with applyParameters(), so the two paths validate and store alike.
 */
struct ParameterSet {
   bool enabled            = false;
   int  model              = 0;          //!< ModelKind (LubricationModel.h).
   int  scheme             = 0;          //!< SchemeKind (LubricationModel.h).
   bool tangential         = true;
   bool twisting           = true;
   bool slipCorrection     = true;
   bool resistSeparation   = true;
   bool wallTerms          = true;
   bool aabbInflation      = true;
   real epsCritical        = real(0.1);
   real cutoffFactor       = real(0.5);
   real absoluteCutoff     = real(1E-2);  //!< getLubricationThreshold().
   real meshClampFactor    = real(0);
   real meshDx             = real(0);
   real minGap             = real(1e-8);
   real alphaImpulseCap    = real(1);
   real contactHysteresisDelta     = real(1e-9);
   real lubricationHysteresisDelta = real(1e-3);
   real lubricationBlendFraction   = real(0);   //!< f: the pair's blend half-width f h_cut (0: absolute).
   bool cylinderWallTerms          = false;     //!< Sphere-cylinder wall pairs (off: none).
};

ParameterSet currentParameters();
std::string  checkParameters( const ParameterSet& set );
void         applyParameters( const ParameterSet& set );
//*************************************************************************************************

} // namespace lubrication
} // namespace pe

#endif
