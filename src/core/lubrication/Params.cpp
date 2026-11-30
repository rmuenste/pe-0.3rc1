//=================================================================================================
/*!
 *  \file src/core/lubrication/Params.cpp
 *  \brief Runtime storage for lubrication parameters and switches
 */
//=================================================================================================

#include <pe/core/lubrication/Params.h>

#include <algorithm>
#include <cmath>
#include <sstream>

namespace pe {
namespace lubrication {

// Hot-path gate flags: defined here, read through the inline accessors in Params.h so
// the per-candidate-pair detection branch does not become a function call.
//
// enabledFlag defaults to OFF: lubrication is opt-in via lubricationEnabled_. This is
// the value the AABB padding helper (aabbPadding, read by SphereBase and PlaneBase for
// *every* constraint solver) sees before the interface layer pushes the config in via
// applyOptionalLubricationParams, so it must match SimulationConfig::lubricationEnabled_
// or bodies created early get inflated boxes. Pinned by
// tests/interface/pe_lubrication_aabb_neutrality_test.cpp.
namespace detail {
bool enabledFlag      = false;   // Lubrication is opt-in; must match SimulationConfig
bool securityZoneFlag = false;   // Set by ShortRangeRepulsion, never from json
}  // namespace detail

namespace {
real contactHystDelta  = real(0);
real lubricationHystDelta = real(0);
real lubricationBlendFrac = real(0);   // 0: the absolute half-width lubricationHystDelta
real lubricationThresh = real(1E-2);  // Default matches Thresholds.h

// Model switches/parameters. Production defaults: Kroupa-2016 model, semi-implicit
// scheme, relative outer cutoff 0.5. Must stay in sync with the SimulationConfig
// constructor defaults (src/config/SimulationConfig.cpp).
int  model            = 0;        // ModelKind: 0 = kroupa2016
int  scheme           = 0;        // SchemeKind: 0 = semi-implicit
bool tangential       = true;
bool twisting         = true;
bool slipCorrection   = true;
bool resistSeparation = true;
bool wallTerms        = true;
bool cylinderWallTerms = false;   // sphere-cylinder pairs: opt-in, every default result unchanged
real epsCritical      = real(0.1);
real cutoffFactor     = real(0.5);
real meshClampFactor  = real(0);
real meshDx           = real(0);
bool aabbInflation    = true;
real maxSphereRadius  = real(0);
real shadowCopyMargin  = real(0);     // Off unless lubrication setup enables it
real minGap           = real(1e-8);   // Mirrors SimulationConfig::minEpsLub_
real alphaImpulseCap  = real(1);      // Mirrors SimulationConfig::alphaImpulseCap_
}  // namespace

real getContactHysteresisDelta()
{
   return contactHystDelta;
}

void setContactHysteresisDelta( real delta )
{
   contactHystDelta = delta;
}

//*************************************************************************************************
/*!\brief The relative half-width f of the lubrication blend band (0: the absolute half-width).
 */
real getLubricationBlendFraction()
{
   return lubricationBlendFrac;
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Sets the relative half-width f of the lubrication blend band (0 <= f <= 0.5, see
 *        checkParameters(); 0 selects the absolute half-width getLubricationHysteresisDelta()).
 */
void setLubricationBlendFraction( real fraction )
{
   lubricationBlendFrac = fraction;
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief The half-width of the lubrication blend band of a pair with the outer cutoff \a cutoff:
 *        f * cutoff with a positive blend fraction f, else the absolute half-width.
 *
 * With f = 0 the result is exactly getLubricationHysteresisDelta(), so pe's native behaviour is
 * unchanged bit for bit.
 */
real lubricationBlendHalfWidth( real cutoff )
{
   return ( lubricationBlendFrac > real(0) ) ? lubricationBlendFrac * cutoff : lubricationHystDelta;
}
//*************************************************************************************************


real getLubricationHysteresisDelta()
{
   return lubricationHystDelta;
}

void setLubricationHysteresisDelta( real delta )
{
   lubricationHystDelta = delta;
}

real getLubricationThreshold()
{
   return lubricationThresh;
}

void setLubricationThreshold( real threshold )
{
   lubricationThresh = threshold;
}

void setEnabled( bool on )    { detail::enabledFlag = on; }

int  getModel()               { return model; }
void setModel( int m )        { model = m; }

int  getScheme()              { return scheme; }
void setScheme( int s )       { scheme = s; }

bool getTangential()          { return tangential; }
void setTangential( bool on ) { tangential = on; }

bool getTwisting()            { return twisting; }
void setTwisting( bool on )   { twisting = on; }

bool getSlipCorrection()          { return slipCorrection; }
void setSlipCorrection( bool on ) { slipCorrection = on; }

bool getResistSeparation()          { return resistSeparation; }
void setResistSeparation( bool on ) { resistSeparation = on; }

bool getWallTerms()           { return wallTerms; }
void setWallTerms( bool on )  { wallTerms = on; }

bool getCylinderWallTerms()           { return cylinderWallTerms; }
void setCylinderWallTerms( bool on )  { cylinderWallTerms = on; }

real getEpsCritical()         { return epsCritical; }
void setEpsCritical( real e ) { epsCritical = e; }

real getCutoffFactor()          { return cutoffFactor; }
void setCutoffFactor( real f )  { cutoffFactor = f; }

real getMeshClampFactor()         { return meshClampFactor; }
void setMeshClampFactor( real f ) { meshClampFactor = f; }

real getMeshDx()              { return meshDx; }
void setMeshDx( real dx )     { meshDx = dx; }

bool getAabbInflation()           { return aabbInflation; }
void setAabbInflation( bool on )  { aabbInflation = on; }

real getMinGap()              { return minGap; }
void setMinGap( real gap )    { minGap = gap; }

real getAlphaImpulseCap()          { return alphaImpulseCap; }
void setAlphaImpulseCap( real a )  { alphaImpulseCap = a; }

void setSecurityZone( bool on ) { detail::securityZoneFlag = on; }

real getMaxSphereRadius()     { return maxSphereRadius; }

void registerSphereRadius( real radius )
{
   maxSphereRadius = std::max( maxSphereRadius, radius );
}

real lubricationCutoff( real aRef )
{
   if( cutoffFactor <= real(0) )
      return lubricationThresh;

   real cutoff = cutoffFactor * aRef;
   if( meshClampFactor > real(0) && meshDx > real(0) )
      cutoff = std::min( cutoff, meshClampFactor * meshDx );
   return cutoff;
}

real aabbPadding( real bodyRadius )
{
   // The two consumers are independent and must COMPOSE, not override each other:
   // a security-zone consumer (ShortRangeRepulsion) needs its absolute rho band
   // whatever the master switch does, and lubrication needs its effective cutoff
   // whatever the security zone does. Taking the max is the only choice that keeps
   // both bands inside the broad phase; an early return for either one silently
   // drops the other's pairs before fine detection ever sees them.
   real padding = detail::securityZoneFlag ? lubricationThresh : real(0);

   if( detail::enabledFlag && aabbInflation ) {
      real lubBand;
      if( cutoffFactor <= real(0) ) {
         lubBand = lubricationThresh;              // legacy absolute cutoff
      }
      else {
         // Track the EFFECTIVE cutoff: when the mesh clamp is armed the force band is
         // min(cutoffFactor*aRef, meshClampFactor*meshDx), so padding beyond that would
         // enumerate candidate pairs the model can never act on.
         lubBand = cutoffFactor * bodyRadius;
         if( meshClampFactor > real(0) && meshDx > real(0) )
            lubBand = std::min( lubBand, meshClampFactor * meshDx );
      }
      padding = std::max( padding, lubBand );
   }

   return padding;
}

//*************************************************************************************************
/*!\brief Returns the parameters currently installed (the hysteresis half-widths as stored:
 *        zero while the add-on is disabled).
 */
ParameterSet currentParameters()
{
   ParameterSet set;
   set.enabled          = detail::enabledFlag;
   set.model            = model;
   set.scheme           = scheme;
   set.tangential       = tangential;
   set.twisting         = twisting;
   set.slipCorrection   = slipCorrection;
   set.resistSeparation = resistSeparation;
   set.wallTerms        = wallTerms;
   set.aabbInflation    = aabbInflation;
   set.epsCritical      = epsCritical;
   set.cutoffFactor     = cutoffFactor;
   set.absoluteCutoff   = lubricationThresh;
   set.meshClampFactor  = meshClampFactor;
   set.meshDx           = meshDx;
   set.minGap           = minGap;
   set.alphaImpulseCap  = alphaImpulseCap;
   set.contactHysteresisDelta     = contactHystDelta;
   set.lubricationHysteresisDelta = lubricationHystDelta;
   set.lubricationBlendFraction   = lubricationBlendFrac;
   set.cylinderWallTerms          = cylinderWallTerms;
   return set;
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Checks a parameter set; returns an empty string if it is valid, else the reason.
 *
 * Every real must be finite; model and scheme must be known; cutoffFactor, meshClampFactor,
 * meshDx, epsCritical and both hysteresis half-widths must not be negative; minGap and
 * alphaImpulseCap must be positive; with cutoffFactor = 0 (legacy absolute cutoff) the
 * absolute cutoff must be positive.
 */
std::string checkParameters( const ParameterSet& set )
{
   std::ostringstream oss;
   const auto reals = { std::make_pair( "epsCritical", set.epsCritical ),
                        std::make_pair( "cutoffFactor", set.cutoffFactor ),
                        std::make_pair( "absoluteCutoff", set.absoluteCutoff ),
                        std::make_pair( "meshClampFactor", set.meshClampFactor ),
                        std::make_pair( "meshDx", set.meshDx ),
                        std::make_pair( "minGap", set.minGap ),
                        std::make_pair( "alphaImpulseCap", set.alphaImpulseCap ),
                        std::make_pair( "contactHysteresisDelta", set.contactHysteresisDelta ),
                        std::make_pair( "lubricationHysteresisDelta", set.lubricationHysteresisDelta ),
                        std::make_pair( "lubricationBlendFraction", set.lubricationBlendFraction ) };
   for( const auto& r : reals ) {
      if( !std::isfinite( r.second ) ) {
         oss << "the lubrication parameter " << r.first << " is not finite";
         return oss.str();
      }
   }
   for( const auto& r : reals ) {
      if( r.second < real(0) ) {
         oss << "the lubrication parameter " << r.first << " is negative (" << r.second << ")";
         return oss.str();
      }
   }
   if( set.model < 0 || set.model > 2 )
      oss << "unknown lubrication model " << set.model;
   else if( set.scheme < 0 || set.scheme > 1 )
      oss << "unknown lubrication integration scheme " << set.scheme;
   else if( !( set.minGap > real(0) ) )
      oss << "the lubrication gap floor minGap must be positive";
   else if( !( set.alphaImpulseCap > real(0) ) )
      oss << "the lubrication impulse cap factor alphaImpulseCap must be positive";
   else if( set.cutoffFactor == real(0) && !( set.absoluteCutoff > real(0) ) )
      oss << "with cutoffFactor = 0 (the legacy absolute cutoff) the absolute cutoff must be "
             "positive";
   else if( !( set.lubricationBlendFraction <= real(0.5) ) )
      // the coarse detection finds a pair up to the end of its ramp, gap < contactThreshold +
      // (1 + f) h_cut, only for f <= 1/2 in every configuration of the padding rules (worst case:
      // the mesh clamp acting on the larger sphere of a very unequal pair, see coupling-api.md)
      oss << "the lubrication blend fraction must be in [0, 0.5], got " << set.lubricationBlendFraction;
   return oss.str();
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Installs a parameter set (unchecked: call checkParameters() first).
 *
 * The hysteresis half-widths are lubrication blend bands that widen the hard-contact weight;
 * with the add-on disabled they are installed as exactly zero, so that the shared detection
 * path stays bit for bit that of a run without lubrication.
 */
void applyParameters( const ParameterSet& set )
{
   setEnabled( set.enabled );
   setModel( set.model );
   setScheme( set.scheme );
   setTangential( set.tangential );
   setTwisting( set.twisting );
   setSlipCorrection( set.slipCorrection );
   setResistSeparation( set.resistSeparation );
   setWallTerms( set.wallTerms );
   setAabbInflation( set.aabbInflation );
   setEpsCritical( set.epsCritical );
   setCutoffFactor( set.cutoffFactor );
   setLubricationThreshold( set.absoluteCutoff );
   setMeshClampFactor( set.meshClampFactor );
   setMeshDx( set.meshDx );
   setMinGap( set.minGap );
   setAlphaImpulseCap( set.alphaImpulseCap );
   setContactHysteresisDelta( set.enabled ? set.contactHysteresisDelta : real(0) );
   setLubricationHysteresisDelta( set.enabled ? set.lubricationHysteresisDelta : real(0) );
   setLubricationBlendFraction( set.enabled ? set.lubricationBlendFraction : real(0) );
   // the cylinder pairs change the detection boxes of cylinder walls: off with the add-on off
   setCylinderWallTerms( set.enabled && set.cylinderWallTerms );
}
//*************************************************************************************************


real getShadowCopyMargin()
{
   return shadowCopyMargin;
}

void setShadowCopyMargin( real margin )
{
   shadowCopyMargin = margin;
}

} // namespace lubrication
} // namespace pe
