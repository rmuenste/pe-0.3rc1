//=================================================================================================
/*!
 *  \file pe/core/detection/fine/MaxContacts.h
 *  \brief Contact generation module
 *
 *  Copyright (C) 2009 Klaus Iglberger
 *                2013-2014 Tobias Scharpff
 *
 *  This file is part of pe.
 *
 *  pe is free software: you can redistribute it and/or modify it under the terms of the GNU
 *  General Public License as published by the Free Software Foundation, either version 3 of the
 *  License, or (at your option) any later version.
 *
 *  pe is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even
 *  the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 *  General Public License for more details.
 *
 *  You should have received a copy of the GNU General Public License along with pe. If not,
 *  see <http://www.gnu.org/licenses/>.
 */
//=================================================================================================

#ifndef _PE_CORE_DETECTION_FINE_MAXCONTACTS_H_
#define _PE_CORE_DETECTION_FINE_MAXCONTACTS_H_


//*************************************************************************************************
// Includes
//*************************************************************************************************

#include <algorithm>
#include <cmath>
#include <sstream>
#include <stdexcept>
#include <map>
#include <utility>
#include <set>
#include <vector>

#include <pe/core/detection/fine/GJK.h>
#include <pe/core/detection/fine/EPA.h>
#include <pe/core/rigidbody/BodyCast.h>
#include <pe/core/rigidbody/Box.h>
#include <pe/core/rigidbody/Capsule.h>
#include <pe/core/rigidbody/Cylinder.h>
#include <pe/core/rigidbody/InnerCylinder.h>
#include <pe/core/rigidbody/Plane.h>
#include <pe/core/rigidbody/TriangleMesh.h>
#include <pe/core/rigidbody/Sphere.h>
#include <pe/core/rigidbody/Ellipsoid.h>
#include <pe/core/rigidbody/Union.h>
#include <pe/core/GeomTools.h>
#include <pe/core/Thresholds.h>
#include <pe/core/Types.h>
#include <pe/core/lubrication/Params.h>  // lightweight access to hysteresis parameters
#include <pe/core/response/WallAttributes.h>  // symmetry walls: no lubrication pair
#include <pe/math/Accuracy.h>
#include <pe/math/Epsilon.h>
#include <pe/math/Functions.h>
#include <pe/math/Infinity.h>
#include <pe/math/Matrix3x3.h>
#include <pe/math/RotationMatrix.h>
#include <pe/math/shims/Square.h>
#include <pe/math/Vector3.h>
#include <pe/system/Precision.h>
#include <pe/util/logging/DebugSection.h>
#include <pe/util/logging/DetailSection.h>
#include <pe/util/logging/InfoSection.h>
#include <pe/util/NonCreatable.h>
#include <pe/util/Timing.h>
#include <pe/util/Types.h>

#ifdef PE_USE_CGAL
#include <pe/core/detection/fine/DistanceMap.h>
#endif

// Detect if lubrication contacts are enabled based on configured solver
#include <pe/config/Collisions.h>

namespace pe {

// Forward declaration
class DistanceMap;

namespace detail {

inline real clamp01( real value )
{
   if( value <= real(0) ) return real(0);
   if( value >= real(1) ) return real(1);
   return value;
}

inline real rampUp( real x, real start, real end )
{
   if( end <= start ) {
      return x >= end ? real(1) : real(0);
   }
   if( x <= start ) return real(0);
   if( x >= end )   return real(1);
   return ( x - start ) / ( end - start );
}

inline real rampDown( real x, real start, real end )
{
   if( end <= start ) {
      return x <= start ? real(1) : real(0);
   }
   if( x <= start ) return real(1);
   if( x >= end )   return real(0);
   return ( end - x ) / ( end - start );
}

inline real computeHardWeight( real dist, real threshold, real blendHalfWidth )
{
   // Computes the blending factor for the HARD contact regime. Returns 1.0 when the gap is
   // below the contact threshold, and smoothly ramps down to 0 across a band of width
   // 2*blendHalfWidth centered at the threshold.
   //
   // Parameters:
   //   dist            Signed gap (positive when separated, negative when penetrating).
   //   threshold       The contactThreshold value.
   //   blendHalfWidth  Half-width of the smoothing band around the threshold. If zero,
   //                   the function degenerates to a sharp step at 'threshold'.
   //
   // Behavior:
   //   - dist <= threshold - blendHalfWidth : weight = 1 (pure hard contact)
   //   - dist >= threshold + blendHalfWidth : weight = 0 (no hard contact)
   //   - otherwise                         : linearly ramps from 1 -> 0
   if( blendHalfWidth <= real(0) ) {
      return dist < threshold ? real(1) : real(0);
   }

   const real lower = threshold - blendHalfWidth;
   const real upper = threshold + blendHalfWidth;
   return rampDown( dist, lower, upper );
}

inline real computeLubricationWeight( real dist,
                                     real threshold,
                                     real lubricationThreshold,
                                     real contactBlend,
                                     real lubricationBlend )
{
   // Computes the blending factor for the LUBRICATION regime. It ramps up as the gap approaches
   // the contact threshold from above, and ramps down to zero again once the gap exceeds
   // (threshold + lubricationThreshold), optionally smoothed by 'contactBlend' and
   // 'lubricationBlend' half-widths.
   //
   // Parameters:
   //   dist                 Signed gap (positive when separated, negative when penetrating).
   //   threshold            The contactThreshold value.
   //   lubricationThreshold Distance beyond the contactThreshold where lubrication is fully off.
   //   contactBlend         Half-width for smoothing the ramp-up near the contact threshold.
   //   lubricationBlend     Half-width for smoothing the ramp-down near the lubrication cutoff.
   //
   // Behavior:
   //   - Ramps from 0 -> 1 across [threshold - contactBlend, threshold + contactBlend]
   //   - Stays at 1 between threshold+contactBlend and (threshold + lubricationThreshold - lubricationBlend)
   //   - Ramps from 1 -> 0 across [(threshold + lubricationThreshold - lubricationBlend),
   //                               (threshold + lubricationThreshold + lubricationBlend)]
   //   - Returns 0 outside these bands; clamp01() ensures the product stays within [0,1].
   const real entryStart = threshold - contactBlend;
   const real entryEnd   = threshold + contactBlend;
   const real exitCenter = threshold + lubricationThreshold;
   const real exitStart  = exitCenter - lubricationBlend;
   const real exitEnd    = exitCenter + lubricationBlend;

   const real weightUp = ( contactBlend > real(0) )
                         ? rampUp( dist, entryStart, entryEnd )
                         : ( dist > threshold ? real(1) : real(0) );

   const real weightDown = ( lubricationBlend > real(0) )
                           ? rampDown( dist, exitStart, exitEnd )
                           : ( dist < exitCenter ? real(1) : real(0) );

   return clamp01( weightUp * weightDown );
}

//*************************************************************************************************
/*!\brief The lubrication pair of a sphere and the lateral surface of a cylinder wall.
 *
 * \param s The sphere (body 1 of the pair).
 * \param c A Cylinder (convex wall, the sphere outside) or an InnerCylinder (concave wall, the
 *        sphere inside), body 2 of the pair.
 * \param concave True for the InnerCylinder.
 * \param contacts Contact container for the generated contact.
 *
 * Only with the lubrication add-on on and lubrication::getCylinderWallTerms(); the hard contacts
 * of the pair are generated by the caller as before. The gap is the exact radial one, h = rho -
 * (R + a) (convex) or R - (rho + a) (concave), rho the distance of the sphere's centre from the
 * axis; the pair exists only while the centre's projection onto the axis lies within the
 * cylinder's length (lateral surface; the end caps have hard contacts only) and only for
 * cylinderPairAdmissible() radii. The weight, the cutoff (aRef = a) and the blend band are those
 * of a sphere-plane pair; the contact point lies on the wall, the normal points from the wall to
 * the sphere.
 */
template< typename CC, typename CylinderT >
inline void addCylinderLubricationContact( SphereID s, CylinderT c, bool concave, CC& contacts )
{
   if( !lubrication::isEnabled() || !lubrication::getCylinderWallTerms() )
      return;
   // a wall model: fixed cylinders only; no lubrication with a symmetry wall
   if( !c->isFixed() || ( wallattr::anySymmetry() && wallattr::isSymmetry( c->getSystemID() ) ) )
      return;
   const real a( s->getRadius() );
   const real R( c->getRadius() );
   if( !lubrication::cylinderPairAdmissible( a, R ) )
      return;

   Rot3 rt( c->getRotation() );
   rt.transpose();
   // Position of the sphere's centre in the cylinder frame (the axis is the local x axis)
   const Vec3 rPos( rt * ( s->getPosition() - c->getPosition() ) );
   if( std::fabs( rPos[0] ) > real(0.5) * c->getLength() )
      return;   // beyond the lateral surface (an end cap region)
   const real rho( std::sqrt( rPos[1] * rPos[1] + rPos[2] * rPos[2] ) );
   if( !( rho > real(0) ) )
      return;   // on the axis: no radial direction
   const Vec3 er( 0, rPos[1] / rho, rPos[2] / rho );
   const real dist( concave ? R - ( rho + a ) : rho - ( R + a ) );

   const real cutoff( lubrication::lubricationCutoff( a ) );
   const real lubWeight( computeLubricationWeight( dist, contactThreshold, cutoff,
                                                   lubrication::getContactHysteresisDelta(),
                                                   lubrication::lubricationBlendHalfWidth( cutoff ) ) );
   if( !( lubWeight > real(0) ) )
      return;

   const Vec3 lPos( rPos[0], R * er[1], R * er[2] );   // the closest wall point (local)
   const Vec3 gPos( c->getPosition() + c->getRotation() * lPos );
   const Vec3 normal( concave ? -( c->getRotation() * er ) : c->getRotation() * er );
   contacts.addLubricationContact( s, c, gPos, normal, dist, lubWeight );
}
//*************************************************************************************************

} // namespace detail

namespace detection {

namespace fine {

//=================================================================================================
//
//  CLASS DEFINITION
//
//=================================================================================================

//*************************************************************************************************
/*!\brief Contact generation module.
 * \ingroup fine_collision_detection
 *
 * The MaxContacts class is part of the fine collision detection module of the \b pe physics
 * engine and provides the functionality to create contacts between colliding rigid bodies.
 * The primary focus of this class is physical accuracy and therefore it creates the maximal
 * number of contact points necessary to handle collisions between rigid bodies physically
 * accurate (hence the name of the class).
 */
class MaxContacts : private NonCreatable
{
public:
   //**Contact generation functions****************************************************************
   /*!\name Contact generation functions */
   //@{
   template< typename CC > static        void collide                     ( BodyID b1    , BodyID b2    , CC& contacts );
   template< typename CC > static inline void collideSphereSphere         ( SphereID s1  , SphereID s2  , CC& contacts );
   template< typename CC > static        void collideSphereBox            ( SphereID s   , BoxID b      , CC& contacts );
   template< typename CC > static        void collideSphereCapsule        ( SphereID s   , CapsuleID c  , CC& contacts );
   template< typename CC > static        void collideSphereCylinder       ( SphereID s   , CylinderID c , CC& contacts );
   template< typename CC > static        void collideSphereInnerCylinder  ( SphereID s   , InnerCylinderID c , CC& contacts );
   template< typename CC > static inline void collideSpherePlane          ( SphereID s   , PlaneID p    , CC& contacts );
   template< typename CC > static        void collideSphereTMesh          ( SphereID s   , TriangleMeshID m     , CC& contacts );
   template< typename CC > static inline void collideSphereUnion          ( SphereID s   , UnionID u    , CC& contacts );
   template< typename CC > static        void collideBoxBox               ( BoxID b1     , BoxID b2     , CC& contacts );
   template< typename CC > static        void collideBoxCapsule           ( BoxID b      , CapsuleID c  , CC& contacts );
   template< typename CC > static        void collideBoxCylinder          ( BoxID b      , CylinderID c , CC& contacts );
   template< typename CC > static        void collideBoxPlane             ( BoxID b      , PlaneID p    , CC& contacts );
   template< typename CC > static        void collideBoxTMesh             ( BoxID b      , TriangleMeshID m     , CC& contacts );
   template< typename CC > static inline void collideBoxUnion             ( BoxID b      , UnionID u    , CC& contacts );
   template< typename CC > static        void collideCapsuleCapsule       ( CapsuleID c1 , CapsuleID c2 , CC& contacts );
   template< typename CC > static        void collideCapsuleCylinder      ( CapsuleID ca , CylinderID cy, CC& contacts );
   template< typename CC > static        void collideCapsulePlane         ( CapsuleID c  , PlaneID p    , CC& contacts );
   template< typename CC > static        void collideCapsuleTMesh         ( CapsuleID c  , TriangleMeshID m     , CC& contacts );
   template< typename CC > static inline void collideCapsuleUnion         ( CapsuleID c  , UnionID u    , CC& contacts );
   template< typename CC > static        void collideCylinderCylinder     ( CylinderID c1, CylinderID c2, CC& contacts );
   template< typename CC > static        void collideCylinderPlane        ( CylinderID c , PlaneID p    , CC& contacts );
   template< typename CC > static        void collideCylinderTMesh        ( CylinderID c , TriangleMeshID m     , CC& contacts );
   template< typename CC > static inline void collideCylinderUnion        ( CylinderID c , UnionID u    , CC& contacts );
   template< typename CC > static inline void collidePlaneTMesh           ( PlaneID p    , TriangleMeshID  u    , CC& contacts );
   template< typename CC > static inline void collidePlaneUnion           ( PlaneID p    , UnionID u    , CC& contacts );
   template< typename CC > static inline void collideTMeshTMesh           ( TriangleMeshID  m1   , TriangleMeshID m2    , CC& contacts );
   template< typename CC > static inline void collideTMeshUnion           ( TriangleMeshID  m    , UnionID u    , CC& contacts );
   template< typename CC > static inline void collideUnionUnion           ( UnionID u1   , UnionID u2   , CC& contacts );
   template< typename CC > static        void collideEllipsoidEllipsoid   ( EllipsoidID e1, EllipsoidID e2, CC& contacts );
   template< typename CC > static        void collideEllipsoidSphere      ( EllipsoidID e, SphereID s    , CC& contacts );
   template< typename CC > static        void collideEllipsoidBox         ( EllipsoidID e, BoxID b       , CC& contacts );
   template< typename CC > static        void collideEllipsoidCapsule     ( EllipsoidID e, CapsuleID c   , CC& contacts );
   template< typename CC > static        void collideEllipsoidCylinder    ( EllipsoidID e, CylinderID c  , CC& contacts );
   template< typename CC > static        void collideEllipsoidInnerCylinder( EllipsoidID e, InnerCylinderID c, CC& contacts );
   template< typename CC > static inline void collideEllipsoidPlane       ( EllipsoidID e, PlaneID p     , CC& contacts );
   template< typename CC > static        void collideEllipsoidTMesh       ( EllipsoidID e, TriangleMeshID m, CC& contacts );
   template< typename CC > static inline void collideEllipsoidUnion       ( EllipsoidID e, UnionID u     , CC& contacts );
   //@}
   //**********************************************************************************************

protected:
   //**Contact generation utility functions********************************************************
   /*!\name Contact generation utility functions */
   //@{
   template < typename Type1 , typename Type2 >
   static inline bool gjkEPAcollideHybrid(Type1 geom1, Type2 geom2, Vec3& normal, Vec3& contactPoint, real& penetrationDepth);

   template < typename Type1 , typename Type2 >
   static inline bool gjkEPAcollide(Type1 geom1, Type2 geom2, Vec3& normal, Vec3& contactPoint, real& penetrationDepth);

   template< typename Type >
   static inline bool gjkEPAcollide(Type geom, TriangleMeshID mesh, Vec3& normal, Vec3& contactPoint, real& penetrationDepth);

   template < typename Type1 , typename Type2 >
   static inline bool supportDescentPenetration(Type1 geom1, Type2 geom2, Vec3& normal, Vec3& contactPoint, real& penetrationDepth);

   template < typename Type1 , typename Type2 >
   static inline bool supportDescentPenetration(Type1 geom1, Type2 geom2, const Vec3& startNormal, Vec3& normal, Vec3& contactPoint, real& penetrationDepth);

   template < typename Type1 , typename Type2 >
   static inline real supportDifference(Type1 geom1, Type2 geom2, const Vec3& n, Vec3& sA, Vec3& sB);

   template < typename Type1 , typename Type2 >
   static inline bool descendSupport(Type1 geom1, Type2 geom2, Vec3& n, Vec3& sA, Vec3& sB, real& h);

   template < typename Type1 , typename Type2 >
   static inline bool validatedPenetration(Type1 geom1, Type2 geom2, bool epaValid, const Vec3& epaNormal, const Vec3& epaPoint,
                                           real epaDepth, Vec3& normal, Vec3& contactPoint, real& penetrationDepth);

   static inline real supportFlatTolerance();

   template< typename Type >
   static inline bool supportSetProjection( Type geom, const Vec3& n, const Vec3& target, Vec3& witness );
   static inline bool supportSetProjection( BoxID b, const Vec3& n, const Vec3& target, Vec3& witness );
   static inline bool supportSetProjection( CapsuleID c, const Vec3& n, const Vec3& target, Vec3& witness );
   static inline bool supportSetProjection( CylinderID c, const Vec3& n, const Vec3& target, Vec3& witness );
   static inline bool supportSetProjection( TriangleMeshID m, const Vec3& n, const Vec3& target, Vec3& witness );

   template < typename Type1 , typename Type2 >
   static inline Vec3 compatibleContactPoint( Type1 geom1, Type2 geom2, const Vec3& n, const Vec3& sA, const Vec3& sB,
                                              bool epaValid, const Vec3& epaNormal, const Vec3& epaPoint );

   //! Touching feature of a body in a given direction: a point, a segment or a convex polygon
   //! (the vertices in cyclic order, with the outward face normal). See contactFeature().
   struct ContactFeature {
      enum Kind { point, segment, face };
      Kind   kind;
      size_t size;
      Vec3   v[16];
      Vec3   normal;
   };

   //! One point of a multi-point contact manifold, normal from geom2 to geom1.
   struct ManifoldPoint {
      Vec3 pos;
      Vec3 normal;
      real dist;
   };

   static inline real manifoldFeatureTolerance();
   static inline void contactFeature( BoxID b, const Vec3& d, ContactFeature& f );
   static inline void contactFeature( CylinderID c, const Vec3& d, ContactFeature& f );
   static inline void contactFeature( CapsuleID c, const Vec3& d, ContactFeature& f );
   static inline size_t clipManifold( const ContactFeature& fA, const ContactFeature& fB, const Vec3& n,
                                      ManifoldPoint* out );

   template < typename Type1 , typename Type2, typename CC >
   static inline void addFeatureManifold( Type1 geom1, Type2 geom2, const Vec3& normal, const Vec3& contactPoint,
                                          real dist, CC& contacts );

   // DistanceMap-based collision detection helpers
   //! A surface sample of the query body that lies within contactThreshold of the reference
   //! mesh according to its DistanceMap (world coordinates, penetration >= 0).
   struct DistanceMapCandidate {
      Vec3 worldPos;        // Query point in world coordinates
      Vec3 worldNormal;     // Contact normal in world coordinates (from the mesh towards the query body)
      real penetration;     // Penetration depth (positive = penetrating)
      Vec3 contactPoint;    // Surface contact point on the mesh in world coordinates
      Vec3 fieldNormal;     // The mesh's outward normal the field reported at the sample (world)
      Vec3 bodyNormal;      // The query body's own surface normal at the sample (world); zero if unknown
      DistanceMapCandidate(const Vec3& pos, const Vec3& normal, real pen, const Vec3& contact)
         : worldPos(pos), worldNormal(normal), penetration(pen), contactPoint(contact), fieldNormal(normal), bodyNormal() {}
      DistanceMapCandidate(const Vec3& pos, const Vec3& normal, real pen, const Vec3& contact,
                           const Vec3& field, const Vec3& body)
         : worldPos(pos), worldNormal(normal), penetration(pen), contactPoint(contact), fieldNormal(field), bodyNormal(body) {}
   };

   //! A point on a primitive's surface with the primitive's outward normal there (world).
   struct SurfaceSample {
      Vec3 pos;
      Vec3 normal;
   };

   template< typename CC >
   static bool collideWithDistanceMap(TriangleMeshID mA, TriangleMeshID mB, CC& contacts);

   template< typename CC >
   static bool collidePlaneTMeshWithDistanceMap(PlaneID plane, TriangleMeshID mesh, CC& contacts);

   template< typename Type, typename CC >
   static bool collideTMeshWithDistanceMap( Type geom, TriangleMeshID mesh, CC& contacts );

   template< typename CC >
   static size_t emitDistanceMapContacts( GeomID query, GeomID reference,
                                          std::vector<DistanceMapCandidate>& candidates, real clusteringRadius,
                                          CC& contacts );

   static inline void fibonacciSphere( size_t n, std::vector<Vec3>& directions );
   template< typename Type >
   static inline void bodyFrameRegion( Type body, const Vec3& lo, const Vec3& hi, Vec3& blo, Vec3& bhi );
   static inline void distanceMapSamples( SphereID s,    real spacing, const Vec3& lo, const Vec3& hi, std::vector<SurfaceSample>& samples );
   static inline void distanceMapSamples( BoxID b,       real spacing, const Vec3& lo, const Vec3& hi, std::vector<SurfaceSample>& samples );
   static inline void distanceMapSamples( CapsuleID c,   real spacing, const Vec3& lo, const Vec3& hi, std::vector<SurfaceSample>& samples );
   static inline void distanceMapSamples( CylinderID c,  real spacing, const Vec3& lo, const Vec3& hi, std::vector<SurfaceSample>& samples );
   static inline void distanceMapSamples( EllipsoidID e, real spacing, const Vec3& lo, const Vec3& hi, std::vector<SurfaceSample>& samples );
   //@}
   //**********************************************************************************************
};
//*************************************************************************************************




//================================================================================================
//
// CONTACT GENERATION UTILITY FUNCTIONS
//
//================================================================================================

//*************************************************************************************************
/*!\brief Contact query for two convex bodies given by their support mappings.
 *
 * \param geom1 The first body.
 * \param geom2 The second body.
 * \param normal Output: contact normal pointing from \a geom2 to \a geom1.
 * \param contactPoint Output: contact point placed by compatibleContactPoint().
 * \param penetrationDepth Output: signed distance (negative = penetration).
 * \return \a true if a contact within pe::contactThreshold was found.
 *
 * Accept/reject is decided solely by the threshold-grown GJK test
 * GJK::doGJKcontactThreshold(): it answers exactly (a separating plane or the origin inside the
 * simplex, both certificates) whether the Minkowski difference of the two bodies grown by
 * pe::contactThreshold each contains the origin, i.e. whether the separation is at most
 * 2 * contactThreshold. If it does not, there is certainly no contact. If it does, the contact
 * geometry (normal, witness points, signed distance) comes from EPA validated and refined
 * against the support functions (validatedPenetration()), which also makes the final
 * comparison with contactThreshold on a converged distance.
 *
 * The former hybrid (van den Bergen p. 166) started with the ungrown GJK::doGJK() and rejected
 * the pair when the distance it returned exceeded contactThreshold. That distance is the
 * distance of the origin to the simplex GJK held when it met its FIRST separating support
 * plane; it is an upper bound of the separation and not a converged minimum, so a pair 5e-9
 * apart was reported at 1.85e-7 and dropped. Both that value and the normal derived from the
 * same simplex ("close but separated" branch) were unfit for a decision, hence neither is used
 * any more. The threshold-grown test costs the same as the ungrown one for separated bodies
 * (it stops at the first separating plane as well), so the fast path is preserved.
 */
template < typename Type1 , typename Type2 >
inline bool MaxContacts::gjkEPAcollideHybrid(Type1 geom1, Type2 geom2, Vec3& normal, Vec3& contactPoint, real& penetrationDepth)
{
   GJK gjk;
   if( !gjk.doGJKcontactThreshold<Type1, Type2>(geom1, geom2) ) {
      // Certified: the bodies are more than 2 * contactThreshold apart.
      return false;
   }

   // Separation at most 2 * contactThreshold (or penetration): converged geometry required.
   //
   // EPA's result is never handed out as is: its depth is the distance of a face of a polytope
   // inscribed in the Minkowski difference and is only meaningful when the expansion converged,
   // which the return value does not certify (an exactly touching pair of ellipsoids came back
   // as a 7e-5 penetration with a normal 80 degrees off). validatedPenetration() recomputes the
   // depth along EPA's normal from the support functions, refines it, and accepts the direction
   // with the smallest certified depth. When EPA fails altogether (no polytope around the
   // origin for shallow overlaps where the GJK simplex is a sliver next to the boundary) the
   // same routine works without it.
   EPA epa;
   Vec3 epaNormal, epaPoint;
   real epaDepth( real(0) );
   const bool epaValid( epa.doEPAcontactThreshold<Type1, Type2>(geom1, geom2, gjk, epaNormal, epaPoint, epaDepth) );
   return validatedPenetration<Type1, Type2>(geom1, geom2, epaValid, epaNormal, epaPoint, epaDepth, normal, contactPoint, penetrationDepth);
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Support function of the Minkowski difference \a geom1 - \a geom2 in direction \a n.
 *
 * \param geom1 The first body.
 * \param geom2 The second body.
 * \param n Unit direction.
 * \param sA Output: support point of \a geom1 in direction \a n.
 * \param sB Output: support point of \a geom2 in direction \a -n.
 * \return \f$ h(n) = s_1(n) \cdot n - s_2(-n) \cdot n \f$.
 *
 * For every unit direction \f$ -h(n) \f$ is an upper bound of the signed distance of the two
 * bodies, and \f$ -\min_{|n|=1} h(n) \f$ IS the signed distance (penetration depth when the
 * bodies overlap, minus the separation otherwise). Any contact geometry handed out by the
 * GJK/EPA path is therefore certified through this function only.
 */
template < typename Type1 , typename Type2 >
inline real MaxContacts::supportDifference(Type1 geom1, Type2 geom2, const Vec3& n, Vec3& sA, Vec3& sB)
{
   sA = geom1->support( n );
   sB = geom2->support( -n );
   return trans( sA - sB ) * n;
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Local minimisation of the difference support function on the unit sphere.
 *
 * \param geom1 The first body.
 * \param geom2 The second body.
 * \param n In: start direction (any non-zero vector). Out: the minimising direction found.
 * \param sA Output: support point of \a geom1 in direction \a n.
 * \param sB Output: support point of \a geom2 in direction \a -n.
 * \param h Output: \f$ h(n) \f$ at the returned direction.
 * \return \a false if the start direction is degenerate or the support functions are not finite.
 *
 * The gradient of \f$ h \f$ on the unit sphere is the tangential part
 * \f$ g = s - h n \f$ of the difference support point \f$ s = s_1(n) - s_2(-n) \f$. Each
 * iteration first tries a Newton step with a finite-difference tangential Hessian (quadratic
 * convergence for smooth bodies such as ellipsoids, spheres and capsules, where plain gradient
 * descent creeps along the elongated valley of a triaxial body) and falls back to a projected
 * steepest-descent step with backtracking. A step is accepted only if it lowers \f$ h \f$, or
 * lowers \f$ |g| \f$ without raising \f$ h \f$ beyond rounding: close to the minimum the
 * decrease of \f$ h \f$ is quadratic in the angular error and vanishes below the rounding of
 * \f$ h \f$ long before the direction is converged, whereas \f$ |g| \f$ is linear in it. The
 * loop stops at \f$ |g| < 10^{-13} \f$ or when no step is accepted (kink of a polytope's
 * support function, or rounding floor). Since every evaluated \f$ h \f$ is an upper bound of
 * the signed distance the routine can never make a candidate direction worse.
 */
template < typename Type1 , typename Type2 >
inline bool MaxContacts::descendSupport(Type1 geom1, Type2 geom2, Vec3& n, Vec3& sA, Vec3& sB, real& h)
{
   if( !std::isfinite( n[0] ) || !std::isfinite( n[1] ) || !std::isfinite( n[2] ) || n.sqrLength() < real(1e-30) )
      return false;
   n.normalize();

   h = supportDifference( geom1, geom2, n, sA, sB );
   if( !std::isfinite( h ) )
      return false;

   Vec3 s( sA - sB );
   Vec3 g( s - h * n );
   real gLen( g.length() );
   real alpha( real(1) );
   const real gradTol( real(1e-13) );
   const real fdStep( real(1e-6) );

   for( size_t iter=0; iter<200 && gLen >= gradTol; ++iter ) {
      const Vec3 t1( g / gLen );
      const Vec3 t2( n % t1 );
      bool accepted( false );

      // Accept a trial direction if it improves h, or improves |g| without raising h beyond
      // the rounding level of h itself.
      const auto tryDirection = [&]( Vec3 nTrial ) -> bool {
         nTrial.normalize();
         Vec3 sA2, sB2;
         const real h2( supportDifference( geom1, geom2, nTrial, sA2, sB2 ) );
         if( !std::isfinite( h2 ) ) return false;
         const Vec3 s2( sA2 - sB2 );
         const Vec3 g2( s2 - h2 * nTrial );
         const real g2Len( g2.length() );
         const real roundoff( real(4) * Limits<real>::epsilon() * ( real(1) + std::fabs( h ) + sA.length() + sB.length() ) );
         if( h2 < h || ( g2Len < gLen && h2 <= h + roundoff ) ) {
            n = nTrial; sA = sA2; sB = sB2; s = s2; h = h2; g = g2; gLen = g2Len;
            return true;
         }
         return false;
      };

      // Newton step in the tangent plane with a finite-difference Hessian of h
      {
         Vec3 a1, b1, a2, b2;
         Vec3 n1( n + fdStep * t1 ); n1.normalize();
         Vec3 n2( n + fdStep * t2 ); n2.normalize();
         const real h1( supportDifference( geom1, geom2, n1, a1, b1 ) );
         const real h2( supportDifference( geom1, geom2, n2, a2, b2 ) );
         const Vec3 g1( ( a1 - b1 ) - h1 * n1 );
         const Vec3 g2( ( a2 - b2 ) - h2 * n2 );
         const real H11( ( trans( g1 - g ) * t1 ) / fdStep );
         const real H21( ( trans( g1 - g ) * t2 ) / fdStep );
         const real H12( ( trans( g2 - g ) * t1 ) / fdStep );
         const real H22( ( trans( g2 - g ) * t2 ) / fdStep );
         const real Hs ( real(0.5) * ( H12 + H21 ) );
         const real det( H11 * H22 - Hs * Hs );
         if( std::isfinite( det ) && H11 > real(0) && det > real(0) ) {
            // solve H d = -g_t with g_t = ( gLen, 0 ) in the ( t1, t2 ) basis
            const real d1( -( H22 * gLen ) / det );
            const real d2(  ( Hs  * gLen ) / det );
            if( std::isfinite( d1 ) && std::isfinite( d2 ) )
               accepted = tryDirection( n + d1 * t1 + d2 * t2 );
         }
      }

      // Projected steepest descent with backtracking
      if( !accepted ) {
         for( size_t bt=0; bt<40 && !accepted; ++bt ) {
            accepted = tryDirection( n - alpha * t1 );
            if( accepted ) alpha *= real(1.5);
            else           alpha *= real(0.5);
         }
      }

      if( !accepted )
         break;
   }

   return true;
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Angular tolerance below which a support direction counts as normal to a flat feature.
 *
 * The support-function minimiser ends within rounding (about 1e-15) of a face normal when a
 * smooth body rests on a flat face, but the sign of the remaining tangential components of the
 * direction still selects one corner of that face in BoxBase::support() and its relatives. Any
 * direction within this tolerance of a face (edge, cap, rim) normal is treated as exactly
 * normal to it, so that the whole feature is taken as the support set. A genuinely tilted
 * direction misclassified this way moves the witness by at most the tolerance times the
 * feature size, and the clamping onto the feature keeps edge contacts on the edge.
 */
inline real MaxContacts::supportFlatTolerance()
{
   return real(1e-9);
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Point of a body's support set in direction \a n nearest to \a target (generic case).
 *
 * \param geom The body.
 * \param n Unit direction.
 * \param target The witness point on the other body.
 * \param witness Output: unspecified for this overload.
 * \return \a false: the support point of a strictly convex body (sphere, ellipsoid) is unique
 *         and \a geom->support( n ) is already the witness.
 *
 * The overloads for boxes, capsules, cylinders and triangle meshes return \a true whenever the
 * support set in direction \a n is a segment or a face (a set on which \f$ n \cdot x \f$ is
 * constant), and then deliver the point of that set nearest to \a target: the projection of
 * \a target along \a n onto the feature, clamped to it. Any body type without a dedicated
 * overload is treated as strictly convex, which reproduces the former behaviour.
 */
template< typename Type >
inline bool MaxContacts::supportSetProjection( Type /*geom*/, const Vec3& /*n*/, const Vec3& /*target*/, Vec3& /*witness*/ )
{
   return false;
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Point of a box's support set in direction \a n nearest to \a target.
 *
 * In the box frame every coordinate whose direction component vanishes (within
 * supportFlatTolerance()) is free on the support feature, the others are fixed at the sign of
 * the component. The free coordinates of \a target are clamped to the half lengths; a corner
 * (no free coordinate) is unique and yields \a false.
 */
inline bool MaxContacts::supportSetProjection( BoxID b, const Vec3& n, const Vec3& target, Vec3& witness )
{
   const Vec3 l( real(0.5) * b->getLengths() );
   const Vec3 d( b->vectorFromWFtoBF( n ) );
   Vec3 p( b->pointFromWFtoBF( target ) );
   const real tol( supportFlatTolerance() );
   bool flat( false );

   for( size_t i=0; i<3; ++i ) {
      if( std::fabs( d[i] ) <= tol ) {
         flat = true;
         if     ( p[i] < -l[i] ) p[i] = -l[i];
         else if( p[i] >  l[i] ) p[i] =  l[i];
      }
      else {
         p[i] = ( d[i] > real(0) ) ? l[i] : -l[i];
      }
   }

   if( !flat )
      return false;

   witness = b->pointFromBFtoWF( p );
   return true;
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Point of a capsule's support set in direction \a n nearest to \a target.
 *
 * The support set is a single point of one hemispherical cap unless \a n is perpendicular to
 * the axis (within supportFlatTolerance()); then it is the line segment of the cylindrical
 * part at radius distance in direction \a n, and \a target is projected onto that segment.
 */
inline bool MaxContacts::supportSetProjection( CapsuleID c, const Vec3& n, const Vec3& target, Vec3& witness )
{
   const Vec3 d( c->vectorFromWFtoBF( n ) );
   if( std::fabs( d[0] ) > supportFlatTolerance() )
      return false;

   const real half( real(0.5) * c->getLength() );
   const Vec3 axis( c->vectorFromBFtoWF( Vec3( 1, 0, 0 ) ) );
   const Vec3 base( c->getPosition() + c->getRadius() * n );
   real x( trans( target - base ) * axis );
   if     ( x < -half ) x = -half;
   else if( x >  half ) x =  half;

   witness = base + x * axis;
   return true;
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Point of a cylinder's support set in direction \a n nearest to \a target.
 *
 * Three cases in the cylinder frame (axis along x): \a n perpendicular to the axis (within
 * supportFlatTolerance()) gives a line segment of the lateral wall, \a n parallel to the axis
 * gives an end cap disc, anything else a unique point of a rim. \a target is clamped onto the
 * segment or the disc respectively.
 */
inline bool MaxContacts::supportSetProjection( CylinderID c, const Vec3& n, const Vec3& target, Vec3& witness )
{
   const Vec3 d( c->vectorFromWFtoBF( n ) );
   const real tol( supportFlatTolerance() );
   const real half( real(0.5) * c->getLength() );
   const real radius( c->getRadius() );
   const real radial( std::sqrt( d[1]*d[1] + d[2]*d[2] ) );
   Vec3 p( c->pointFromWFtoBF( target ) );

   if( std::fabs( d[0] ) <= tol ) {
      if( radial <= tol )
         return false;   // degenerate direction
      // lateral wall: segment parallel to the axis
      if     ( p[0] < -half ) p[0] = -half;
      else if( p[0] >  half ) p[0] =  half;
      p[1] = radius * d[1] / radial;
      p[2] = radius * d[2] / radial;
   }
   else if( radial <= tol ) {
      // end cap: disc of radius 'radius'
      p[0] = ( d[0] > real(0) ) ? half : -half;
      const real r( std::sqrt( p[1]*p[1] + p[2]*p[2] ) );
      if( r > radius ) {
         p[1] *= radius / r;
         p[2] *= radius / r;
      }
   }
   else {
      return false;      // rim point: unique
   }

   witness = c->pointFromBFtoWF( p );
   return true;
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Point of a triangle mesh's support set in direction \a n nearest to \a target.
 *
 * The support set is the convex hull of all vertices whose height \f$ n \cdot v \f$ lies within
 * supportFlatTolerance() times the mesh extent of the maximum: one vertex (unique, \a false),
 * an edge (segment) or a facet (convex polygon in the support plane). \a target is projected
 * along \a n onto the support plane and clamped to the segment or the polygon (nearest point of
 * the polygon: itself if inside, else the nearest point of the boundary). Costs one pass over
 * the vertices, once per accepted contact.
 */
inline bool MaxContacts::supportSetProjection( TriangleMeshID m, const Vec3& n, const Vec3& target, Vec3& witness )
{
   const Vertices& v( m->getWFVertices() );
   if( v.size() < 2 )
      return false;

   const Vec3& gpos( m->getPosition() );
   real hmax( -Limits<real>::inf() );
   real extent( real(0) );
   for( size_t i=0; i<v.size(); ++i ) {
      hmax   = std::max( hmax, trans( n ) * v[i] );
      extent = std::max( extent, ( v[i] - gpos ).length() );
   }
   const real tol( supportFlatTolerance() * ( real(1) + extent ) );

   std::vector<Vec3> set;
   for( size_t i=0; i<v.size(); ++i ) {
      if( trans( n ) * v[i] >= hmax - tol )
         set.push_back( v[i] );
   }
   if( set.size() < 2 )
      return false;

   // Projection of the target along n onto the support plane
   const Vec3 t( target + ( hmax - trans( n ) * target ) * n );

   const auto nearestOnSegment = [&]( const Vec3& a, const Vec3& b ) -> Vec3 {
      const Vec3 ab( b - a );
      const real len2( ab.sqrLength() );
      if( len2 <= real(0) ) return a;
      real s( ( trans( t - a ) * ab ) / len2 );
      if( s < real(0) ) s = real(0); else if( s > real(1) ) s = real(1);
      return a + s * ab;
   };

   if( set.size() == 2 ) {
      witness = nearestOnSegment( set[0], set[1] );
      return true;
   }

   // Convex polygon: order the vertices counter-clockwise about n around their centroid
   Vec3 centroid( 0, 0, 0 );
   for( size_t i=0; i<set.size(); ++i ) centroid += set[i];
   centroid /= real( set.size() );
   Vec3 t1( set[0] - centroid );
   t1 -= ( trans( t1 ) * n ) * n;
   if( t1.sqrLength() <= real(0) ) {
      // set[0] coincides with the centroid: use any vertex off the centroid
      for( size_t i=1; i<set.size() && t1.sqrLength() <= real(0); ++i ) {
         t1 = set[i] - centroid;
         t1 -= ( trans( t1 ) * n ) * n;
      }
      if( t1.sqrLength() <= real(0) ) { witness = centroid; return true; }
   }
   t1.normalize();
   const Vec3 t2( n % t1 );
   std::vector< std::pair<real, size_t> > order( set.size() );
   for( size_t i=0; i<set.size(); ++i ) {
      const Vec3 r( set[i] - centroid );
      order[i] = std::make_pair( std::atan2( trans( r ) * t2, trans( r ) * t1 ), i );
   }
   std::sort( order.begin(), order.end() );

   bool inside( true );
   Vec3 best;
   real bestDist2( Limits<real>::inf() );
   for( size_t k=0; k<order.size(); ++k ) {
      const Vec3& a( set[ order[k].second ] );
      const Vec3& b( set[ order[ ( k + 1 ) % order.size() ].second ] );
      if( trans( ( b - a ) % ( t - a ) ) * n < real(0) )
         inside = false;
      const Vec3 q( nearestOnSegment( a, b ) );
      const real d2( ( q - t ).sqrLength() );
      if( d2 < bestDist2 ) { bestDist2 = d2; best = q; }
   }

   witness = inside ? t : best;
   return true;
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Contact point from witness points that lie on a common contact patch.
 *
 * \param geom1 The first body.
 * \param geom2 The second body.
 * \param n Final direction of the support-function minimisation (\a geom1 supported in \a n,
 *        \a geom2 in \a -n; the contact normal handed out is \a -n).
 * \param sA \a geom1->support( n ).
 * \param sB \a geom2->support( -n ).
 * \param epaValid \a true if EPA returned a result.
 * \param epaNormal EPA's contact normal (from \a geom2 to \a geom1); ignored if !\a epaValid.
 * \param epaPoint EPA's contact point (midpoint of its interpolated witness points); ignored
 *        if !\a epaValid.
 * \return The contact point, placed by pe's geometry-dependent convention (see below).
 *
 * The signed distance \f$ -h(n) \f$ does not depend on which point of a support set is taken,
 * but the contact point does. For a flat feature (box face or edge, cylinder cap or wall
 * segment, capsule wall segment, mesh facet or edge) the support point is not unique and the
 * primitive's support() picks a corner by the sign of tangential components of \a n that are
 * pure rounding, so the midpoint of two independently picked support points was displaced
 * sideways by up to half the feature size (an artificial moment arm for the normal impulse).
 * Rule: when one body's support set is a single point (strictly convex body) that point is
 * its witness, and the witness on a flat body is the point of its support set nearest to the
 * other body's witness (its projection along \a n onto the feature, clamped), so both
 * witnesses lie on the common contact patch.
 *
 * Placement follows the convention of the analytic pair functions, which is split by
 * geometry: two strictly convex bodies get the overlap midpoint \f$ (s_A + s_B)/2 \f$
 * (collideSphereSphere(); unchanged here), a strictly convex body against a flat one gets
 * the point ON THE FLAT BODY'S SURFACE, i.e. the flat body's witness (collideSpherePlane(),
 * collideSphereBox(), collideEllipsoidPlane()), so the ellipsoid-box and ellipsoid-plane paths
 * report the same point for the same geometry. When both support sets are flat, EPA's
 * interpolated witness midpoint is used if EPA converged to the same normal (correct for
 * polytope pairs), otherwise the projections are alternated once (\a sA onto \a geom2's set,
 * the result onto \a geom1's set) and the midpoint taken.
 */
template < typename Type1 , typename Type2 >
inline Vec3 MaxContacts::compatibleContactPoint( Type1 geom1, Type2 geom2, const Vec3& n, const Vec3& sA, const Vec3& sB,
                                                 bool epaValid, const Vec3& epaNormal, const Vec3& epaPoint )
{
   Vec3 a, b;
   const bool flatA( supportSetProjection( geom1,  n, sB, a ) );
   const bool flatB( supportSetProjection( geom2, -n, sA, b ) );

   if( !flatA && !flatB )
      return real(0.5) * ( sA + sB );     // both strictly convex: overlap midpoint (sphere-sphere convention)
   if( !flatB )
      return a;                           // geom1 flat: the point on its surface facing geom2's unique witness
   if( !flatA )
      return b;                           // geom2 flat: the point on its surface facing geom1's unique witness

   // Both flat: EPA's interpolated witness points if it converged to this normal
   if( epaValid && std::isfinite( epaPoint[0] ) && std::isfinite( epaPoint[1] ) && std::isfinite( epaPoint[2] )
       && epaNormal.sqrLength() > real(0.5) ) {
      Vec3 nE( epaNormal );
      nE.normalize();
      if( ( nE + n ).length() <= real(1e-6) )
         return epaPoint;
   }

   // Otherwise alternate the projections once: b faces sA, then a faces b
   Vec3 a2;
   if( !supportSetProjection( geom1, n, b, a2 ) )
      a2 = sA;
   return real(0.5) * ( a2 + b );
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Penetration depth of two convex bodies by minimising the support function.
 *
 * \param geom1 The first body.
 * \param geom2 The second body.
 * \param startNormal Start direction of the minimisation, given as a candidate contact normal
 *        (pointing from \a geom2 to \a geom1, e.g. the normal EPA returned).
 * \param normal Output: contact normal pointing from \a geom2 to \a geom1.
 * \param contactPoint Output: contact point placed by compatibleContactPoint().
 * \param penetrationDepth Output: signed distance (negative = penetration).
 * \return \a true if a contact within pe::contactThreshold was found.
 *
 * For two convex bodies the signed distance is \f$ -\min_{|n|=1} h(n) \f$ with the support
 * function of the Minkowski difference \f$ h(n) = s_1(n) \cdot n - s_2(-n) \cdot n \f$: when
 * the bodies overlap the origin lies inside the difference, \f$ h \ge 0 \f$ everywhere and the
 * minimum is the penetration depth along the minimising direction; when they are separated the
 * minimum is minus the separation. See descendSupport() for the minimiser.
 */
template < typename Type1 , typename Type2 >
inline bool MaxContacts::supportDescentPenetration(Type1 geom1, Type2 geom2, const Vec3& startNormal, Vec3& normal, Vec3& contactPoint, real& penetrationDepth)
{
   Vec3 n( -startNormal );
   Vec3 sA, sB;
   real h;
   if( !descendSupport( geom1, geom2, n, sA, sB, h ) )
      return false;

   penetrationDepth = -h;       // signed distance: negative for penetration
   if( !std::isfinite( penetrationDepth ) || penetrationDepth >= contactThreshold )
      return false;

   normal = -n;                 // from geom2 to geom1
   contactPoint = compatibleContactPoint( geom1, geom2, n, sA, sB, false, Vec3(), Vec3() );
   return true;
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Penetration depth of two convex bodies by minimising the support function.
 *
 * \param geom1 The first body.
 * \param geom2 The second body.
 * \param normal Output: contact normal pointing from \a geom2 to \a geom1.
 * \param contactPoint Output: contact point placed by compatibleContactPoint().
 * \param penetrationDepth Output: signed distance (negative = penetration).
 * \return \a true if a contact within pe::contactThreshold was found.
 *
 * Starts the minimisation from the direction from \a geom1 to \a geom2, the basin that holds
 * the shallow minimum EPA misses. Returns \a false if the two centers coincide.
 */
template < typename Type1 , typename Type2 >
inline bool MaxContacts::supportDescentPenetration(Type1 geom1, Type2 geom2, Vec3& normal, Vec3& contactPoint, real& penetrationDepth)
{
   const Vec3 d( geom1->getPosition() - geom2->getPosition() );   // = -( direction from geom1 to geom2 )
   if( d.sqrLength() < real(1e-30) )
      return false;
   return supportDescentPenetration<Type1, Type2>( geom1, geom2, d, normal, contactPoint, penetrationDepth );
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Certified contact geometry after a GJK/EPA query, validating EPA's result.
 *
 * \param geom1 The first body.
 * \param geom2 The second body.
 * \param epaValid \a true if EPA returned a result.
 * \param epaNormal EPA's contact normal (from \a geom2 to \a geom1); ignored if !\a epaValid.
 * \param epaPoint EPA's contact point; used only when both support sets are flat, see
 *        compatibleContactPoint().
 * \param epaDepth EPA's signed penetration depth; ignored if !\a epaValid.
 * \param normal Output: contact normal pointing from \a geom2 to \a geom1.
 * \param contactPoint Output: contact point from the compatible witness points
 *        (compatibleContactPoint(): overlap midpoint for two strictly convex bodies, the
 *        flat body's surface point for a strictly convex body against a flat one).
 * \param penetrationDepth Output: signed distance (negative = penetration).
 * \return \a true if a contact within pe::contactThreshold was found.
 *
 * Acceptance criterion. EPA's depth is the distance of the closest face of a polytope
 * inscribed in the (threshold-grown) Minkowski difference. That face is the answer only if the
 * expansion converged, which the return value of doEPAcontactThreshold() does not certify:
 * when the candidate heap runs dry or the expansion stalls on a sliver face (two exactly
 * touching ellipsoids gave a depth of -7e-5 with a normal 80 degrees off the geometric one)
 * the reported depth and normal are those of an arbitrary face. The certified quantity is
 * \f$ h(n) \f$ of supportDifference(): for every unit direction \f$ -h(n) \f$ bounds the
 * signed distance from above and the minimum over all directions is the signed distance. So
 *
 *  1. EPA's normal is only used as a direction: the depth along it is recomputed from the two
 *     support functions (the witness points \f$ s_1(n), s_2(-n) \f$ are then consistent with
 *     the normal by construction). EPA counts as converged if its own depth agrees with this
 *     recomputed depth to a tolerance; the mismatch is logged, not acted upon, because the
 *     decision below does not depend on EPA's depth at all;
 *  2. the direction is refined by descendSupport() from EPA's normal and, independently, from
 *     the direction between the two centers (the basin holding the shallow minimum EPA misses
 *     and the only start when EPA fails);
 *  3. the candidate with the smallest \f$ h \f$ wins. Every candidate is an upper bound of
 *     the signed distance, so the smallest is the tightest; an exactly touching pair of
 *     smooth bodies ends with \f$ h = 0 \f$ (to rounding) along the geometric normal.
 *
 * A contact is reported if the resulting signed distance is below pe::contactThreshold.
 */
template < typename Type1 , typename Type2 >
inline bool MaxContacts::validatedPenetration(Type1 geom1, Type2 geom2, bool epaValid, const Vec3& epaNormal, const Vec3& epaPoint,
                                              real epaDepth, Vec3& normal, Vec3& contactPoint, real& penetrationDepth)
{
   bool have( false );
   Vec3 bestN, bestA, bestB;
   real bestH( real(0) );

   const auto consider = [&]( Vec3 n ) {
      Vec3 sA, sB;
      real h;
      if( !descendSupport( geom1, geom2, n, sA, sB, h ) )
         return;
      if( !have || h < bestH ) {
         have = true; bestN = n; bestA = sA; bestB = sB; bestH = h;
      }
   };

   // Candidate from the center direction
   consider( geom2->getPosition() - geom1->getPosition() );

   // Candidate from EPA's normal, after recomputing the depth along it
   if( epaValid && std::isfinite( epaNormal[0] ) && std::isfinite( epaNormal[1] ) && std::isfinite( epaNormal[2] )
       && epaNormal.sqrLength() > real(0.5) ) {
      Vec3 nE( -epaNormal );
      nE.normalize();
      Vec3 sA, sB;
      const real hE( supportDifference( geom1, geom2, nE, sA, sB ) );
      pe_LOG_DEBUG_SECTION( log ) {
         const real mismatch( std::fabs( hE + epaDepth ) );
         if( mismatch > real(1e-8) * ( real(1) + std::fabs( hE ) ) ) {
            log << "      EPA result not converged: depth " << epaDepth << " along its normal, recomputed " << -hE;
         }
      }
      consider( nE );
   }

   if( !have )
      return false;

   penetrationDepth = -bestH;   // signed distance: negative for penetration
   if( !std::isfinite( penetrationDepth ) || penetrationDepth >= contactThreshold )
      return false;

   normal = -bestN;             // from geom2 to geom1
   contactPoint = compatibleContactPoint( geom1, geom2, bestN, bestA, bestB, epaValid, epaNormal, epaPoint );
   return true;
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Threshold-grown GJK/EPA query with the validated contact geometry.
 *
 * Same accept/reject decision and result validation as gjkEPAcollideHybrid(); kept as a
 * separate entry for callers that do not want the hybrid's fast path.
 */
template < typename Type1 , typename Type2 > // ID-Type of the geometry
inline bool MaxContacts::gjkEPAcollide(Type1 geom1, Type2 geom2, Vec3& normal, Vec3& contactPoint, real& penetrationDepth)
{
   GJK gjk;
   if(gjk.doGJKcontactThreshold<Type1, Type2>(geom1, geom2)) {
      //possible penetration
      EPA epa;
      Vec3 epaNormal, epaPoint;
      real epaDepth( real(0) );
      const bool epaValid( epa.doEPAcontactThreshold<Type1, Type2>(geom1, geom2, gjk, epaNormal, epaPoint, epaDepth) );
      return validatedPenetration<Type1, Type2>(geom1, geom2, epaValid, epaNormal, epaPoint, epaDepth, normal, contactPoint, penetrationDepth);
   }

   return false;
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief TODO
 */
template < typename Type > // ID-Type of the geometry which is not a triangle mesh
inline bool MaxContacts::gjkEPAcollide(Type geom, TriangleMeshID mesh, Vec3& normal, Vec3& contactPoint, real& penetrationDepth)
{
   return gjkEPAcollide<Type, TriangleMeshID>(geom, mesh, normal, contactPoint, penetrationDepth);
}
//*************************************************************************************************




//*************************************************************************************************
/*!\brief Angular tolerance (sine) within which a feature counts as facing the contact normal.
 *
 * Used for the multi-point manifolds of addFeatureManifold(). Unlike supportFlatTolerance(),
 * which picks one witness point and therefore must be tight, this tolerance only decides which
 * feature points become contact *candidates*: every candidate is then kept or dropped by its own
 * signed distance (below pe::contactThreshold). A generous value (about 3 degrees) keeps a
 * resting body that tilts by a fraction of a degree on all of its touching points instead of
 * flickering between one and several contacts; points of a tilted feature that are not
 * touching are removed by the distance test.
 */
inline real MaxContacts::manifoldFeatureTolerance()
{
   return real(0.05);
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Touching feature of a box in direction \a d (unit, pointing towards the other body).
 *
 * A face if \a d is within manifoldFeatureTolerance() of a face normal, an edge if it is
 * perpendicular to one box axis, otherwise the support vertex.
 */
inline void MaxContacts::contactFeature( BoxID b, const Vec3& d, ContactFeature& f )
{
   const Rot3& R( b->getRotation() );
   const Vec3  e[3] = { Vec3( R[0], R[3], R[6] ), Vec3( R[1], R[4], R[7] ), Vec3( R[2], R[5], R[8] ) };
   const Vec3  h( real(0.5) * b->getLengths() );
   const real  tol( manifoldFeatureTolerance() );

   real c[3];
   int  nFree( 0 ), freeAxis( -1 ), normalAxis( -1 );
   for( int i = 0; i < 3; ++i ) {
      c[i] = trans( e[i] ) * d;
      if( std::fabs( c[i] ) <= tol ) { ++nFree; freeAxis = i; }
      else                           normalAxis = i;
   }

   Vec3 center( b->getPosition() );
   for( int i = 0; i < 3; ++i )
      if( std::fabs( c[i] ) > tol )
         center += ( c[i] > real(0) ? h[i] : -h[i] ) * e[i];

   if( nFree == 2 ) {
      const int i( ( normalAxis + 1 ) % 3 ), j( ( normalAxis + 2 ) % 3 );
      const Vec3 ei( h[i] * e[i] ), ej( h[j] * e[j] );
      f.kind   = ContactFeature::face;
      f.size   = 4;
      f.v[0]   = center + ei + ej;
      f.v[1]   = center - ei + ej;
      f.v[2]   = center - ei - ej;
      f.v[3]   = center + ei - ej;
      f.normal = ( c[normalAxis] > real(0) ? real(1) : real(-1) ) * e[normalAxis];
   }
   else if( nFree == 1 ) {
      f.kind = ContactFeature::segment;
      f.size = 2;
      f.v[0] = center - h[freeAxis] * e[freeAxis];
      f.v[1] = center + h[freeAxis] * e[freeAxis];
   }
   else {
      f.kind = ContactFeature::point;
      f.size = 1;
      f.v[0] = b->support( d );
   }
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Touching feature of a cylinder in direction \a d (unit, pointing towards the other body).
 *
 * An end cap (a regular 16-gon inscribed in the rim) if \a d is within
 * manifoldFeatureTolerance() of the axis, the lateral wall segment if \a d is perpendicular to
 * the axis, otherwise the support point on a rim. The first cap vertex is the rim point deepest
 * along \a d, so for a cap facing the other body the deepest point is exact, not a polygon
 * approximation; the other vertices only approximate the disc laterally.
 */
inline void MaxContacts::contactFeature( CylinderID c, const Vec3& d, ContactFeature& f )
{
   const Rot3& R( c->getRotation() );
   const Vec3  axis( R[0], R[3], R[6] );
   const real  ca( trans( axis ) * d );
   const real  half( real(0.5) * c->getLength() );
   const real  r( c->getRadius() );
   const real  tol( manifoldFeatureTolerance() );

   Vec3 u( d - ca * axis );
   const real radial( u.length() );
   if( radial > real(1e-12) ) u /= radial;
   else                       u = Vec3( R[1], R[4], R[7] );

   if( radial <= tol ) {
      const Vec3 capCenter( c->getPosition() + ( ca > real(0) ? half : -half ) * axis );
      const Vec3 w( axis % u );
      const real pi( real(3.14159265358979323846) );
      f.kind   = ContactFeature::face;
      f.size   = 16;
      for( size_t k = 0; k < 16; ++k ) {
         const real phi( real(2) * pi * static_cast<real>( k ) / real(16) );
         f.v[k] = capCenter + r * ( std::cos( phi ) * u + std::sin( phi ) * w );
      }
      f.normal = ( ca > real(0) ? real(1) : real(-1) ) * axis;
   }
   else if( std::fabs( ca ) <= tol ) {
      f.kind = ContactFeature::segment;
      f.size = 2;
      f.v[0] = c->getPosition() - half * axis + r * u;
      f.v[1] = c->getPosition() + half * axis + r * u;
   }
   else {
      f.kind = ContactFeature::point;
      f.size = 1;
      f.v[0] = c->support( d );
   }
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Touching feature of a capsule in direction \a d (unit, pointing towards the other body).
 *
 * The line of the lateral surface facing \a d if \a d is perpendicular to the axis (within
 * manifoldFeatureTolerance()), otherwise the support point. A capsule has no flat face.
 */
inline void MaxContacts::contactFeature( CapsuleID c, const Vec3& d, ContactFeature& f )
{
   const Rot3& R( c->getRotation() );
   const Vec3  axis( R[0], R[3], R[6] );
   const real  ca( trans( axis ) * d );

   if( std::fabs( ca ) <= manifoldFeatureTolerance() ) {
      const Vec3 u( ( d - ca * axis ).getNormalized() );
      const real half( real(0.5) * c->getLength() );
      f.kind = ContactFeature::segment;
      f.size = 2;
      f.v[0] = c->getPosition() - half * axis + c->getRadius() * u;
      f.v[1] = c->getPosition() + half * axis + c->getRadius() * u;
   }
   else {
      f.kind = ContactFeature::point;
      f.size = 1;
      f.v[0] = c->support( d );
   }
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Contact manifold between two touching features by reference-face clipping.
 *
 * \param fA Feature of body A (geom1) facing body B, i.e. in direction -n.
 * \param fB Feature of body B (geom2) facing body A, i.e. in direction +n.
 * \param n The contact normal from B to A.
 * \param out Output, room for 4 points.
 * \return Number of manifold points; 0 if the features do not form a multi-point contact.
 *
 * - face / face, face / segment: the face better aligned with \a n is the reference face; the
 *   other feature is clipped against the reference face's side planes (Sutherland-Hodgman). Each
 *   clipped point gets its signed distance to the reference plane and is placed on it (the flat
 *   body's surface), the normal is the reference face normal;
 * - segment / segment (parallel within manifoldFeatureTolerance()): the end points of the
 *   overlap of the two segments along their direction, distance along \a n, placed midway;
 * - anything involving a single point: no manifold (the caller keeps its single contact).
 *
 * Only points with a signed distance below pe::contactThreshold are kept; more than four are
 * reduced to the deepest one plus the three spanning the largest area.
 */
inline size_t MaxContacts::clipManifold( const ContactFeature& fA, const ContactFeature& fB, const Vec3& n,
                                         ManifoldPoint* out )
{
   const real tol( manifoldFeatureTolerance() );
   std::vector<ManifoldPoint> pts;

   if( fA.kind == ContactFeature::segment && fB.kind == ContactFeature::segment ) {
      Vec3 t( fA.v[1] - fA.v[0] );
      const real lenA( t.length() );
      Vec3 tB( fB.v[1] - fB.v[0] );
      const real lenB( tB.length() );
      if( lenA <= real(0) || lenB <= real(0) )
         return 0;
      t /= lenA;
      tB /= lenB;
      if( ( t % tB ).length() > tol )
         return 0;                                    // crossing lines touch in a point

      // Coordinates along t; B's segment parametrised by its projection onto t.
      real b0( trans( t ) * ( fB.v[0] - fA.v[0] ) ), b1( trans( t ) * ( fB.v[1] - fA.v[0] ) );
      const real lo( std::max( real(0), std::min( b0, b1 ) ) );
      const real hi( std::min( lenA, std::max( b0, b1 ) ) );
      if( hi - lo <= real(1e-12) * lenA )
         return 0;
      for( const real sAlong : { lo, hi } ) {
         const Vec3 pA( fA.v[0] + sAlong * t );
         const Vec3 pB( fB.v[0] + ( ( sAlong - b0 ) / ( b1 - b0 ) ) * ( fB.v[1] - fB.v[0] ) );
         const real dist( trans( n ) * ( pA - pB ) );
         if( dist < contactThreshold )
            pts.push_back( ManifoldPoint{ real(0.5) * ( pA + pB ), n, dist } );
      }
   }
   else if( fA.kind == ContactFeature::face || fB.kind == ContactFeature::face ) {
      if( fA.kind == ContactFeature::point || fB.kind == ContactFeature::point )
         return 0;

      // Reference face: the face better aligned with n (A's outward normal faces -n).
      bool refIsA;
      if( fA.kind == ContactFeature::face && fB.kind == ContactFeature::face )
         refIsA = ( -( trans( fA.normal ) * n ) >= trans( fB.normal ) * n );
      else
         refIsA = ( fA.kind == ContactFeature::face );
      const ContactFeature& ref( refIsA ? fA : fB );
      const ContactFeature& inc( refIsA ? fB : fA );
      const Vec3 nr( ref.normal );                   // outward normal of the reference body
      const Vec3 normal( refIsA ? -nr : nr );         // contact normal from B to A

      Vec3 centroid( 0, 0, 0 );
      for( size_t i = 0; i < ref.size; ++i ) centroid += ref.v[i];
      centroid /= static_cast<real>( ref.size );

      // Sutherland-Hodgman against every side plane of the reference face. A segment is
      // clipped as a degenerate polygon (both of its edges are the segment).
      std::vector<Vec3> poly( inc.v, inc.v + inc.size ), next;
      for( size_t i = 0; i < ref.size && !poly.empty(); ++i ) {
         const Vec3& p0( ref.v[i] );
         const Vec3& p1( ref.v[( i + 1 ) % ref.size] );
         Vec3 m( nr % ( p1 - p0 ) );
         if( trans( m ) * ( centroid - p0 ) < real(0) ) m = -m;
         next.clear();
         const size_t np( poly.size() );
         for( size_t k = 0; k < np; ++k ) {
            const Vec3& a( poly[k] );
            const Vec3& b( poly[( k + 1 ) % np] );
            const real da( trans( m ) * ( a - p0 ) ), db( trans( m ) * ( b - p0 ) );
            if( da >= real(0) ) next.push_back( a );
            if( ( da >= real(0) ) != ( db >= real(0) ) )
               next.push_back( a + ( da / ( da - db ) ) * ( b - a ) );
         }
         poly.swap( next );
      }

      for( const Vec3& q : poly ) {
         const real dist( trans( nr ) * ( q - ref.v[0] ) );
         if( dist >= contactThreshold )
            continue;
         const Vec3 pos( q - dist * nr );
         bool duplicate( false );
         for( const ManifoldPoint& mp : pts )
            duplicate = duplicate || ( mp.pos - pos ).sqrLength() <= real(1e-24);
         if( !duplicate )
            pts.push_back( ManifoldPoint{ pos, normal, dist } );
      }
   }
   else {
      return 0;
   }

   if( pts.size() <= 4 ) {
      std::copy( pts.begin(), pts.end(), out );
      return pts.size();
   }

   // Reduction to four points: the deepest, the one farthest from it, and the two farthest on
   // either side of the line between them (largest supporting area).
   const Vec3 nrm( pts[0].normal );
   size_t i0( 0 );
   for( size_t k = 1; k < pts.size(); ++k )
      if( pts[k].dist < pts[i0].dist ) i0 = k;
   size_t i1( i0 );
   real best( -1 );
   for( size_t k = 0; k < pts.size(); ++k ) {
      const real d2( ( pts[k].pos - pts[i0].pos ).sqrLength() );
      if( d2 > best ) { best = d2; i1 = k; }
   }
   const Vec3 edge( pts[i1].pos - pts[i0].pos );
   size_t i2( i0 ), i3( i0 );
   real smax( 0 ), smin( 0 );
   for( size_t k = 0; k < pts.size(); ++k ) {
      const real side( trans( edge % ( pts[k].pos - pts[i0].pos ) ) * nrm );
      if( side > smax ) { smax = side; i2 = k; }
      if( side < smin ) { smin = side; i3 = k; }
   }
   size_t count( 0 );
   out[count++] = pts[i0];
   if( i1 != i0 ) out[count++] = pts[i1];
   if( i2 != i0 ) out[count++] = pts[i2];
   if( i3 != i0 ) out[count++] = pts[i3];
   return count;
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Adds the multi-point manifold of a GJK/EPA contact, or the single contact.
 *
 * \param geom1 The first body (contacts are created as geom1 / geom2).
 * \param geom2 The second body.
 * \param normal The GJK/EPA contact normal, pointing from geom2 to geom1.
 * \param contactPoint The GJK/EPA contact point.
 * \param dist The GJK/EPA signed distance.
 * \param contacts Contact container for the generated contacts.
 *
 * For bodies that can touch along a line or over an area (flat faces, cylinder caps and walls,
 * capsule walls) a single GJK/EPA contact cannot support a resting body. The touching features
 * of both bodies along \a normal are clipped against each other (clipManifold()); two or more
 * resulting points replace the single contact. Otherwise, in particular whenever one feature is
 * a single point, the GJK/EPA contact is kept unchanged.
 */
template < typename Type1 , typename Type2, typename CC >
inline void MaxContacts::addFeatureManifold( Type1 geom1, Type2 geom2, const Vec3& normal, const Vec3& contactPoint,
                                             real dist, CC& contacts )
{
   ContactFeature fA, fB;
   contactFeature( geom1, -normal, fA );
   contactFeature( geom2,  normal, fB );

   ManifoldPoint manifold[4];
   const size_t count( clipManifold( fA, fB, normal, manifold ) );

   if( count >= 2 ) {
      for( size_t k = 0; k < count; ++k ) {
         pe_LOG_DEBUG_SECTION( log ) {
            log << "      Manifold contact created between body " << geom1->getID()
                << " and body " << geom2->getID() << " (dist=" << manifold[k].dist << ")";
         }
         contacts.addVertexFaceContact( geom1, geom2, manifold[k].pos, manifold[k].normal, manifold[k].dist );
      }
      return;
   }

   pe_LOG_DEBUG_SECTION( log ) {
      log << "      Contact created between body " << geom1->getID()
          << " and body " << geom2->getID() << " (dist=" << dist << ")";
   }
   contacts.addVertexFaceContact( geom1, geom2, contactPoint, normal, dist );
}
//*************************************************************************************************




//=================================================================================================
//
//  CONTACT GENERATION FUNCTIONS
//
//=================================================================================================

//*************************************************************************************************
/*!\brief Contact generation between two colliding rigid bodies.
 * \ingroup contact_generation
 *
 * \param b1 The first colliding body.
 * \param b2 The second colliding body.
 * \param contacts Contact container for the generated contacts.
 * \return void
 *
 * Calculation of all necessary contact points between two rigid bodies. This function works as
 * a dispatch function that checks the actual type of the rigid bodies and calls specialized
 * contact functions.
 *
 * \b Note: This function assumes that the two given rigid bodies are close to each other and
 * therefore potentially colliding. No further coarse collision detection test (like checking
 * the axis-aligned bounding boxes of the two bodies) is applied!
 */
template< typename CC >  // Type of the contact container
void MaxContacts::collide( BodyID b1, BodyID b2, CC& contacts )
{
   if( !b1->isCollisionEnabled() || !b2->isCollisionEnabled() )
      return;

   // Performing a collision test between the two rigid bodies
   switch( b1->getType() )
   {
      // Performing a collision test between a sphere and the second rigid body
      case sphereType:
         switch( b2->getType() ) {
            case sphereType:
               collideSphereSphere( static_body_cast<Sphere>( b1 ),
                                    static_body_cast<Sphere>( b2 ), contacts );
               break;
            case boxType:
               collideSphereBox( static_body_cast<Sphere>( b1 ),
                                 static_body_cast<Box>( b2 ), contacts );
               break;
            case capsuleType:
               collideSphereCapsule( static_body_cast<Sphere>( b1 ),
                                     static_body_cast<Capsule>( b2 ), contacts );
               break;
            case cylinderType:
               collideSphereCylinder( static_body_cast<Sphere>( b1 ),
                                      static_body_cast<Cylinder>( b2 ), contacts );
               break;
            case innerCylinderType:
               collideSphereInnerCylinder( static_body_cast<Sphere>( b1 ),
                                           static_body_cast<InnerCylinder>( b2 ), contacts );
               break;
            case planeType:
               collideSpherePlane( static_body_cast<Sphere>( b1 ),
                                   static_body_cast<Plane>( b2 ), contacts );
               break;
            case triangleMeshType:
               collideSphereTMesh( static_body_cast<Sphere>( b1 ),
                                   static_body_cast<TriangleMesh>( b2 ), contacts );
               break;
            case unionType:
               collideSphereUnion( static_body_cast<Sphere>( b1 ),
                                   static_body_cast<Union>( b2 ), contacts );
               break;
            case ellipsoidType:
               collideEllipsoidSphere( static_body_cast<Ellipsoid>( b2 ),
                                       static_body_cast<Sphere>( b1 ), contacts );
               break;
            default:
               std::ostringstream oss;
               oss << "Unknown body type (" << b2->getType() << ")!";
               throw std::runtime_error( oss.str() );
               break;
         }
         break;

      // Performing a collision test between a box and the second rigid body
      case boxType:
         switch( b2->getType() ) {
            case sphereType:
               collideSphereBox( static_body_cast<Sphere>( b2 ),
                                 static_body_cast<Box>( b1 ), contacts );
               break;
            case boxType:
               collideBoxBox( static_body_cast<Box>( b1 ),
                              static_body_cast<Box>( b2 ), contacts );
               break;
            case capsuleType:
               collideBoxCapsule( static_body_cast<Box>( b1 ),
                                  static_body_cast<Capsule>( b2 ), contacts );
               break;
            case cylinderType:
               collideBoxCylinder( static_body_cast<Box>( b1 ),
                                   static_body_cast<Cylinder>( b2 ), contacts );
               break;
            case planeType:
               collideBoxPlane( static_body_cast<Box>( b1 ),
                                static_body_cast<Plane>( b2 ), contacts );
               break;
            case triangleMeshType:
               collideBoxTMesh( static_body_cast<Box>( b1 ),
                                static_body_cast<TriangleMesh>( b2 ), contacts );
               break;
            case unionType:
               collideBoxUnion( static_body_cast<Box>( b1 ),
                                static_body_cast<Union>( b2 ), contacts );
               break;
            case ellipsoidType:
               collideEllipsoidBox( static_body_cast<Ellipsoid>( b2 ),
                                    static_body_cast<Box>( b1 ), contacts );
               break;
            default:
               std::ostringstream oss;
               oss << "Unknown body type (" << b2->getType() << ")!";
               throw std::runtime_error( oss.str() );
               break;
         }
         break;

      // Performing a collision test between a capsule and the second rigid body
      case capsuleType:
         switch( b2->getType() ) {
            case sphereType:
               collideSphereCapsule( static_body_cast<Sphere>( b2 ),
                                     static_body_cast<Capsule>( b1 ), contacts );
               break;
            case boxType:
               collideBoxCapsule( static_body_cast<Box>( b2 ),
                                  static_body_cast<Capsule>( b1 ), contacts );
               break;
            case capsuleType:
               collideCapsuleCapsule( static_body_cast<Capsule>( b1 ),
                                      static_body_cast<Capsule>( b2 ), contacts );
               break;
            case cylinderType:
               collideCapsuleCylinder( static_body_cast<Capsule>( b1 ),
                                       static_body_cast<Cylinder>( b2 ), contacts );
               break;
            case planeType:
               collideCapsulePlane( static_body_cast<Capsule>( b1 ),
                                    static_body_cast<Plane>( b2 ), contacts );
               break;
            case triangleMeshType:
               collideCapsuleTMesh( static_body_cast<Capsule>( b1 ),
                                    static_body_cast<TriangleMesh>( b2 ), contacts );
               break;
            case unionType:
               collideCapsuleUnion( static_body_cast<Capsule>( b1 ),
                                    static_body_cast<Union>( b2 ), contacts );
               break;
            case ellipsoidType:
               collideEllipsoidCapsule( static_body_cast<Ellipsoid>( b2 ),
                                        static_body_cast<Capsule>( b1 ), contacts );
               break;
            default:
               std::ostringstream oss;
               oss << "Unknown body type (" << b2->getType() << ")!";
               throw std::runtime_error( oss.str() );
               break;
         }
         break;

      // Performing a collision test between a capsule and the second rigid body
      case cylinderType:
         switch( b2->getType() ) {
            case sphereType:
               collideSphereCylinder( static_body_cast<Sphere>( b2 ),
                                      static_body_cast<Cylinder>( b1 ), contacts );
               break;
            case boxType:
               collideBoxCylinder( static_body_cast<Box>( b2 ),
                                   static_body_cast<Cylinder>( b1 ), contacts );
               break;
            case capsuleType:
               collideCapsuleCylinder( static_body_cast<Capsule>( b2 ),
                                       static_body_cast<Cylinder>( b1 ), contacts );
               break;
            case cylinderType:
               collideCylinderCylinder( static_body_cast<Cylinder>( b1 ),
                                        static_body_cast<Cylinder>( b2 ), contacts );
               break;
            case planeType:
               collideCylinderPlane( static_body_cast<Cylinder>( b1 ),
                                     static_body_cast<Plane>( b2 ), contacts );
               break;
            case triangleMeshType:
               collideCylinderTMesh( static_body_cast<Cylinder>( b1 ),
                                     static_body_cast<TriangleMesh>( b2 ), contacts );
               break;
            case unionType:
               collideCylinderUnion( static_body_cast<Cylinder>( b1 ),
                                     static_body_cast<Union>( b2 ), contacts );
               break;
            case ellipsoidType:
               collideEllipsoidCylinder( static_body_cast<Ellipsoid>( b2 ),
                                         static_body_cast<Cylinder>( b1 ), contacts );
               break;
            default:
               std::ostringstream oss;
               oss << "Unknown body type (" << b2->getType() << ")!";
               throw std::runtime_error( oss.str() );
               break;
         }
         break;

      // Performing a collision test between a plane and the second rigid body
      case planeType:
         switch( b2->getType() ) {
            case sphereType:
               collideSpherePlane( static_body_cast<Sphere>( b2 ),
                                   static_body_cast<Plane>( b1 ), contacts );
               break;
            case boxType:
               collideBoxPlane( static_body_cast<Box>( b2 ),
                                static_body_cast<Plane>( b1 ), contacts );
               break;
            case capsuleType:
               collideCapsulePlane( static_body_cast<Capsule>( b2 ),
                                    static_body_cast<Plane>( b1 ), contacts );
               break;
            case cylinderType:
               collideCylinderPlane( static_body_cast<Cylinder>( b2 ),
                                     static_body_cast<Plane>( b1 ), contacts );
               break;
            case planeType:
               return;
               break;
            case triangleMeshType:
               collidePlaneTMesh( static_body_cast<Plane>( b1 ),
                                  static_body_cast<TriangleMesh>( b2 ), contacts );
               break;
            case unionType:
               collidePlaneUnion( static_body_cast<Plane>( b1 ),
                                  static_body_cast<Union>( b2 ), contacts );
               break;
            case ellipsoidType:
               collideEllipsoidPlane( static_body_cast<Ellipsoid>( b2 ),
                                      static_body_cast<Plane>( b1 ), contacts );
               break;
            default:
               std::ostringstream oss;
               oss << "Unknown body type (" << b2->getType() << ")!";
               throw std::runtime_error( oss.str() );
               break;
         }
         break;

      // Performing a collision test between a triangle mesh and the second rigid body
      case triangleMeshType:
         switch( b2->getType() ) {
            case sphereType:
               collideSphereTMesh( static_body_cast<Sphere>( b2 ),
                                   static_body_cast<TriangleMesh>( b1 ), contacts );
               break;
            case boxType:
               collideBoxTMesh( static_body_cast<Box>( b2 ),
                                static_body_cast<TriangleMesh>( b1 ), contacts );
               break;
            case capsuleType:
               collideCapsuleTMesh( static_body_cast<Capsule>( b2 ),
                                   static_body_cast<TriangleMesh>( b1 ), contacts );
               break;
            case cylinderType:
               collideCylinderTMesh( static_body_cast<Cylinder>( b2 ),
                                     static_body_cast<TriangleMesh>( b1 ), contacts );
               break;
            case planeType:
               collidePlaneTMesh( static_body_cast<Plane>( b2 ),
                                  static_body_cast<TriangleMesh>( b1 ), contacts );
               break;
            case triangleMeshType:
               collideTMeshTMesh( static_body_cast<TriangleMesh>( b1 ),
                                  static_body_cast<TriangleMesh>( b2 ), contacts );
               break;
            case unionType:
               collideTMeshUnion( static_body_cast<TriangleMesh>( b1 ),
                                  static_body_cast<Union>( b2 ), contacts );
               break;
            case ellipsoidType:
               collideEllipsoidTMesh( static_body_cast<Ellipsoid>( b2 ),
                                      static_body_cast<TriangleMesh>( b1 ), contacts );
               break;
            default:
               std::ostringstream oss;
               oss << "Unknown body type (" << b2->getType() << ")!";
               throw std::runtime_error( oss.str() );
               break;
         }
         break;

      // Performing a collision test between a union and the second rigid body
      case unionType:
         switch( b2->getType() ) {
            case sphereType:
               collideSphereUnion( static_body_cast<Sphere>( b2 ),
                                   static_body_cast<Union>( b1 ), contacts );
               break;
            case boxType:
               collideBoxUnion( static_body_cast<Box>( b2 ),
                                static_body_cast<Union>( b1 ), contacts );
               break;
            case capsuleType:
               collideCapsuleUnion( static_body_cast<Capsule>( b2 ),
                                    static_body_cast<Union>( b1 ), contacts );
               break;
            case cylinderType:
               collideCylinderUnion( static_body_cast<Cylinder>( b2 ),
                                     static_body_cast<Union>( b1 ), contacts );
               break;
            case planeType:
               collidePlaneUnion( static_body_cast<Plane>( b2 ),
                                  static_body_cast<Union>( b1 ), contacts );
               break;
            case triangleMeshType:
               collideTMeshUnion( static_body_cast<TriangleMesh>( b2 ),
                                  static_body_cast<Union>( b1 ), contacts );
               break;
            case unionType:
               collideUnionUnion( static_body_cast<Union>( b1 ),
                                  static_body_cast<Union>( b2 ), contacts );
               break;
            case ellipsoidType:
               collideEllipsoidUnion( static_body_cast<Ellipsoid>( b2 ),
                                      static_body_cast<Union>( b1 ), contacts );
               break;
            default:
               std::ostringstream oss;
               oss << "Unknown body type (" << b2->getType() << ")!";
               throw std::runtime_error( oss.str() );
               break;
         }
         break;

      // Performing a collision test between an innerCylinder and the second rigid body
      case innerCylinderType:
         switch( b2->getType() ) {
            case cylinderType:
               break;
            case sphereType:
               collideSphereInnerCylinder( static_body_cast<Sphere>( b2 ),
                                           static_body_cast<InnerCylinder>( b1 ), contacts );
               break;
            case ellipsoidType:
               collideEllipsoidInnerCylinder( static_body_cast<Ellipsoid>( b2 ),
                                              static_body_cast<InnerCylinder>( b1 ), contacts );
               break;
            default:
               std::ostringstream oss;
               oss << "Unknown body type (" << b2->getType() << ")!";
               throw std::runtime_error( oss.str() );
               break;
         }
         break;


      // Performing a collision test between an ellipsoid and the second rigid body
      case ellipsoidType:
         switch( b2->getType() ) {
            case sphereType:
               collideEllipsoidSphere( static_body_cast<Ellipsoid>( b1 ),
                                       static_body_cast<Sphere>( b2 ), contacts );
               break;
            case boxType:
               collideEllipsoidBox( static_body_cast<Ellipsoid>( b1 ),
                                    static_body_cast<Box>( b2 ), contacts );
               break;
            case capsuleType:
               collideEllipsoidCapsule( static_body_cast<Ellipsoid>( b1 ),
                                        static_body_cast<Capsule>( b2 ), contacts );
               break;
            case cylinderType:
               collideEllipsoidCylinder( static_body_cast<Ellipsoid>( b1 ),
                                         static_body_cast<Cylinder>( b2 ), contacts );
               break;
            case innerCylinderType:
               collideEllipsoidInnerCylinder( static_body_cast<Ellipsoid>( b1 ),
                                              static_body_cast<InnerCylinder>( b2 ), contacts );
               break;
            case planeType:
               collideEllipsoidPlane( static_body_cast<Ellipsoid>( b1 ),
                                      static_body_cast<Plane>( b2 ), contacts );
               break;
            case triangleMeshType:
               collideEllipsoidTMesh( static_body_cast<Ellipsoid>( b1 ),
                                      static_body_cast<TriangleMesh>( b2 ), contacts );
               break;
            case unionType:
               collideEllipsoidUnion( static_body_cast<Ellipsoid>( b1 ),
                                      static_body_cast<Union>( b2 ), contacts );
               break;
            case ellipsoidType:
               collideEllipsoidEllipsoid( static_body_cast<Ellipsoid>( b1 ),
                                          static_body_cast<Ellipsoid>( b2 ), contacts );
               break;
            default:
               std::ostringstream oss;
               oss << "Unknown body type (" << b2->getType() << ")!";
               throw std::runtime_error( oss.str() );
               break;
         }
         break;

      // Treatment of unknown rigid body types
      default:
         std::ostringstream oss;
         oss << "Unknown body type (" << b1->getType() << ")!";
         throw std::runtime_error( oss.str() );
         break;
   }
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Contact generation between two colliding Sphere primitives.
 * \ingroup contact_generation
 *
 * \param s1 The first colliding sphere.
 * \param s2 The second colliding sphere.
 * \param contacts Contact container for the generated contacts.
 * \return void
 *
 * In the case of a collision between two spheres, only a single contact is generated. This
 * contact point lies on the connection between both centers of mass, relative to the radii
 * of the spheres.
 *
 * \image html collideSphereSphere.png
 * \image latex collideSphereSphere.eps "Collision between two spheres" width=236pt
 */
template< typename CC >  // Type of the contact container
inline void MaxContacts::collideSphereSphere( SphereID s1, SphereID s2, CC& contacts )
{
   // Force a defined order of collision detection across processes
   if( s2->getSystemID() < s1->getSystemID() )
      std::swap( s1, s2 );

   Vec3 normal( s1->getPosition() - s2->getPosition() );
   const real dist( normal.length() - s1->getRadius() - s2->getRadius() );

   // Fast path: neither lubrication forces nor a security-zone consumer is active.
   // One predictable branch, then exactly the pre-add-on hard-contact test.
   if( !lubrication::contactGenerationEnabled() ) {
      if( dist < contactThreshold ) {
         normal.normalize();
         const real k( s2->getRadius() + real(0.5) * dist );
         const Vec3 gPos( s2->getPosition() + normal * k );

         pe_LOG_DEBUG_SECTION( log ) {
            log << "      Contact created between sphere " << s1->getID()
                << " and sphere " << s2->getID() << " (dist=" << dist << ")";
         }

         contacts.addVertexFaceContact( s1, s2, gPos, normal, dist );
      }
      return;
   }

   // Extended-range path: hard contacts plus pre-contact (lubrication / security-zone)
   // pairs, blended across the hysteresis bands.
   const real contactBlend = lubrication::getContactHysteresisDelta();
   // Effective outer cutoff for this pair: relative to the pair reference radius
   // aRef = 2*R1*R2/(R1+R2) in relative-cutoff mode, legacy absolute threshold otherwise.
   const real aRef = real(2) * s1->getRadius() * s2->getRadius()
                     / ( s1->getRadius() + s2->getRadius() );
   const real lubricationThresholdValue = lubrication::lubricationCutoff( aRef );
   // the pair's blend half-width: f * h_cut with a blend fraction f > 0, else the absolute one
   const real lubricationBlend = lubrication::lubricationBlendHalfWidth( lubricationThresholdValue );

   const real hardWeight = detail::computeHardWeight( dist, contactThreshold, contactBlend );
   const real lubWeight  = lubrication::isEnabled()
                           ? detail::computeLubricationWeight( dist, contactThreshold, lubricationThresholdValue, contactBlend, lubricationBlend )
                           : real(0);

   if( hardWeight > real(0) || lubWeight > real(0) ) {
      normal.normalize();
   }

   if( hardWeight > real(0) ) {
      const real k( s2->getRadius() + real(0.5) * dist );
      const Vec3 gPos( s2->getPosition() + normal * k );

      pe_LOG_DEBUG_SECTION( log ) {
         log << "      Contact created between sphere " << s1->getID()
             << " and sphere " << s2->getID() << " (dist=" << dist
             << ", hardWeight=" << hardWeight << ")";
      }

      contacts.addVertexFaceContact( s1, s2, gPos, normal, dist );
   }

   if( lubWeight > real(0) ) {
      const real k( s2->getRadius() + real(0.5) * dist );
      const Vec3 gPos( s2->getPosition() + normal * k );

      contacts.addLubricationContact( s1, s2, gPos, normal, dist, lubWeight );
   }
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Contact generation between a Sphere and a Box.
 * \ingroup contact_generation
 *
 * \param s The colliding sphere.
 * \param b The colliding box.
 * \param contacts Contact container for the generated contacts.
 * \return void
 *
 * In the case of a contact between a sphere and a box, only a single contact point is generated.
 * This contact point is calculated by a projection of the relative distance of the sphere's
 * center of mass from the box's center of mass on the body frame coordinate system of the box.
 * For all three axes, the projection is limited by the lengths of the sides of the box. This
 * projection is transfered to the global world frame, which gives the distance from the box's
 * center of mass to the contact point.
 */
template< typename CC >  // Type of the contact container
void MaxContacts::collideSphereBox( SphereID s, BoxID b, CC& contacts )
{
   const Vec3 l( real(0.5)*b->getLengths() );  // Box half side lengths
   const Vec3& spos( s->getPosition() );       // Global position of the sphere
   const Vec3& bpos( b->getPosition() );       // Global position of the box
   const Rot3& R( b->getRotation() );          // Rotation of the box

   bool outside( false );

   // Calculating the distance between the sphere and the box
   const Vec3 d( spos - bpos );

   // Calculating the the sphere/box distance in the box's frame of reference
   Vec3 p( d[0]*R[0] + d[1]*R[3] + d[2]*R[6],
           d[0]*R[1] + d[1]*R[4] + d[2]*R[7],
           d[0]*R[2] + d[1]*R[5] + d[2]*R[8] );

   // Projection of the x-component
   if     ( p[0] < -l[0] ) { p[0] = -l[0]; outside = true; }
   else if( p[0] >  l[0] ) { p[0] =  l[0]; outside = true; }

   // Projection of the y-component
   if     ( p[1] < -l[1] ) { p[1] = -l[1]; outside = true; }
   else if( p[1] >  l[1] ) { p[1] =  l[1]; outside = true; }

   // Projection of the z-component
   if     ( p[2] < -l[2] ) { p[2] = -l[2]; outside = true; }
   else if( p[2] >  l[2] ) { p[2] =  l[2]; outside = true; }

   // Special treatment if the sphere's center of mass is inside the box
   // In this case, a contact at the sphere's center of mass with a normal away from
   // the closest face of the box is generated.
   if( !outside )
   {
      real dist( std::fabs(p[0]) - l[0] );
      size_t face( 0 );

      for( size_t i=1; i<3; ++i ) {
         const real tmp( std::fabs(p[i]) - l[i] );
         if( dist < tmp ) {
            dist = tmp;
            face = i;
         }
      }

      // Calculating the normal direction of the contact
      Vec3 n;
      n[face] = ( p[face] > real(0) ) ? real(1) : real(-1);
      n = R * n;

      // Calculating the contact distance
      dist -= s->getRadius();

      // Creating a single contact between the sphere and the box
      pe_LOG_DEBUG_SECTION( log ) {
         log << "      Contact created between sphere " << s->getID()
             << " and box " << b->getID() << " (dist=" << dist << ")";
      }

      contacts.addVertexFaceContact( s, b, spos, n, dist );
      return;
   }

   const Vec3 q( R * p );  // Transformation from the projection to the global world frame
   const Vec3 n( d - q );  // Normal direction of the contact (pointing from the box to the sphere)

   const real dist( n.length() - s->getRadius() );  // Distance between the sphere and the box

   // Creating a single contact between the sphere and the box
   if( dist < contactThreshold )
   {
      pe_LOG_DEBUG_SECTION( log ) {
         log << "      Contact created between sphere " << s->getID()
             << " and box " << b->getID() << " (dist=" << dist << ")";
      }

      contacts.addVertexFaceContact( s, b, bpos+q, n.getNormalized(), dist );
   }
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Contact generation between a Sphere and a Capsule.
 * \ingroup contact_generation
 *
 * \param s The colliding sphere.
 * \param c The colliding capsule.
 * \param contacts Contact container for the generated contacts.
 * \return void
 *
 * In case of a contact between a sphere and a capsule, a single contact point is generated.
 * This contact point is calculated by first estimating a sphere within the capsule whose
 * center of mass is on the centerline of the capsule and closest to the center of mass of
 * the colliding sphere. After this, a sphere-sphere collision is performed between the
 * capsule representation and the colliding sphere.
 *
 * \image html collideSphereCapsule.png
 * \image latex collideSphereCapsule.eps "Collision between a sphere and a capsule" width=374pt
 */
template< typename CC >  // Type of the contact container
void MaxContacts::collideSphereCapsule( SphereID s, CapsuleID c, CC& contacts )
{
   const real length( real(0.5)*c->getLength() );  // Half cylinder length
   const Vec3& spos( s->getPosition() );           // Global position of the sphere
   const Vec3& cpos( c->getPosition() );           // Global position of the capsule
   const Rot3& R( c->getRotation() );              // Rotation of the capsule

   // Calculating the relative x-position of the sphere in the frame of the capsule
   real sx( R[0]*(spos[0]-cpos[0]) + R[3]*(spos[1]-cpos[1]) + R[6]*(spos[2]-cpos[2]) );

   // Calculation the center of the sphere representing the capsule
   if( sx > length ) {
      sx = length;
   }
   else if( sx < -length ) {
      sx = -length;
   }

   const Vec3 spos2( sx*R[0]+cpos[0], sx*R[3]+cpos[1], sx*R[6]+cpos[2] );

   // Performing a sphere-sphere collision between the colliding sphere and the
   // capsule representation
   Vec3 normal( spos - spos2 );
   const real dist( normal.length() - s->getRadius() - c->getRadius() );

   if( dist < contactThreshold ) {
      normal.normalize();
      const real k( c->getRadius() + real(0.5) * dist );
      const Vec3 gPos( spos2 + normal * k );

      pe_LOG_DEBUG_SECTION( log ) {
         log << "      Contact created between sphere " << s->getID()
             << " and capsule " << c->getID() << " (dist=" << dist << ")";
      }

      contacts.addVertexFaceContact( s, c, gPos, normal, dist );
   }
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Contact generation between a Sphere and a Cylinder.
 * \ingroup contact_generation
 *
 * \param s The colliding sphere.
 * \param c The colliding cylinder.
 * \param contacts Contact container for the generated contacts.
 * \return void
 *
 * TODO
 */
template< typename CC >  // Type of the contact container
void MaxContacts::collideSphereCylinder( SphereID s, CylinderID c, CC& contacts )
{
   Vec3 normal;
   Vec3 contactPoint;
   real penetrationDepth;

   if(gjkEPAcollideHybrid< SphereID, CylinderID >(s, c, normal, contactPoint, penetrationDepth)) {
      //bodys possibly overlap
      //normal points form object2 (c) to object1 (s)
      contacts.addVertexFaceContact( s, c, contactPoint, normal, penetrationDepth );
      //std::cout << "Penetration depth: " << penetrationDepth << std::endl;
      pe_LOG_DEBUG_SECTION( log ) {
         log << "      Contact created between sphere " << s->getID()
            << " and cylinder " << c->getID() << " (dist=" << penetrationDepth << ")";
      }
   }

   // Sphere-cylinder lubrication (lateral surface; lubrication::getCylinderWallTerms() only)
   pe::detail::addCylinderLubricationContact( s, c, false, contacts );
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Contact generation between a Sphere and an InnerCylinder (a closed container: the
 *        sphere lives inside).
 * \ingroup contact_generation
 *
 * \param s The colliding sphere.
 * \param c The containing inner cylinder.
 * \param contacts Contact container for the generated contacts.
 * \return void
 *
 * Up to three contacts: the lateral surface (if the sphere's centre is off the axis) and each
 * end cap within the contact band (both caps in a container hardly longer than the sphere; the
 * lower cap first). Each has the normal from the wall towards the sphere (into the container)
 * and the contact point halfway between the sphere's surface and the wall, in global
 * coordinates; a contact is created below contactThreshold and, as pe does for this container,
 * at a positive gap below wallThreshold + contactThreshold.
 *
 * The lateral contact is created at the wall point nearest to the sphere's centre only (none for
 * a centre exactly on the axis). In a container whose radial clearance R_c - R_s is not large
 * against the sphere's displacement in one step, a sphere moving to the far side can overshoot
 * the wall there by up to one step's displacement, corrected by the next step's contact: keep the
 * displacement per step below the radial clearance. (Both end caps are evaluated.)
 */
template< typename CC >  // Type of the contact container
void MaxContacts::collideSphereInnerCylinder( SphereID s, InnerCylinderID c, CC& contacts )
{
   Rot3 R1( c->getRotation() );
   R1.transpose();

   // Position of the sphere's centre in the cylinder frame (the axis is the local x axis)
   const Vec3 rPos( R1 * ( s->getPosition() - c->getPosition() ) );

   // Lateral surface
   const real dist2( std::sqrt( rPos[1] * rPos[1] + rPos[2] * rPos[2] ) );
   if( dist2 > real(0) ) {
      Vec3 normal( 0, rPos[1], rPos[2] );
      normal.normalize();
      const real dist( c->getRadius() - ( dist2 + s->getRadius() ) );
      if( dist < contactThreshold || dist < wallThreshold + contactThreshold ) {
         const real k( dist2 + s->getRadius() + real(0.5) * dist );
         const Vec3 cPos( rPos[0], 0, 0 );

         // lPos is the local position of the contact
         const Vec3 lPos( cPos + normal * k );
         const Vec3 contactPoint( c->getPosition() + c->getRotation() * lPos );
         normal = -( c->getRotation() * normal );

         // Negative dist means penetration
         contacts.addVertexFaceContact( s, c, contactPoint, normal, dist );
         pe_LOG_DEBUG_SECTION( log ) {
            log << "      Contact created between sphere " << s->getID()
                << " and the lateral surface of inner cylinder " << c->getID() << " (dist=" << dist << ")";
         }
      }
   }

   // The end caps, each one that qualifies (the lower cap first): in a container hardly longer
   // than the sphere both caps can be within the contact band, and a sphere pushed towards the
   // farther one must not pass through it
   const real hlength( c->getLength() * real(0.5) );
   for( int cap=0; cap<2; ++cap ) {
      const bool lower( cap == 0 );
      const real dist( lower ? hlength + ( rPos[0] - s->getRadius() )
                             : hlength - ( rPos[0] + s->getRadius() ) );
      if( dist < contactThreshold || dist < wallThreshold + contactThreshold ) {
         const Vec3 localNormal( lower ? real(1) : real(-1), 0, 0 );
         const Vec3 lPos( lower ? -hlength + real(0.5) * dist : hlength - real(0.5) * dist,
                          rPos[1], rPos[2] );
         const Vec3 normal( c->getRotation() * localNormal );
         const Vec3 contactPoint( c->getPosition() + c->getRotation() * lPos );
         contacts.addVertexFaceContact( s, c, contactPoint, normal, dist );
         pe_LOG_DEBUG_SECTION( log ) {
            log << "      Contact created between sphere " << s->getID()
                << " and an end cap of inner cylinder " << c->getID() << " (dist=" << dist << ")";
         }
      }
   }

   // Sphere-cylinder lubrication (lateral surface; lubrication::getCylinderWallTerms() only)
   pe::detail::addCylinderLubricationContact( s, c, true, contacts );
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Contact generation between a Sphere and a Plane.
 * \ingroup contact_generation
 *
 * \param s The colliding sphere.
 * \param p The colliding plane.
 * \param contacts Contact container for the generated contacts.
 * \return void
 *
 * In the case of a contact between a sphere and a plane, only a single contact point is
 * generated. The contact point is calculated with a projection of the global position of
 * the sphere's center of mass and the plane's normal, from which follows the distance between
 * the sphere and the plane.
 */
template< typename CC >  // Type of the contact container
inline void MaxContacts::collideSpherePlane( SphereID s, PlaneID p, CC& contacts )
{
   const real k( trans( p->getNormal() ) * s->getPosition() );
   const real dist( k - s->getRadius() - p->getDisplacement() );

   // Fast path: see collideSphereSphere.
   if( !lubrication::contactGenerationEnabled() ) {
      if( dist < contactThreshold ) {
         const Vec3 gPos( s->getPosition() - ( s->getRadius() + dist ) * p->getNormal() );

         pe_LOG_DEBUG_SECTION( log ) {
            log << "      Contact created between sphere " << s->getID()
                << " and plane " << p->getID() << " (dist=" << dist << ")";
         }

         contacts.addVertexFaceContact( s, p, gPos, p->getNormal(), dist );
      }
      return;
   }

   // Extended-range path: hard contacts plus pre-contact pairs.
   const real contactBlend = lubrication::getContactHysteresisDelta();
   // Effective outer cutoff for this pair: aRef = R_sphere for sphere-plane pairs.
   const real lubricationThresholdValue = lubrication::lubricationCutoff( s->getRadius() );
   // the pair's blend half-width: f * h_cut with a blend fraction f > 0, else the absolute one
   const real lubricationBlend = lubrication::lubricationBlendHalfWidth( lubricationThresholdValue );

   const real hardWeight = detail::computeHardWeight( dist, contactThreshold, contactBlend );
   const real lubWeight  = lubrication::isEnabled()
                           ? detail::computeLubricationWeight( dist, contactThreshold, lubricationThresholdValue, contactBlend, lubricationBlend )
                           : real(0);

   if( hardWeight > real(0) ) {
      const Vec3 gPos( s->getPosition() - ( s->getRadius() + dist ) * p->getNormal() );

      pe_LOG_DEBUG_SECTION( log ) {
         log << "      Contact created between sphere " << s->getID()
             << " and plane " << p->getID() << " (dist=" << dist
             << ", hardWeight=" << hardWeight << ")";
      }

      contacts.addVertexFaceContact( s, p, gPos, p->getNormal(), dist );
   }

   // a symmetry wall (pe/core/response/WallAttributes.h) has no lubrication pair
   if( lubWeight > real(0) && !( wallattr::anySymmetry() && wallattr::isSymmetry( p->getSystemID() ) ) ) {
      const Vec3 gPos( s->getPosition() - ( s->getRadius() + dist ) * p->getNormal() );
      contacts.addLubricationContact( s, p, gPos, p->getNormal(), dist, lubWeight );
   }
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Contact generation between a Sphere and a Triangle Mesh.
 * \ingroup contact_generation
 *
 * \param s The colliding sphere.
 * \param m The colliding triangle mesh.
 * \param contacts Contact container for the generated contacts.
 * \return void
 *
 * TODO
 *
 * With a DistanceMap on the mesh the contacts come from collideTMeshWithDistanceMap() (surface
 * samples of the sphere against the signed distance field; valid for non-convex meshes).
 */
template< typename CC >  // Type of the contact container
void MaxContacts::collideSphereTMesh( SphereID s, TriangleMeshID m, CC& contacts )
{
   // A mesh with a DistanceMap is handled on the DistanceMap alone: the mesh may be non-convex,
   // for which the GJK/EPA path below (convex support mapping) would report wrong contacts.
   if( m->hasDistanceMap() ) {
      collideTMeshWithDistanceMap( s, m, contacts );
      return;
   }


   //===========================================================================================
   //Vec3 normal;
   //Vec3 contactPoint;
   //real penetrationDepth;

   //if(gjkEPAcollideHybrid< SphereID >(s, m, normal, contactPoint, penetrationDepth)) {
   //   //bodys possibly overlap
   //   //normal points form object2 (m) to object1 (s)
   //   contacts.addVertexFaceContact( s, m, contactPoint, normal, penetrationDepth );
   //   if(normal[2] < 0) {
   //      //std::cerr << normal << "\t depth=" << penetrationDepth << std::endl;
   //   }
   //   pe_LOG_DEBUG_SECTION( log ) {
   //      log << "      Contact created between sphere " << s->getID()
   //         << " and triangle mesh " << m->getID() << " (dist=" << penetrationDepth << ")";
   //   }
   //}
   //===========================================================================================

   const Vec3 &point = s->getPosition();

   // Minimum distance and closest point on the triangle
   real minDistanceSqr = std::numeric_limits<real>::max();
   Vec3 closestPoint;
    
   const Vertices& vertices = m->getWFVertices();
   const IndicesLists& faceIndices = m->getFaceIndices();
   
   Vec3 A0, B0, C0;
   std::size_t faceIdx = 0;
   std::size_t minIdx = 0;
   Vec3 normal(0,0,0);
   // Iterate over each triangle in the mesh
   for (const auto& face : faceIndices) {
       // Get the indices of the three vertices that form the triangle
       size_t iA = face[0];
       size_t iB = face[1];
       size_t iC = face[2];

       // Retrieve the actual vertex positions from the current vertices list
       const Vec3& A = vertices[iA];
       const Vec3& B = vertices[iB];
       const Vec3& C = vertices[iC];

       // Compute the closest point on this triangle to the input point
       Vec3 currentClosestPoint = closestPointToTriangle(point, A, B, C);

       // Compute the squared distance from the input point to this closest point
       float distanceSqr = (currentClosestPoint - point).sqrLength();


       // If this is the closest point so far, update the minimum distance and store the point
       if (distanceSqr < minDistanceSqr) {
           minDistanceSqr = distanceSqr;
           closestPoint = currentClosestPoint;
           normal = point - currentClosestPoint;
           A0 = A;
           B0 = B;
           C0 = C;
           minIdx = faceIdx;
       }
       faceIdx++;
   }

   real dist = std::sqrt(minDistanceSqr) - s->getRadius();
   const Vec3& faceNormal = m->getFaceNormal(minIdx);

   normal.normalize();

   real dot = trans(normal) * faceNormal;

//   std::cout << "closest point is: " << closestPoint << " | min distance: " << std::sqrt(minDistanceSqr) - s->getRadius() << std::endl;
//   std::cout << "Dot: " << dot << std::endl;
//   std::cout << "Triangle ABC: " << A0 << " " << B0 << " " << C0 <<  " face id: " << minIdx << std::endl;
//   std::cout << "Triangle indices: " << faceIndices[minIdx][0] << " " << faceIndices[minIdx][1] << " " << faceIndices[minIdx][2] << std::endl;

   // Penetration
   //if(dist < s->getRadius()) {
   if(dist < 0) {

     //dist = -dist;
//     std::cout << "Penetration " << dist << std::endl;
//     if (dot < 0.0) {
//     // Situation 1) Penetration, sphere center is "outside"
//       
//     }
//     else {
//     // Situation 2) Penetration, sphere center is "inside"
//     dist = -dist;
//     }

   }


   if( dist < contactThreshold ) {


      pe_LOG_DEBUG_SECTION( log ) {
         log << "      Contact created between sphere " << s->getID()
             << " and TMesh " << m->getID() << " (dist=" << dist << ")";
      }

      normal.normalize();
      contacts.addVertexFaceContact( s, m, closestPoint, normal, dist );
   }

   
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Contact generation between a Sphere and a Union.
 * \ingroup contact_generation
 *
 * \param s The colliding sphere.
 * \param u The colliding union.
 * \param contacts Contact container for the generated contacts.
 * \return void
 *
 * The collision between a sphere and a union is treated as collisions between the sphere
 * and all the subbodies of the union.
 */
template< typename CC >  // Type of the contact container
inline void MaxContacts::collideSphereUnion( SphereID s, UnionID u, CC& contacts )
{
   for( Union::Iterator it=u->begin(); it!=u->end(); ++it ) {
      collide( s, *it, contacts );
   }
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Contact generation between two colliding Box primitives.
 * \ingroup contact_generation
 *
 * \param b1 The first colliding box.
 * \param b2 The second colliding box.
 * \param contacts Contact container for the generated contacts.
 * \return void
 *
 * TODO
 *
 * \image html collideBoxBox.png
 * \image latex collideBoxBox.eps "Collision between two boxes" width=800pt
 */
template< typename CC >  // Type of the contact container
void MaxContacts::collideBoxBox( BoxID b1, BoxID b2, CC& contacts )
{
   // Force a defined order of collision detection across processes
   if( b2->getSystemID() < b1->getSystemID() )
      std::swap( b1, b2 );

   // TODO: Performance optimization

   pe_LOG_DETAIL_SECTION( log ) {
      log << "      Fine collision detection between box " << b1->getID() << " and box " << b2->getID();
   }

   real maxDepth( -inf );
   bool invertNormal( false );
   unsigned int contactCase( 0 );
   Vec3 contactNormal;

   const Rot3& R1( b1->getRotation() );
   const Rot3& R2( b2->getRotation() );

   // Calculating the rotation of box 2 relative to the orientation of box 1
   const Rot3 b2_rR( trans( b1->getRotation() ) * b2->getRotation() );

   // Calculating the absolute values of the relative rotation
   const Mat3 b2_rQ( fabs( b2_rR ) );

   // Calculating the position of box 2 relative to the orientation of box 1
   const Vec3 b2_rPos( trans( b1->getRotation() ) * ( b2->getPosition() - b1->getPosition() ) );

   // Calculating the half Lengths of both boxes
   const real hl1[] = { real(0.5) * b1->getLengths()[0],
                        real(0.5) * b1->getLengths()[1],
                        real(0.5) * b1->getLengths()[2] };
   const real hl2[] = { real(0.5) * b2->getLengths()[0],
                        real(0.5) * b2->getLengths()[1],
                        real(0.5) * b2->getLengths()[2] };


   //----- Testing the three axes of box 1 -----

   real term1;

   // l = au
   term1 = std::fabs(b2_rPos[0]) - ( hl1[0] + hl2[0]*b2_rQ[0] + hl2[1]*b2_rQ[1] + hl2[2]*b2_rQ[2] );

   if( term1 > contactThreshold ) {
      pe_LOG_DETAIL_SECTION( log ) {
         log << "         Test 1 (l = au) failed!";
      }
      return;
   }
   else /* if( term1 > maxDepth ) */ {
      maxDepth      = term1;
      contactNormal = Vec3( R1[0], R1[3], R1[6] );
      contactCase   = 1;
      invertNormal  = ( b2_rPos[0] < real(0) );

      pe_LOG_DETAIL_SECTION( log ) {
         log << "         Contact test 1 succeeded!\n";
         log << "            maxDepth = " << maxDepth;
      }
   }

   // l = av
   term1 = std::fabs(b2_rPos[1]) - ( hl1[1] + hl2[0]*b2_rQ[3] + hl2[1]*b2_rQ[4] + hl2[2]*b2_rQ[5] );

   if( term1 > contactThreshold ) {
      pe_LOG_DETAIL_SECTION( log ) {
         log << "         Test 2 (l = av) failed!";
      }
      return;
   }
   else if( term1 > maxDepth ) {
      maxDepth      = term1;
      contactNormal = Vec3( R1[1], R1[4], R1[7] );
      contactCase   = 2;
      invertNormal  = ( b2_rPos[1] < real(0) );

      pe_LOG_DETAIL_SECTION( log ) {
         log << "         Contact test 2 succeeded!\n";
         log << "            maxDepth = " << maxDepth;
      }
   }

   // l = aw
   term1 = std::fabs(b2_rPos[2]) - ( hl1[2] + hl2[0]*b2_rQ[6] + hl2[1]*b2_rQ[7] + hl2[2]*b2_rQ[8] );

   if( term1 > contactThreshold ) {
      pe_LOG_DETAIL_SECTION( log ) {
         log << "         Test 3 (l = aw) failed!";
      }
      return;
   }
   else if( term1 > maxDepth ) {
      maxDepth      = term1;
      contactNormal = Vec3( R1[2], R1[5], R1[8] );
      contactCase   = 3;
      invertNormal  = ( b2_rPos[2] < real(0) );

      pe_LOG_DETAIL_SECTION( log ) {
         log << "         Contact test 3 succeeded!\n";
         log << "            maxDepth = " << maxDepth;
      }
   }


   //----- Testing the three axes of box 2 -----

   real term2;

   // l = bu
   term1 = b2_rPos[0]*b2_rR[0] + b2_rPos[1]*b2_rR[3] + b2_rPos[2]*b2_rR[6];
   term2 = std::fabs(term1) - ( hl1[0]*b2_rQ[0] + hl1[1]*b2_rQ[3] + hl1[2]*b2_rQ[6] + hl2[0] );

   if( term2 > contactThreshold ) {
      pe_LOG_DETAIL_SECTION( log ) {
         log << "         Test 4 (l = bu) failed!";
      }
      return;
   }
   else if( term2 > maxDepth ) {
      maxDepth      = term2;
      contactNormal = Vec3( R2[0], R2[3], R2[6] );
      contactCase   = 4;
      invertNormal  = ( term1 < real(0) );

      pe_LOG_DETAIL_SECTION( log ) {
         log << "         Contact test 4 succeeded!\n";
         log << "            maxDepth = " << maxDepth;
      }
   }

   // l = bv
   term1 = b2_rPos[0]*b2_rR[1] + b2_rPos[1]*b2_rR[4] + b2_rPos[2]*b2_rR[7];
   term2 = std::fabs(term1) - ( hl1[0]*b2_rQ[1] + hl1[1]*b2_rQ[4] + hl1[2]*b2_rQ[7] + hl2[1] );

   if( term2 > contactThreshold ) {
      pe_LOG_DETAIL_SECTION( log ) {
         log << "         Test 5 (l = bv) failed!";
      }
      return;
   }
   else if( term2 > maxDepth ) {
      maxDepth      = term2;
      contactNormal = Vec3( R2[1], R2[4], R2[7] );
      contactCase   = 5;
      invertNormal  = ( term1 < real(0) );

      pe_LOG_DETAIL_SECTION( log ) {
         log << "         Contact test 5 succeeded!\n";
         log << "            maxDepth = " << maxDepth;
      }
   }

   // l = bw
   term1 = b2_rPos[0]*b2_rR[2] + b2_rPos[1]*b2_rR[5] + b2_rPos[2]*b2_rR[8];
   term2 = std::fabs(term1) - ( hl1[0]*b2_rQ[2] + hl1[1]*b2_rQ[5] + hl1[2]*b2_rQ[8] + hl2[2] );

   if( term2 > contactThreshold ) {
      pe_LOG_DETAIL_SECTION( log ) {
         log << "         Test 6 (l = bw) failed!";
      }
      return;
   }
   else if( term2 > maxDepth ) {
      maxDepth      = term2;
      contactNormal = Vec3( R2[2], R2[5], R2[8] );
      contactCase   = 6;
      invertNormal  = ( term1 < real(0) );

      pe_LOG_DETAIL_SECTION( log ) {
         log << "         Contact test 6 succeeded!\n";
         log << "            maxDepth = " << maxDepth;
      }
   }


   //----- Testing the all nine combinations of the axes of the two boxes -----

   // An edge-pair axis a_i x b_j is only meaningful if the two edges are not (nearly) parallel.
   // Its length is the sine of the angle between the edges; the separation along it is computed
   // unnormalised and then divided by that length. For edges parallel up to rounding (length
   // ~1e-16) the unnormalised separation is pure rounding noise and the quotient an O(1) value of
   // random sign; a positive one used to win the axis selection and replace the real (penetrating)
   // contact by a single edge/edge contact with a positive distance. Parallel edge pairs add no
   // separating directions beyond the face normals already tested, so such axes are skipped:
   // exact for parallel edges, conservative by about this tolerance times the box size for nearly
   // parallel ones. At the tolerance, rounding noise after the division is ~1e-10, well below
   // contactThreshold, so the normalised rejection test below is reliable for every used axis.
   const real parallelEdgeTolerance( 1e-6 );

   real term3;
   real sum;
   real length;
   Vec3 normal_c;

   // l = au x bu
   term1 = b2_rPos[2] * b2_rR[3] - b2_rPos[1] * b2_rR[6];
   term2 = hl1[1] * b2_rQ[6] + hl1[2] * b2_rQ[3];
   term3 = hl2[2] * b2_rQ[1] + hl2[1] * b2_rQ[2];
   sum   = std::fabs(term1) - ( term2 + term3 );

   if( std::fabs(term1) > term2 + term3 + contactThreshold ) {
      pe_LOG_DETAIL_SECTION( log ) {
         log << "         Test 7 (l = au x bu) failed!";
      }
      return;
   }
   else {
      length = std::sqrt( sq(b2_rR[6]) + sq(b2_rR[3]) );
      if( length > parallelEdgeTolerance ) {
         sum /= length;
         if( sum > contactThreshold ) {
            // Separated along this axis; the unnormalised test above lets separations of up to
            // contactThreshold / length through.
            pe_LOG_DETAIL_SECTION( log ) {
               log << "         Normalised edge/edge axis test failed!";
            }
            return;
         }
         if( sum > maxDepth && std::fabs( sum - maxDepth ) > accuracy ) {
            maxDepth     = sum;
            normal_c     = Vec3( 0, -b2_rR[6]/length, b2_rR[3]/length );
            contactCase  = 7;
            invertNormal = ( term1 < real(0) );

            pe_LOG_DETAIL_SECTION( log ) {
               log << "         Contact test 7 succeeded!\n";
               log << "            maxDepth = " << maxDepth;
            }
         }
      }
   }

   // l = au x bv
   term1 = b2_rPos[2] * b2_rR[4] - b2_rPos[1] * b2_rR[7];
   term2 = hl1[1] * b2_rQ[7] + hl1[2] * b2_rQ[4];
   term3 = hl2[0] * b2_rQ[2] + hl2[2] * b2_rQ[0];
   sum   = std::fabs(term1) - ( term2 + term3 );

   if( std::fabs(term1) > term2 + term3 + contactThreshold ) {
      pe_LOG_DETAIL_SECTION( log ) {
         log << "         Test 8 (l = au x bv) failed!";
      }
      return;
   }
   else {
      length = std::sqrt( sq(b2_rR[7]) + sq(b2_rR[4]) );
      if( length > parallelEdgeTolerance ) {
         sum /= length;
         if( sum > contactThreshold ) {
            // Separated along this axis; the unnormalised test above lets separations of up to
            // contactThreshold / length through.
            pe_LOG_DETAIL_SECTION( log ) {
               log << "         Normalised edge/edge axis test failed!";
            }
            return;
         }
         if( sum > maxDepth && std::fabs( sum - maxDepth ) > accuracy ) {
            maxDepth     = sum;
            normal_c     = Vec3( 0, -b2_rR[7]/length, b2_rR[4]/length );
            contactCase  = 8;
            invertNormal = ( term1 < real(0) );

            pe_LOG_DETAIL_SECTION( log ) {
               log << "         Contact test 8 succeeded!\n";
               log << "            maxDepth = " << maxDepth;
            }
         }
      }
   }

   // l = au x bw
   term1 = b2_rPos[2] * b2_rR[5] - b2_rPos[1] * b2_rR[8];
   term2 = hl1[1] * b2_rQ[8] + hl1[2] * b2_rQ[5];
   term3 = hl2[1] * b2_rQ[0] + hl2[0] * b2_rQ[1];
   sum   = std::fabs(term1) - ( term2 + term3 );

   if( std::fabs(term1) > term2 + term3 + contactThreshold ) {
      pe_LOG_DETAIL_SECTION( log ) {
         log << "         Test 9 (l = au x bw) failed!";
      }
      return;
   }
   else {
      length = std::sqrt( sq(b2_rR[8]) + sq(b2_rR[5]) );
      if( length > parallelEdgeTolerance ) {
         sum /= length;
         if( sum > contactThreshold ) {
            // Separated along this axis; the unnormalised test above lets separations of up to
            // contactThreshold / length through.
            pe_LOG_DETAIL_SECTION( log ) {
               log << "         Normalised edge/edge axis test failed!";
            }
            return;
         }
         if( sum > maxDepth && std::fabs( sum - maxDepth ) > accuracy ) {
            maxDepth     = sum;
            normal_c     = Vec3( 0, -b2_rR[8]/length, b2_rR[5]/length );
            contactCase  = 9;
            invertNormal = ( term1 < real(0) );

            pe_LOG_DETAIL_SECTION( log ) {
               log << "         Contact test 9 succeeded!\n";
               log << "            maxDepth = " << maxDepth;
            }
         }
      }
   }

   // l = av x bu
   term1 = b2_rPos[0] * b2_rR[6] - b2_rPos[2] * b2_rR[0];
   term2 = hl1[2] * b2_rQ[0] + hl1[0] * b2_rQ[6];
   term3 = hl2[2] * b2_rQ[4] + hl2[1] * b2_rQ[5];
   sum   = std::fabs(term1) - ( term2 + term3 );

   if( std::fabs(term1) > term2 + term3 + contactThreshold ) {
      pe_LOG_DETAIL_SECTION( log ) {
         log << "         Test 10 (l = av x bu) failed!";
      }
      return;
   }
   else {
      length = std::sqrt( sq(b2_rR[6]) + sq(b2_rR[0]) );
      if( length > parallelEdgeTolerance ) {
         sum /= length;
         if( sum > contactThreshold ) {
            // Separated along this axis; the unnormalised test above lets separations of up to
            // contactThreshold / length through.
            pe_LOG_DETAIL_SECTION( log ) {
               log << "         Normalised edge/edge axis test failed!";
            }
            return;
         }
         if( sum > maxDepth && std::fabs( sum - maxDepth ) > accuracy ) {
            maxDepth     = sum;
            normal_c     = Vec3( b2_rR[6]/length, 0, -b2_rR[0]/length );
            contactCase  = 10;
            invertNormal = ( term1 < real(0) ) ;

            pe_LOG_DETAIL_SECTION( log ) {
               log << "         Contact test 10 succeeded!\n";
               log << "            maxDepth = " << maxDepth;
            }
         }
      }
   }

   // l = av x bv
   term1 = b2_rPos[0] * b2_rR[7] - b2_rPos[2] * b2_rR[1];
   term2 = hl1[2] * b2_rQ[1] + hl1[0] * b2_rQ[7];
   term3 = hl2[0] * b2_rQ[5] + hl2[2] * b2_rQ[3];
   sum   = std::fabs(term1) - ( term2 + term3 );

   if( std::fabs(term1) > term2 + term3 + contactThreshold ) {
      pe_LOG_DETAIL_SECTION( log ) {
         log << "         Test 11 (l = av x bv) failed!";
      }
      return;
   }
   else {
      length = std::sqrt( sq(b2_rR[7]) + sq(b2_rR[1]) );
      if( length > parallelEdgeTolerance ) {
         sum /= length;
         if( sum > contactThreshold ) {
            // Separated along this axis; the unnormalised test above lets separations of up to
            // contactThreshold / length through.
            pe_LOG_DETAIL_SECTION( log ) {
               log << "         Normalised edge/edge axis test failed!";
            }
            return;
         }
         if( sum > maxDepth && std::fabs( sum - maxDepth ) > accuracy ) {
            maxDepth     = sum;
            normal_c     = Vec3( b2_rR[7]/length, 0, -b2_rR[1]/length );
            contactCase  = 11;
            invertNormal = ( term1 < real(0) );

            pe_LOG_DETAIL_SECTION( log ) {
               log << "         Contact test 11 succeeded!\n";
               log << "            maxDepth = " << maxDepth;
            }
         }
      }
   }

   // l = av x bw
   term1 = b2_rPos[0] * b2_rR[8] - b2_rPos[2] * b2_rR[2];
   term2 = hl1[2] * b2_rQ[2] + hl1[0] * b2_rQ[8];
   term3 = hl2[1] * b2_rQ[3] + hl2[0] * b2_rQ[4];
   sum   = std::fabs(term1) - ( term2 + term3 );

   if( std::fabs(term1) > term2 + term3 + contactThreshold ) {
      pe_LOG_DETAIL_SECTION( log ) {
         log << "         Test 12 (l = av x bw) failed!";
      }
      return;
   }
   else {
      length = std::sqrt( sq(b2_rR[8]) + sq(b2_rR[2]) );
      if( length > parallelEdgeTolerance ) {
         sum /= length;
         if( sum > contactThreshold ) {
            // Separated along this axis; the unnormalised test above lets separations of up to
            // contactThreshold / length through.
            pe_LOG_DETAIL_SECTION( log ) {
               log << "         Normalised edge/edge axis test failed!";
            }
            return;
         }
         if( sum > maxDepth && std::fabs( sum - maxDepth ) > accuracy ) {
            maxDepth     = sum;
            normal_c     = Vec3( b2_rR[8]/length, 0, -b2_rR[2]/length );
            contactCase  = 12;
            invertNormal = ( term1 < real(0) );

            pe_LOG_DETAIL_SECTION( log ) {
               log << "         Contact test 12 succeeded!\n";
               log << "            maxDepth = " << maxDepth;
            }
         }
      }
   }

   // l = aw x bu
   term1 = b2_rPos[1] * b2_rR[0] - b2_rPos[0] * b2_rR[3];
   term2 = hl1[0] * b2_rQ[3] + hl1[1] * b2_rQ[0];
   term3 = hl2[2] * b2_rQ[7] + hl2[1] * b2_rQ[8];
   sum   = std::fabs(term1) - ( term2 + term3 );

   if( std::fabs(term1) > term2 + term3 + contactThreshold ) {
      pe_LOG_DETAIL_SECTION( log ) {
         log << "         Test 13 (l = aw x bu) failed!";
      }
      return;
   }
   else {
      length = std::sqrt( sq(b2_rR[3]) + sq(b2_rR[0]) );
      if( length > parallelEdgeTolerance ) {
         sum /= length;
         if( sum > contactThreshold ) {
            // Separated along this axis; the unnormalised test above lets separations of up to
            // contactThreshold / length through.
            pe_LOG_DETAIL_SECTION( log ) {
               log << "         Normalised edge/edge axis test failed!";
            }
            return;
         }
         if( sum > maxDepth && std::fabs( sum - maxDepth ) > accuracy ) {
            maxDepth     = sum;
            normal_c     = Vec3( -b2_rR[3]/length, b2_rR[0]/length, 0 );
            contactCase  = 13;
            invertNormal = ( term1 < real(0) );

            pe_LOG_DETAIL_SECTION( log ) {
               log << "         Contact test 13 succeeded!\n";
               log << "            maxDepth = " << maxDepth;
            }
         }
      }
   }

   // l = aw x bv
   term1 = b2_rPos[1] * b2_rR[1] - b2_rPos[0] * b2_rR[4];
   term2 = hl1[0] * b2_rQ[4] + hl1[1] * b2_rQ[1];
   term3 = hl2[0] * b2_rQ[8] + hl2[2] * b2_rQ[6];
   sum   = std::fabs(term1) - ( term2 + term3 );

   if( std::fabs(term1) > term2 + term3 + contactThreshold ) {
      pe_LOG_DETAIL_SECTION( log ) {
         log << "         Test 14 (l = aw x bv) failed!";
      }
      return;
   }
   else {
      length = std::sqrt( sq(b2_rR[4]) + sq(b2_rR[1]) );
      if( length > parallelEdgeTolerance ) {
         sum /= length;
         if( sum > contactThreshold ) {
            // Separated along this axis; the unnormalised test above lets separations of up to
            // contactThreshold / length through.
            pe_LOG_DETAIL_SECTION( log ) {
               log << "         Normalised edge/edge axis test failed!";
            }
            return;
         }
         if( sum > maxDepth && std::fabs( sum - maxDepth ) > accuracy ) {
            maxDepth     = sum;
            normal_c     = Vec3( -b2_rR[4]/length, b2_rR[1]/length, 0 );
            contactCase  = 14;
            invertNormal = ( term1 < real(0) );

            pe_LOG_DETAIL_SECTION( log ) {
               log << "         Contact test 14 succeeded!\n";
               log << "            maxDepth = " << maxDepth;
            }
         }
      }
   }

   // l = aw x bw
   term1 = b2_rPos[1] * b2_rR[2] - b2_rPos[0] * b2_rR[5];
   term2 = hl1[0] * b2_rQ[5] + hl1[1] * b2_rQ[2];
   term3 = hl2[1] * b2_rQ[6] + hl2[0] * b2_rQ[7];
   sum   = std::fabs(term1) - ( term2 + term3 );

   if( std::fabs(term1) > term2 + term3 + contactThreshold ) {
      pe_LOG_DETAIL_SECTION( log ) {
         log << "         Test 15 (l = aw x bw) failed!";
      }
      return;
   }
   else {
      length = std::sqrt( sq(b2_rR[5]) + sq(b2_rR[2]) );
      if( length > parallelEdgeTolerance ) {
         sum /= length;
         if( sum > contactThreshold ) {
            // Separated along this axis; the unnormalised test above lets separations of up to
            // contactThreshold / length through.
            pe_LOG_DETAIL_SECTION( log ) {
               log << "         Normalised edge/edge axis test failed!";
            }
            return;
         }
         if( sum > maxDepth && std::fabs( sum - maxDepth ) > accuracy ) {
            maxDepth     = sum;
            normal_c     = Vec3( -b2_rR[5]/length, b2_rR[2]/length, 0 );
            contactCase  = 15;
            invertNormal = ( term1 < real(0) );

            pe_LOG_DETAIL_SECTION( log ) {
               log << "         Contact test 15 succeeded!\n";
               log << "            maxDepth = " << maxDepth;
            }
         }
      }
   }


   if( contactCase == 0 ) {
      return;
   }

   if( contactCase > 6 ) {
      contactNormal =  R1 * normal_c;
   }

   if( invertNormal ) {
      contactNormal = -contactNormal;
   }


   // TEST
   pe_LOG_DETAIL_SECTION( log ) {
      log << "         Selected contact case = " << contactCase << "\n"
          << "         Contact normal = " << contactNormal << "\n"
          << "         Normal invertion? " << invertNormal;
   }


   //----- Treating edge/edge collisions -----

   if( contactCase > 6 )
   {
      pe_LOG_DETAIL_SECTION( log ) {
         log << "         Treating edge/edge collision between box " << b1->getID()
             << " and " << b2->getID() << "...";
      }

      Vec3 pB1( b1->getPosition() );
      Vec3 sign = trans(R1) * contactNormal;
      //Vec3 sign = normal_c;
      for( unsigned int i=0; i<3; ++i ) {
         sign[i] = ( sign[i]>0 ) ? ( hl1[i] ) : ( -hl1[i] );
      }
      const Vec3 tmp1( sign );
      pB1 += R1 * sign;

      Vec3 pB2 = b2->getPosition();
      sign = trans(R2) * contactNormal;
      for( int i=0; i<3; ++i ) {
         sign[i] = ( sign[i]>0 ) ? ( -hl2[i] ) : ( hl2[i] );
      }
      const Vec3 tmp2( sign );
      pB2 += R2 * sign;

      Vec3 ua, ub;
      for( int i=0; i<3; i++ ) {
         ua[i] = R1[(contactCase-7)/3 + i*3];
         ub[i] = R2[(contactCase-7)%3 + i*3];
      }

      real s, t;
      intersectLines( pB1, ua, pB2, ub, s, t );
      pB1 += s * ua;
      pB2 += t * ub;
      Vec3 gpos = real(0.5) * ( pB1 + pB2 );
      Vec3 normal = ( ua % ub ).getNormalized();

      pe_LOG_DETAIL_SECTION( log ) {
         log << "            box A (b1) = " << b1->getID() << "\n"
             << "            box B (b2) = " << b2->getID() << "\n"
             << "            normal_c   = " << normal_c << "\n"
             << "            tmp1 (for pB1) = " << tmp1 << "\n"
             << "            tmp2 (for pB2) = " << tmp2 << "\n"
             << "            pB1  = " << pB1 << "\n"
             << "            pB2  = " << pB2 << "\n"
             << "            gpos = " << gpos << "\n"
             << "            contactNormal from A to B = " << contactNormal << "\n"
             << "            contactNormal from B to A = " << -contactNormal << "\n"
             << "            ua = " << ua << "\n"
             << "            ub = " << ub << "\n"
             << "            ua x ub = " << ua % ub << "\n"
             << "            normal = " << normal << "\n\n";
      }

      // TEST
      if( trans(normal)*contactNormal < real(0) ) {
         pe_LOG_DETAIL_SECTION( log ) {
            log << "         Inverting ub!\n"
                << "         ua = " << ua << "\n"
                << "         ub = " << ub;
         }
         ub = -ub;
      }

      pe_LOG_DEBUG_SECTION( log ) {
         log << "      Edge/edge contact created between box " << b1->getID()
             << " and box " << b2->getID() << " (dist=" << maxDepth << ")";
      }

      contacts.addEdgeEdgeContact( b2, b1, gpos, contactNormal, ub, ua, maxDepth );
      return;
   }


   //----- Treating vertex/face collisions -----

   pe_LOG_DETAIL_SECTION( log ) {
      log << "         Treating vertex/face collision...";
   }

   const real* hla( hl1 );
   const real* hlb( hl2 );

   if( contactCase > 3 ) {
      std::swap( b1, b2 );
      std::swap( hla, hlb );
      contactNormal = -contactNormal;
   }

   pe_LOG_DETAIL_SECTION( log ) {
      log << "            Box A = " << b1->getID() << "\n"
          << "            Box B = " << b2->getID();
   }

   const Rot3& Ra( b1->getRotation() );
   const Rot3& Rb( b2->getRotation() );


   // Calculating the relative contact normal in the body frame of bx A
   const Vec3 normala( trans(Ra) * contactNormal );

   pe_LOG_DETAIL_SECTION( log ) {
      log << "            Relative contact normal in the body frame of A = " << normala;
   }


   // Calculating the relative contact normal in the body frame of box B
   const Vec3 normalb( trans(Rb) * contactNormal );

   pe_LOG_DETAIL_SECTION( log ) {
      log << "            Relative contact normal in the body frame of B = " << normalb;
   }


   // Estimating the collides face of box B
   unsigned int xb(0), yb(0), zb(0);

   if( std::fabs( normalb[0] ) > std::fabs( normalb[1] ) ) {
      if( std::fabs( normalb[0] ) > std::fabs( normalb[2] ) ) {
         xb = 0; yb = 1; zb = 2;
      }
      else {
         xb = 2; yb = 0; zb = 1;
      }
   }
   else if( std::fabs( normalb[1] ) > std::fabs( normalb[2] ) ) {
      xb = 1; yb = 2; zb = 0;
   }
   else {
      xb = 2; yb = 0; zb = 1;
   }


   // Estimating the colliding face of box A
   unsigned int xa(0), ya(0), za(0);

   if( contactCase < 4 ) {
      xa = contactCase - 1;
   }
   else {
      xa = contactCase - 4;
   }
   if( xa == 0 ) {
      ya = 1; za = 2;
   }
   else if( xa == 1 ) {
      ya = 2; za = 0;
   }
   else {
      ya = 0; za = 1;
   }

   pe_LOG_DETAIL_SECTION( log ) {
      log << "            Colliding face of box A:  xa = " << xa << " , ya = " << ya << " , za = " << za
          << "            Colliding face of box B:  xb = " << xb << " , yb = " << yb << " , zb = " << zb;
   }


   // Calculating the four vertices of the colliding face of box B in the frame of box B
   Vec3 vertexb[4];

   vertexb[0][xb] = ( normalb[xb] > real(0) )?( -hlb[xb] ):( hlb[xb] );
   vertexb[0][yb] = -hlb[yb];
   vertexb[0][zb] = -hlb[zb];

   vertexb[1][xb] = ( normalb[xb] > real(0) )?( -hlb[xb] ):( hlb[xb] );
   vertexb[1][yb] = hlb[yb];
   vertexb[1][zb] = -hlb[zb];

   vertexb[2][xb] = ( normalb[xb] > real(0) )?( -hlb[xb] ):( hlb[xb] );
   vertexb[2][yb] = -hlb[yb];
   vertexb[2][zb] = hlb[zb];

   vertexb[3][xb] = ( normalb[xb] > real(0) )?( -hlb[xb] ):( hlb[xb] );
   vertexb[3][yb] = hlb[yb];
   vertexb[3][zb] = hlb[zb];

   pe_LOG_DETAIL_SECTION( log ) {
      log << "            The four colliding vertices of box B:\n";
      for( unsigned int i=0; i<4; ++i ) {
         log << "               Vertex " << i+1 << ": " << vertexb[i] << "\n";
      }
   }


   // Translating the four vertices to the body frame of box A
   const Vec3 ab( b2->getPosition() - b1->getPosition() );

   Vec3 vertexba[] = { trans(Ra) * ( ab + Rb*vertexb[0] ),
                       trans(Ra) * ( ab + Rb*vertexb[1] ),
                       trans(Ra) * ( ab + Rb*vertexb[2] ),
                       trans(Ra) * ( ab + Rb*vertexb[3] ) };

   pe_LOG_DETAIL_SECTION( log ) {
      log << "            The four colliding vertices of box B relative to the body frame of A:\n";
      for( unsigned int i=0; i<4; ++i ) {
         log << "               Vertex " << i+1 << ": " << vertexba[i] << "\n";
      }
   }


   //----- Calculating the line/line intersections between the two colliding faces -----

   const real offseta( ( normala[xa] > real(0) )?( hla[xa] ):( -hla[xa] ) );
   real s, dist, tmp;

   // Intersection between v0--v1 with hla[ya]
   if( ( vertexba[0][ya] > hla[ya] ) ^ ( vertexba[1][ya] > hla[ya] ) )
   {
      s = ( hla[ya] - vertexba[0][ya] ) / ( vertexba[1][ya] - vertexba[0][ya] );

      pe_LOG_DETAIL_SECTION( log ) {
         log << "            Treating case 1\n";
         log << "               s = " << s;
      }

      if( s > real(0) && s < real(1) &&
          std::fabs( tmp = vertexba[0][za] + s*( vertexba[1][za] - vertexba[0][za] ) ) < hla[za] )
      {
         dist = std::fabs( vertexba[0][xa] + s*( vertexba[1][xa] - vertexba[0][xa] ) ) - hla[xa];
         if( dist < contactThreshold )
         {
            pe_LOG_DEBUG_SECTION( log ) {
               log << "      Vertex/face contact created between box " << b1->getID()
                   << " and box " << b2->getID() << " (dist=" << dist << ")";
            }

            Vec3 posa;
            posa[xa] = offseta;
            posa[ya] = hla[ya];
            posa[za] = tmp;

            const Vec3 gpos( b1->pointFromBFtoWF( posa ) );
            contacts.addVertexFaceContact( b2, b1, gpos, contactNormal, dist );
         }
      }
   }

   // Intersection between v0--v1 with -hla[ya]
   if( ( vertexba[0][ya] > -hla[ya] ) ^ ( vertexba[1][ya] > -hla[ya] ) )
   {
      s = ( -hla[ya] - vertexba[0][ya] ) / ( vertexba[1][ya] - vertexba[0][ya] );

      pe_LOG_DETAIL_SECTION( log ) {
         log << "            Treating case 2\n";
         log << "               s = " << s;
      }

      if( s > real(0) && s < real(1) &&
          std::fabs( tmp = vertexba[0][za] + s*( vertexba[1][za] - vertexba[0][za] ) ) < hla[za] )
      {
         dist = std::fabs( vertexba[0][xa] + s*( vertexba[1][xa] - vertexba[0][xa] ) ) - hla[xa];
         if( dist < contactThreshold )
         {
            pe_LOG_DEBUG_SECTION( log ) {
               log << "      Vertex/face contact created between box " << b1->getID()
                   << " and box " << b2->getID() << " (dist=" << dist << ")";
            }

            Vec3 posa;
            posa[xa] = offseta;
            posa[ya] = -hla[ya];
            posa[za] = tmp;

            const Vec3 gpos( b1->pointFromBFtoWF( posa ) );
            contacts.addVertexFaceContact( b2, b1, gpos, contactNormal, dist );
         }
      }
   }

   // Intersection between v0--v1 with hla[za]
   if( ( vertexba[0][za] > hla[za] ) ^ ( vertexba[1][za] > hla[za] ) )
   {
      s = ( hla[za] - vertexba[0][za] ) / ( vertexba[1][za] - vertexba[0][za] );

      pe_LOG_DETAIL_SECTION( log ) {
         log << "            Treating case 3\n";
         log << "               s = " << s;
      }

      if( s > real(0) && s < real(1) &&
          std::fabs( tmp = vertexba[0][ya] + s*( vertexba[1][ya] - vertexba[0][ya] ) ) < hla[ya] )
      {
         dist = std::fabs( vertexba[0][xa] + s*( vertexba[1][xa] - vertexba[0][xa] ) ) - hla[xa];
         if( dist < contactThreshold )
         {
            pe_LOG_DEBUG_SECTION( log ) {
               log << "      Vertex/face contact created between box " << b1->getID()
                   << " and box " << b2->getID() << " (dist=" << dist << ")";
            }

            Vec3 posa;
            posa[xa] = offseta;
            posa[ya] = tmp;
            posa[za] = hla[za];

            const Vec3 gpos( b1->pointFromBFtoWF( posa ) );
            contacts.addVertexFaceContact( b2, b1, gpos, contactNormal, dist );
         }
      }
   }

   // Intersection between v0--v1 with -hla[za]
   if( ( vertexba[0][za] > -hla[za] ) ^ ( vertexba[1][za] > -hla[za] ) )
   {
      s = ( -hla[za] - vertexba[0][za] ) / ( vertexba[1][za] - vertexba[0][za] );

      pe_LOG_DETAIL_SECTION( log ) {
         log << "            Treating case 4\n";
         log << "               s = " << s;
      }

      if( s > real(0) && s < real(1) &&
          std::fabs( tmp = vertexba[0][ya] + s*( vertexba[1][ya] - vertexba[0][ya] ) ) < hla[ya] )
      {
         dist = std::fabs( vertexba[0][xa] + s*( vertexba[1][xa] - vertexba[0][xa] ) ) - hla[xa];
         if( dist < contactThreshold )
         {
            pe_LOG_DEBUG_SECTION( log ) {
               log << "      Vertex/face contact created between box " << b1->getID()
                   << " and box " << b2->getID() << " (dist=" << dist << ")";
            }

            Vec3 posa;
            posa[xa] = offseta;
            posa[ya] = tmp;
            posa[za] = -hla[za];

            const Vec3 gpos( b1->pointFromBFtoWF( posa ) );
            contacts.addVertexFaceContact( b2, b1, gpos, contactNormal, dist );
         }
      }
   }


   // Intersection between v0--v2 with hla[ya]
   if( ( vertexba[0][ya] > hla[ya] ) ^ ( vertexba[2][ya] > hla[ya] ) )
   {
      s = ( hla[ya] - vertexba[0][ya] ) / ( vertexba[2][ya] - vertexba[0][ya] );

      pe_LOG_DETAIL_SECTION( log ) {
         log << "            Treating case 5\n";
         log << "               s = " << s;
      }

      if( s > real(0) && s < real(1) &&
          std::fabs( tmp = vertexba[0][za] + s*( vertexba[2][za] - vertexba[0][za] ) ) < hla[za] )
      {
         dist = std::fabs( vertexba[0][xa] + s*( vertexba[2][xa] - vertexba[0][xa] ) ) - hla[xa];
         if( dist < contactThreshold )
         {
            pe_LOG_DEBUG_SECTION( log ) {
               log << "      Vertex/face contact created between box " << b1->getID()
                   << " and box " << b2->getID() << " (dist=" << dist << ")";
            }

            Vec3 posa;
            posa[xa] = offseta;
            posa[ya] = hla[ya];
            posa[za] = tmp;

            const Vec3 gpos( b1->pointFromBFtoWF( posa ) );
            contacts.addVertexFaceContact( b2, b1, gpos, contactNormal, dist );
         }
      }
   }

   // Intersection between v0--v2 with -hla[ya]
   if( ( vertexba[0][ya] > -hla[ya] ) ^ ( vertexba[2][ya] > -hla[ya] ) )
   {
      s = ( -hla[ya] - vertexba[0][ya] ) / ( vertexba[2][ya] - vertexba[0][ya] );

      pe_LOG_DETAIL_SECTION( log ) {
         log << "            Treating case 6\n";
         log << "               s = " << s;
      }

      if( s > real(0) && s < real(1) &&
          std::fabs( tmp = vertexba[0][za] + s*( vertexba[2][za] - vertexba[0][za] ) ) < hla[za] )
      {
         dist = std::fabs( vertexba[0][xa] + s*( vertexba[2][xa] - vertexba[0][xa] ) ) - hla[xa];
         if( dist < contactThreshold )
         {
            pe_LOG_DEBUG_SECTION( log ) {
               log << "      Vertex/face contact created between box " << b1->getID()
                   << " and box " << b2->getID() << " (dist=" << dist << ")";
            }

            Vec3 posa;
            posa[xa] = offseta;
            posa[ya] = -hla[ya];
            posa[za] = tmp;

            const Vec3 gpos( b1->pointFromBFtoWF( posa ) );
            contacts.addVertexFaceContact( b2, b1, gpos, contactNormal, dist );
         }
      }
   }

   // Intersection between v0--v2 with hla[za]
   if( ( vertexba[0][za] > hla[za] ) ^ ( vertexba[2][za] > hla[za] ) )
   {
      s = ( hla[za] - vertexba[0][za] ) / ( vertexba[2][za] - vertexba[0][za] );

      pe_LOG_DETAIL_SECTION( log ) {
         log << "            Treating case 7\n";
         log << "               s = " << s;
      }

      if( s > real(0) && s < real(1) &&
          std::fabs( tmp = vertexba[0][ya] + s*( vertexba[2][ya] - vertexba[0][ya] ) ) < hla[ya] )
      {
         dist = std::fabs( vertexba[0][xa] + s*( vertexba[2][xa] - vertexba[0][xa] ) ) - hla[xa];
         if( dist < contactThreshold )
         {
            pe_LOG_DEBUG_SECTION( log ) {
               log << "      Vertex/face contact created between box " << b1->getID()
                   << " and box " << b2->getID() << " (dist=" << dist << ")";
            }

            Vec3 posa;
            posa[xa] = offseta;
            posa[ya] = tmp;
            posa[za] = hla[za];

            const Vec3 gpos( b1->pointFromBFtoWF( posa ) );
            contacts.addVertexFaceContact( b2, b1, gpos, contactNormal, dist );
         }
      }
   }

   // Intersection between v0--v2 with -hla[za]
   if( ( vertexba[0][za] > -hla[za] ) ^ ( vertexba[2][za] > -hla[za] ) )
   {
      s = ( -hla[za] - vertexba[0][za] ) / ( vertexba[2][za] - vertexba[0][za] );

      pe_LOG_DETAIL_SECTION( log ) {
         log << "            Treating case 8\n";
         log << "               s = " << s;
      }

      if( s > real(0) && s < real(1) &&
          std::fabs( tmp = vertexba[0][ya] + s*( vertexba[2][ya] - vertexba[0][ya] ) ) < hla[ya] )
      {
         dist = std::fabs( vertexba[0][xa] + s*( vertexba[2][xa] - vertexba[0][xa] ) ) - hla[xa];
         if( dist < contactThreshold )
         {
            pe_LOG_DEBUG_SECTION( log ) {
               log << "      Vertex/face contact created between box " << b1->getID()
                   << " and box " << b2->getID() << " (dist=" << dist << ")";
            }

            Vec3 posa;
            posa[xa] = offseta;
            posa[ya] = tmp;
            posa[za] = -hla[za];

            const Vec3 gpos( b1->pointFromBFtoWF( posa ) );
            contacts.addVertexFaceContact( b2, b1, gpos, contactNormal, dist );
         }
      }
   }


   // Intersection between v3--v1 with hla[ya]
   if( ( vertexba[3][ya] > hla[ya] ) ^ ( vertexba[1][ya] > hla[ya] ) )
   {
      s = ( hla[ya] - vertexba[3][ya] ) / ( vertexba[1][ya] - vertexba[3][ya] );

      pe_LOG_DETAIL_SECTION( log ) {
         log << "            Treating case 9\n";
         log << "               s = " << s;
      }

      if( s > real(0) && s < real(1) &&
          std::fabs( tmp = vertexba[3][za] + s*( vertexba[1][za] - vertexba[3][za] ) ) < hla[za] )
      {
         dist = std::fabs( vertexba[3][xa] + s*( vertexba[1][xa] - vertexba[3][xa] ) ) - hla[xa];
         if( dist < contactThreshold )
         {
            pe_LOG_DEBUG_SECTION( log ) {
               log << "      Vertex/face contact created between box " << b1->getID()
                   << " and box " << b2->getID() << " (dist=" << dist << ")";
            }

            Vec3 posa;
            posa[xa] = offseta;
            posa[ya] = hla[ya];
            posa[za] = tmp;

            const Vec3 gpos( b1->pointFromBFtoWF( posa ) );
            contacts.addVertexFaceContact( b2, b1, gpos, contactNormal, dist );
         }
      }
   }

   // Intersection between v3--v1 with -hla[ya]
   if( ( vertexba[3][ya] > -hla[ya] ) ^ ( vertexba[1][ya] > -hla[ya] ) )
   {
      s = ( -hla[ya] - vertexba[3][ya] ) / ( vertexba[1][ya] - vertexba[3][ya] );

      pe_LOG_DETAIL_SECTION( log ) {
         log << "            Treating case 10\n";
         log << "               s = " << s;
      }

      if( s > real(0) && s < real(1) &&
          std::fabs( tmp = vertexba[3][za] + s*( vertexba[1][za] - vertexba[3][za] ) ) < hla[za] )
      {
         dist = std::fabs( vertexba[3][xa] + s*( vertexba[1][xa] - vertexba[3][xa] ) ) - hla[xa];
         if( dist < contactThreshold )
         {
            pe_LOG_DEBUG_SECTION( log ) {
               log << "      Vertex/face contact created between box " << b1->getID()
                   << " and box " << b2->getID() << " (dist=" << dist << ")";
            }

            Vec3 posa;
            posa[xa] = offseta;
            posa[ya] = -hla[ya];
            posa[za] = tmp;

            const Vec3 gpos( b1->pointFromBFtoWF( posa ) );
            contacts.addVertexFaceContact( b2, b1, gpos, contactNormal, dist );
         }
      }
   }

   // Intersection between v3--v1 with hla[za]
   if( ( vertexba[3][za] > hla[za] ) ^ ( vertexba[1][za] > hla[za] ) )
   {
      s = ( hla[za] - vertexba[3][za] ) / ( vertexba[1][za] - vertexba[3][za] );

      pe_LOG_DETAIL_SECTION( log ) {
         log << "            Treating case 11\n";
         log << "               s = " << s;
      }

      if( s > real(0) && s < real(1) &&
          std::fabs( tmp = vertexba[3][ya] + s*( vertexba[1][ya] - vertexba[3][ya] ) ) < hla[ya] )
      {
         dist = std::fabs( vertexba[3][xa] + s*( vertexba[1][xa] - vertexba[3][xa] ) ) - hla[xa];
         if( dist < contactThreshold )
         {
            pe_LOG_DEBUG_SECTION( log ) {
               log << "      Vertex/face contact created between box " << b1->getID()
                   << " and box " << b2->getID() << " (dist=" << dist << ")";
            }

            Vec3 posa;
            posa[xa] = offseta;
            posa[ya] = tmp;
            posa[za] = hla[za];

            const Vec3 gpos( b1->pointFromBFtoWF( posa ) );
            contacts.addVertexFaceContact( b2, b1, gpos, contactNormal, dist );
         }
      }
   }

   // Intersection between v3--v1 with -hla[za]
   if( ( vertexba[3][za] > -hla[za] ) ^ ( vertexba[1][za] > -hla[za] ) )
   {
      s = ( -hla[za] - vertexba[3][za] ) / ( vertexba[1][za] - vertexba[3][za] );

      pe_LOG_DETAIL_SECTION( log ) {
         log << "            Treating case 12\n";
         log << "               s = " << s;
      }

      if( s > real(0) && s < real(1) &&
          std::fabs( tmp = vertexba[3][ya] + s*( vertexba[1][ya] - vertexba[3][ya] ) ) < hla[ya] )
      {
         dist = std::fabs( vertexba[3][xa] + s*( vertexba[1][xa] - vertexba[3][xa] ) ) - hla[xa];
         if( dist < contactThreshold )
         {
            pe_LOG_DEBUG_SECTION( log ) {
               log << "      Vertex/face contact created between box " << b1->getID()
                   << " and box " << b2->getID() << " (dist=" << dist << ")";
            }

            Vec3 posa;
            posa[xa] = offseta;
            posa[ya] = tmp;
            posa[za] = -hla[za];

            const Vec3 gpos( b1->pointFromBFtoWF( posa ) );
            contacts.addVertexFaceContact( b2, b1, gpos, contactNormal, dist );
         }
      }
   }


   // Intersection between v3--v2 with hla[ya]
   if( ( vertexba[3][ya] > hla[ya] ) ^ ( vertexba[2][ya] > hla[ya] ) )
   {
      s = ( hla[ya] - vertexba[3][ya] ) / ( vertexba[2][ya] - vertexba[3][ya] );

      pe_LOG_DETAIL_SECTION( log ) {
         log << "            Treating case 13\n";
         log << "               s = " << s;
      }

      if( s > real(0) && s < real(1) &&
          std::fabs( tmp = vertexba[3][za] + s*( vertexba[2][za] - vertexba[3][za] ) ) < hla[za] )
      {
         dist = std::fabs( vertexba[3][xa] + s*( vertexba[2][xa] - vertexba[3][xa] ) ) - hla[xa];
         if( dist < contactThreshold )
         {
            pe_LOG_DEBUG_SECTION( log ) {
               log << "      Vertex/face contact created between box " << b1->getID()
                   << " and box " << b2->getID() << " (dist=" << dist << ")";
            }

            Vec3 posa;
            posa[xa] = offseta;
            posa[ya] = hla[ya];
            posa[za] = tmp;

            const Vec3 gpos( b1->pointFromBFtoWF( posa ) );
            contacts.addVertexFaceContact( b2, b1, gpos, contactNormal, dist );
         }
      }
   }

   // Intersection between v3--v2 with -hla[ya]
   if( ( vertexba[3][ya] > -hla[ya] ) ^ ( vertexba[2][ya] > -hla[ya] ) )
   {
      s = ( -hla[ya] - vertexba[3][ya] ) / ( vertexba[2][ya] - vertexba[3][ya] );

      pe_LOG_DETAIL_SECTION( log ) {
         log << "            Treating case 14\n";
         log << "               s = " << s;
      }

      if( s > real(0) && s < real(1) &&
          std::fabs( tmp = vertexba[3][za] + s*( vertexba[2][za] - vertexba[3][za] ) ) < hla[za] )
      {
         dist = std::fabs( vertexba[3][xa] + s*( vertexba[2][xa] - vertexba[3][xa] ) ) - hla[xa];
         if( dist < contactThreshold )
         {
            pe_LOG_DEBUG_SECTION( log ) {
               log << "      Vertex/face contact created between box " << b1->getID()
                   << " and box " << b2->getID() << " (dist=" << dist << ")";
            }

            Vec3 posa;
            posa[xa] = offseta;
            posa[ya] = -hla[ya];
            posa[za] = tmp;

            const Vec3 gpos( b1->pointFromBFtoWF( posa ) );
            contacts.addVertexFaceContact( b2, b1, gpos, contactNormal, dist );
         }
      }
   }

   // Intersection between v3--v2 with hla[za]
   if( ( vertexba[3][za] > hla[za] ) ^ ( vertexba[2][za] > hla[za] ) )
   {
      s = ( hla[za] - vertexba[3][za] ) / ( vertexba[2][za] - vertexba[3][za] );

      pe_LOG_DETAIL_SECTION( log ) {
         log << "            Treating case 15\n";
         log << "               s = " << s;
      }

      if( s > real(0) && s < real(1) &&
          std::fabs( tmp = vertexba[3][ya] + s*( vertexba[2][ya] - vertexba[3][ya] ) ) < hla[ya] )
      {
         dist = std::fabs( vertexba[3][xa] + s*( vertexba[2][xa] - vertexba[3][xa] ) ) - hla[xa];
         if( dist < contactThreshold )
         {
            pe_LOG_DEBUG_SECTION( log ) {
               log << "      Vertex/face contact created between box " << b1->getID()
                   << " and box " << b2->getID() << " (dist=" << dist << ")";
            }

            Vec3 posa;
            posa[xa] = offseta;
            posa[ya] = tmp;
            posa[za] = hla[za];

            const Vec3 gpos( b1->pointFromBFtoWF( posa ) );
            contacts.addVertexFaceContact( b2, b1, gpos, contactNormal, dist );
         }
      }
   }

   // Intersection between v3--v2 with -hla[za]
   if( ( vertexba[3][za] > -hla[za] ) ^ ( vertexba[2][za] > -hla[za] ) )
   {
      s = ( -hla[za] - vertexba[3][za] ) / ( vertexba[2][za] - vertexba[3][za] );

      pe_LOG_DETAIL_SECTION( log ) {
         log << "            Treating case 16\n";
         log << "               s = " << s;
      }

      if( s > real(0) && s < real(1) &&
          std::fabs( tmp = vertexba[3][ya] + s*( vertexba[2][ya] - vertexba[3][ya] ) ) < hla[ya] )
      {
         dist = std::fabs( vertexba[3][xa] + s*( vertexba[2][xa] - vertexba[3][xa] ) ) - hla[xa];
         if( dist < contactThreshold )
         {
            pe_LOG_DEBUG_SECTION( log ) {
               log << "      Vertex/face contact created between box " << b1->getID()
                   << " and box " << b2->getID() << " (dist=" << dist << ")";
            }

            Vec3 posa;
            posa[xa] = offseta;
            posa[ya] = tmp;
            posa[za] = -hla[za];

            const Vec3 gpos( b1->pointFromBFtoWF( posa ) );
            contacts.addVertexFaceContact( b2, b1, gpos, contactNormal, dist );
         }
      }
   }


   //----- Calculating contact points for the vertices of box B -----

   if( std::fabs(vertexba[0][ya]) <= hla[ya] && std::fabs(vertexba[0][za]) <= hla[za] &&
       ( dist = std::fabs(vertexba[0][xa]) - hla[xa] ) < contactThreshold )
   {
      pe_LOG_DETAIL_SECTION( log ) {
         log << "            Treating case 17";
      }

      pe_LOG_DEBUG_SECTION( log ) {
         log << "      Vertex/face contact created between box " << b1->getID()
             << " and box " << b2->getID() << " (dist=" << dist << ")";
      }

      const Vec3 gpos( b1->pointFromBFtoWF( vertexba[0] ) );
      contacts.addVertexFaceContact( b2, b1, gpos, contactNormal, dist );
   }

   if( std::fabs(vertexba[1][ya]) <= hla[ya] && std::fabs(vertexba[1][za]) <= hla[za] &&
       ( dist = std::fabs(vertexba[1][xa]) - hla[xa] ) < contactThreshold )
   {
      pe_LOG_DETAIL_SECTION( log ) {
         log << "            Treating case 18";
      }

      pe_LOG_DEBUG_SECTION( log ) {
         log << "      Vertex/face contact created between box " << b1->getID()
             << " and box " << b2->getID() << " (dist=" << dist << ")";
      }

      const Vec3 gpos( b1->pointFromBFtoWF( vertexba[1] ) );
      contacts.addVertexFaceContact( b2, b1, gpos, contactNormal, dist );
   }

   if( std::fabs(vertexba[2][ya]) <= hla[ya] && std::fabs(vertexba[2][za]) <= hla[za] &&
       ( dist = std::fabs(vertexba[2][xa]) - hla[xa] ) < contactThreshold )
   {
      pe_LOG_DETAIL_SECTION( log ) {
         log << "            Treating case 19";
      }

      pe_LOG_DEBUG_SECTION( log ) {
         log << "      Vertex/face contact created between box " << b1->getID()
             << " and box " << b2->getID() << " (dist=" << dist << ")";
      }

      const Vec3 gpos( b1->pointFromBFtoWF( vertexba[2] ) );
      contacts.addVertexFaceContact( b2, b1, gpos, contactNormal, dist );
   }

   if( std::fabs(vertexba[3][ya]) <= hla[ya] && std::fabs(vertexba[3][za]) <= hla[za] &&
       ( dist = std::fabs(vertexba[3][xa]) - hla[xa] ) < contactThreshold )
   {
      pe_LOG_DETAIL_SECTION( log ) {
         log << "            Treating case 20";
      }

      pe_LOG_DEBUG_SECTION( log ) {
         log << "      Vertex/face contact created between box " << b1->getID()
             << " and box " << b2->getID() << " (dist=" << dist << ")";
      }

      const Vec3 gpos( b1->pointFromBFtoWF( vertexba[3] ) );
      contacts.addVertexFaceContact( b2, b1, gpos, contactNormal, dist );
   }


   //----- Calculating contact points for the vertices of box A -----

   // Calculating the four vertices of the colliding face of box B in the frame of box B
   Vec3 vertexa[4];

   vertexa[0][xa] = ( normala[xa] > real(0) )?( hla[xa] ):( -hla[xa] );
   vertexa[0][ya] = -hla[ya];
   vertexa[0][za] = -hla[za];

   vertexa[1][xa] = ( normala[xa] > real(0) )?( hla[xa] ):( -hla[xa] );
   vertexa[1][ya] = hla[ya];
   vertexa[1][za] = -hla[za];

   vertexa[2][xa] = ( normala[xa] > real(0) )?( hla[xa] ):( -hla[xa] );
   vertexa[2][ya] = -hla[ya];
   vertexa[2][za] = hla[za];

   vertexa[3][xa] = ( normala[xa] > real(0) )?( hla[xa] ):( -hla[xa] );
   vertexa[3][ya] = hla[ya];
   vertexa[3][za] = hla[za];

   pe_LOG_DETAIL_SECTION( log ) {
      log << "            The four colliding vertices of box A:\n";
      for( unsigned int i=0; i<4; ++i ) {
         log << "               Vertex " << i+1 << ": " << vertexa[i] << "\n";
      }
   }


   // Translating the four vertices to the body frame of box B
   const Vec3 ba( b1->getPosition() - b2->getPosition() );

   Vec3 vertexab[] = { trans(Rb) * ( ba + Ra*vertexa[0] ),
                       trans(Rb) * ( ba + Ra*vertexa[1] ),
                       trans(Rb) * ( ba + Ra*vertexa[2] ),
                       trans(Rb) * ( ba + Ra*vertexa[3] ) };

   pe_LOG_DETAIL_SECTION( log ) {
      log << "            The four colliding vertices of box A relative to the body frame of B:\n";
      for( unsigned int i=0; i<4; ++i ) {
         log << "               Vertex " << i+1 << ": " << vertexab[i] << "\n";
      }
   }


   // In order to avoid vertex/vertex-contacts to be generated twice, the evaluation whether
   // a contact point is generated for a vertex of A has the additional requirement, that
   // the vertex of A does not coincide with a vertex of B.

   if( ( ( std::fabs(vertexab[0][yb]) <= hlb[yb] && std::fabs(vertexab[0][zb]) <  hlb[zb] ) ||
         ( std::fabs(vertexab[0][yb]) <  hlb[yb] && std::fabs(vertexab[0][zb]) <= hlb[zb] ) ) &&
       ( dist = std::fabs(vertexab[0][xb]) - hlb[xb] ) < contactThreshold )
   {
      pe_LOG_DETAIL_SECTION( log ) {
         log << "            Treating case 21";
      }

      pe_LOG_DEBUG_SECTION( log ) {
         log << "      Vertex/face contact created between box " << b1->getID()
             << " and box " << b2->getID() << " (dist=" << dist << ")";
      }

      const Vec3 gpos( b2->pointFromBFtoWF( vertexab[0] ) );
      contacts.addVertexFaceContact( b2, b1, gpos, contactNormal, dist );
   }

   if( ( ( std::fabs(vertexab[1][yb]) <= hlb[yb] && std::fabs(vertexab[1][zb]) <  hlb[zb] ) ||
         ( std::fabs(vertexab[1][yb]) <  hlb[yb] && std::fabs(vertexab[1][zb]) <= hlb[zb] ) ) &&
       ( dist = std::fabs(vertexab[1][xb]) - hlb[xb] ) < contactThreshold )
   {
      pe_LOG_DETAIL_SECTION( log ) {
         log << "            Treating case 22";
      }

      pe_LOG_DEBUG_SECTION( log ) {
         log << "      Vertex/face contact created between box " << b1->getID()
             << " and box " << b2->getID() << " (dist=" << dist << ")";
      }

      const Vec3 gpos( b2->pointFromBFtoWF( vertexab[1] ) );
      contacts.addVertexFaceContact( b2, b1, gpos, contactNormal, dist );
   }

   if( ( ( std::fabs(vertexab[2][yb]) <= hlb[yb] && std::fabs(vertexab[2][zb]) <  hlb[zb] ) ||
         ( std::fabs(vertexab[2][yb]) <  hlb[yb] && std::fabs(vertexab[2][zb]) <= hlb[zb] ) ) &&
       ( dist = std::fabs(vertexab[2][xb]) - hlb[xb] ) < contactThreshold )
   {
      pe_LOG_DETAIL_SECTION( log ) {
         log << "            Treating case 23";
      }

      pe_LOG_DEBUG_SECTION( log ) {
         log << "      Vertex/face contact created between box " << b1->getID()
             << " and box " << b2->getID() << " (dist=" << dist << ")";
      }

      const Vec3 gpos( b2->pointFromBFtoWF( vertexab[2] ) );
      contacts.addVertexFaceContact( b2, b1, gpos, contactNormal, dist );
   }

   if( ( ( std::fabs(vertexab[3][yb]) <= hlb[yb] && std::fabs(vertexab[3][zb]) <  hlb[zb] ) ||
         ( std::fabs(vertexab[3][yb]) <  hlb[yb] && std::fabs(vertexab[3][zb]) <= hlb[zb] ) ) &&
       ( dist = std::fabs(vertexab[3][xb]) - hlb[xb] ) < contactThreshold )
   {
      pe_LOG_DETAIL_SECTION( log ) {
         log << "            Treating case 24";
      }

      pe_LOG_DEBUG_SECTION( log ) {
         log << "      Vertex/face contact created between box " << b1->getID()
             << " and box " << b2->getID() << " (dist=" << dist << ")";
      }

      const Vec3 gpos( b2->pointFromBFtoWF( vertexab[3] ) );
      contacts.addVertexFaceContact( b2, b1, gpos, contactNormal, dist );
   }
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Contact generation between a Box and a Capsule.
 * \ingroup contact_generation
 *
 * \param b The colliding box.
 * \param c The colliding capsule.
 * \param contacts Contact container for the generated contacts.
 * \return void
 *
 * During the collision of a box and a capsule, a maximum of two contact points is generated.
 * For most relative orientations between the box and the capsule, a single contact point is
 * generated at the closest point between the two rigid bodies (see pe::getClosestLineBoxPoints).
 * However, in case the capsule is parallel to one of the faces of the box it is possible
 * that two contact points are required.
 *
 * \image html collideBoxCapsule.png
 * \image latex collideBoxCapsule.eps "Collision between a box and a capsule" width=800pt
 */
template< typename CC >  // Type of the contact container
void MaxContacts::collideBoxCapsule( BoxID b, CapsuleID c, CC& contacts )
{
   const Rot3& R( c->getRotation() );


   //----- Calculating the first contact point between the capsule and the box -----

   // Computing the displacement of the spherical caps of the capsule in world space coordinates
   const Vec3 c_up( real(0.5)*c->getLength()*R[0],
                    real(0.5)*c->getLength()*R[3],
                    real(0.5)*c->getLength()*R[6] );

   // Computing the centers of the spherical caps in world space coordinates
   const Vec3 up  ( c->getPosition()+c_up );
   const Vec3 down( c->getPosition()-c_up );

   // Computing the closest points on the up-down-axis of the cylinder and the box
   Vec3 cp1, bp1;
   getClosestLineBoxPoints( up, down, b->getPosition(), b->getRotation(), b->getLengths(), cp1, bp1 );

   Vec3 normal1( bp1 - cp1 );
   real dist1( normal1.length() - c->getRadius() );

   // Checking the distance between the capsule and the box
   if( dist1 > contactThreshold ) return;

   // Calculating the contact normal and the position of the closest contact point
   normal1.normalize();
   const Vec3 gpos1( bp1 - real(0.5)*dist1*normal1 );

   pe_LOG_DEBUG_SECTION( log ) {
      log << "      Contact created between box " << b->getID() << " and capsule " << c->getID()
          << " (dist=" << dist1 << ", gpos=" << gpos1 << ", normal=" << normal1 << ")";
   }
   contacts.addVertexFaceContact( b, c, gpos1, normal1, dist1 );


   //----- Calculating the second contact point between the capsule and the box -----

   // Computing the closest points on the down-up-axis of the cylinder and the box
   Vec3 cp2, bp2;
   getClosestLineBoxPoints( down, up, b->getPosition(), b->getRotation(), b->getLengths(), cp2, bp2 );

   // Early exit in case the same contact point is found again
   if( cp1 == cp2 ) return;

   Vec3 normal2( bp2 - cp2 );
   real dist2( normal2.length() - c->getRadius() );

   // Calculating the contact normal and the position of the closest contact point
   normal2.normalize();
   const Vec3 gpos2( bp2 - real(0.5)*dist2*normal2 );

   pe_LOG_DEBUG_SECTION( log ) {
      log << "      Contact created between box " << b->getID() << " and capsule " << c->getID()
          << " (dist=" << dist2 << ", gpos=" << gpos2 << ", normal=" << normal2 << ")";
   }
   contacts.addVertexFaceContact( b, c, gpos2, normal2, dist2 );
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Contact generation between a Box and a Cylinder.
 * \ingroup contact_generation
 *
 * \param b The colliding box.
 * \param c The colliding cylinder.
 * \param contacts Contact container for the generated contacts.
 * \return void
 *
 * GJK/EPA gives the deepest point and the normal; addFeatureManifold() then turns it into a
 * multi-point manifold where the two bodies touch along a line or over an area: a cylinder
 * standing on a box face (up to four points), a cylinder lying on a box face (the two ends of
 * the contact line), a box standing on a cylinder cap (the box face clipped to the cap). A
 * cylinder on its rim or a box corner on the curved wall keeps the single contact.
 */
template< typename CC >  // Type of the contact container
void MaxContacts::collideBoxCylinder( BoxID b, CylinderID c, CC& contacts )
{
   Vec3 normal;
   Vec3 contactPoint;
   real penetrationDepth;

   if(gjkEPAcollideHybrid< BoxID, CylinderID >(b, c, normal, contactPoint, penetrationDepth)) {
      //normal points form object2 (c) to object1 (b)
      addFeatureManifold( b, c, normal, contactPoint, penetrationDepth, contacts );
   }
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Contact generation between a Box and a Plane.
 * \ingroup contact_generation
 *
 * \param b The colliding box.
 * \param p The colliding plane.
 * \param contacts Contact container for the generated contacts.
 * \return void
 *
 * For each corner of the box, the distance to the plane is calculated with a projection on
 * the plane's normal. For each corner, which lies on or inside the plane, a contact point is
 * generated.
 */
template< typename CC >  // Type of the contact container
void MaxContacts::collideBoxPlane( BoxID b, PlaneID p, CC& contacts )
{
   real dist, k;
   Vec3 pos;
   const Vec3& bpos( b->getPosition() );
   const Vec3& lengths( b->getLengths() );
   const Rot3& R( b->getRotation() );
   const real xrange( static_cast<real>( 0.5 )*lengths[0] );
   const real yrange( static_cast<real>( 0.5 )*lengths[1] );
   const real zrange( static_cast<real>( 0.5 )*lengths[2] );
   const Vec3 nrel( trans( b->getRotation() ) * p->getNormal() );
   const real minlength( -static_cast<real>( 0.99 )*pe::min( xrange, yrange, zrange ) );

   // Test of lower-left-front corner
   if( -xrange*nrel[0] - yrange*nrel[1] - zrange*nrel[2] < minlength )
   {
      pos = bpos + R*Vec3( -xrange, -yrange, -zrange );
      k = trans(pos) * p->getNormal();
      dist = k - p->getDisplacement();
      if( dist < contactThreshold )
      {
         pe_LOG_DEBUG_SECTION( log ) {
            log << "      Contact created between box " << b->getID()
                << " and plane " << p->getID() << " (dist=" << dist << ")";
         }

         contacts.addVertexFaceContact( b, p, pos, p->getNormal(), dist );
      }
   }

   // Test of the lower-right-front corner
   if( xrange*nrel[0] - yrange*nrel[1] - zrange*nrel[2] < minlength )
   {
      pos = bpos + R*Vec3( xrange, -yrange, -zrange );
      k = trans(pos) * p->getNormal();
      dist = k - p->getDisplacement();
      if( dist < contactThreshold )
      {
         pe_LOG_DEBUG_SECTION( log ) {
            log << "      Contact created between box " << b->getID()
                << " and plane " << p->getID() << " (dist=" << dist << ")";
         }

         contacts.addVertexFaceContact( b, p, pos, p->getNormal(), dist );
      }
   }

   // Test of the lower-right-back corner
   if( xrange*nrel[0] + yrange*nrel[1] - zrange*nrel[2] < minlength )
   {
      pos = bpos + R*Vec3( xrange, yrange, -zrange );
      k = trans(pos) * p->getNormal();
      dist = k - p->getDisplacement();
      if( dist < contactThreshold )
      {
         pe_LOG_DEBUG_SECTION( log ) {
            log << "      Contact created between box " << b->getID()
                << " and plane " << p->getID() << " (dist=" << dist << ")";
         }

         contacts.addVertexFaceContact( b, p, pos, p->getNormal(), dist );
      }
   }

   // Test of the lower-left-back corner
   if( -xrange*nrel[0] + yrange*nrel[1] - zrange*nrel[2] < minlength )
   {
      pos = bpos + R*Vec3( -xrange, yrange, -zrange );
      k = trans(pos) * p->getNormal();
      dist = k - p->getDisplacement();
      if( dist < contactThreshold )
      {
         pe_LOG_DEBUG_SECTION( log ) {
            log << "      Contact created between box " << b->getID()
                << " and plane " << p->getID() << " (dist=" << dist << ")";
         }

         contacts.addVertexFaceContact( b, p, pos, p->getNormal(), dist );
      }
   }

   // Test of the upper-left-front corner
   if( -xrange*nrel[0] - yrange*nrel[1] + zrange*nrel[2]  < minlength )
   {
      pos = bpos + R*Vec3( -xrange, -yrange, zrange );
      k = trans(pos) * p->getNormal();
      dist = k - p->getDisplacement();
      if( dist < contactThreshold )
      {
         pe_LOG_DEBUG_SECTION( log ) {
            log << "      Contact created between box " << b->getID()
                << " and plane " << p->getID() << " (dist=" << dist << ")";
         }

         contacts.addVertexFaceContact( b, p, pos, p->getNormal(), dist );
      }
   }

   // Test of the upper-right-front corner
   if( xrange*nrel[0] - yrange*nrel[1] + zrange*nrel[2] < minlength )
   {
      pos = bpos + R*Vec3( xrange, -yrange, zrange );
      k = trans(pos) * p->getNormal();
      dist = k - p->getDisplacement();
      if( dist < contactThreshold )
      {
         pe_LOG_DEBUG_SECTION( log ) {
            log << "      Contact created between box " << b->getID()
                << " and plane " << p->getID() << " (dist=" << dist << ")";
         }

         contacts.addVertexFaceContact( b, p, pos, p->getNormal(), dist );
      }
   }

   // Test of the upper-right-back corner
   if( xrange*nrel[0] + yrange*nrel[1] + zrange*nrel[2] < minlength )
   {
      pos = bpos + R*Vec3( xrange, yrange, zrange );
      k = trans(pos) * p->getNormal();
      dist = k - p->getDisplacement();
      if( dist < contactThreshold )
      {
         pe_LOG_DEBUG_SECTION( log ) {
            log << "      Contact created between box " << b->getID()
                << " and plane " << p->getID() << " (dist=" << dist << ")";
         }

         contacts.addVertexFaceContact( b, p, pos, p->getNormal(), dist );
      }
   }

   // Test of the upper-left-back corner
   if( -xrange*nrel[0] + yrange*nrel[1] + zrange*nrel[2] < minlength )
   {
      pos = bpos + R*Vec3( -xrange, yrange, zrange );
      k = trans(pos) * p->getNormal();
      dist = k - p->getDisplacement();
      if( dist < contactThreshold )
      {
         pe_LOG_DEBUG_SECTION( log ) {
            log << "      Contact created between box " << b->getID()
                << " and plane " << p->getID() << " (dist=" << dist << ")";
         }

         contacts.addVertexFaceContact( b, p, pos, p->getNormal(), dist );
      }
   }
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Contact generation between a Box and a Triangle Mesh.
 * \ingroup contact_generation
 *
 * \param b The colliding box.
 * \param m The colliding triangle mesh.
 * \param contacts Contact container for the generated contacts.
 * \return void
 *
 * With a DistanceMap on the mesh the contacts come from collideTMeshWithDistanceMap() (surface
 * samples of the box against the signed distance field; valid for non-convex meshes), otherwise
 * from the hybrid GJK/EPA on the support mappings (one contact, the mesh treated as convex).
 */
template< typename CC >  // Type of the contact container
void MaxContacts::collideBoxTMesh( BoxID b, TriangleMeshID m, CC& contacts )
{
   // A mesh with a DistanceMap is handled on the DistanceMap alone: the mesh may be non-convex,
   // for which the GJK/EPA path below (convex support mapping) would report wrong contacts.
   if( m->hasDistanceMap() ) {
      collideTMeshWithDistanceMap( b, m, contacts );
      return;
   }

   Vec3 normal;
   Vec3 contactPoint;
   real penetrationDepth;

   if(gjkEPAcollideHybrid< BoxID, TriangleMeshID >(b, m, normal, contactPoint, penetrationDepth)) {
      //bodys possibly overlap
      //normal points form object2 (m) to object1 (b)
      contacts.addVertexFaceContact( b, m, contactPoint, normal, penetrationDepth );
      pe_LOG_DEBUG_SECTION( log ) {
         log << "      Contact created between box " << b->getID()
            << " and triangle mesh " << m->getID() << " (dist=" << penetrationDepth << ")";
      }
   }
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Contact generation between a Box and a Union.
 * \ingroup contact_generation
 *
 * \param b The colliding box.
 * \param u The colliding union.
 * \param contacts Contact container for the generated contacts.
 * \return void
 *
 * The collision between a box and a union is treated as collisions between the box and all
 * the subbodies of the union.
 */
template< typename CC >  // Type of the contact container
inline void MaxContacts::collideBoxUnion( BoxID b, UnionID u, CC& contacts )
{
   for( Union::Iterator it=u->begin(); it!=u->end(); ++it ) {
      collide( b, *it, contacts );
   }
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Contact generation between two colliding Capsule primitives.
 * \ingroup contact_generation
 *
 * \param c1 The first colliding capsule.
 * \param c2 The second colliding capsule.
 * \param contacts Contact container for the generated contacts.
 * \return void
 *
 * In case of two colliding capsules one or two contact points may be generated. In order to
 * estimate if the two capsules are colliding, the closest points on both centerlines are
 * calculated (see pe::getClosestLineSegmentPoints). If the distance of these two points is
 * smaller than the sum of their radii, the two capsules are colliding. In case they are
 * lying parallel to each other and touch each other along their cylindrical part, two contact
 * points are generated. In all other cases, a single contact point between the calculated
 * closest points is generated.
 */
template< typename CC >  // Type of the contact container
void MaxContacts::collideCapsuleCapsule( CapsuleID c1, CapsuleID c2, CC& contacts )
{
   // Force a defined order of collision detection across processes
   if( c2->getSystemID() < c1->getSystemID() )
      std::swap( c1, c2 );

   const Rot3& R1( c1->getRotation() );
   const Rot3& R2( c2->getRotation() );

   // Calculating the "up" direction for both capsules that points from
   // the center of mass to the center of the upper cap of each capsule
   const Vec3 c1_up_dir( R1[0], R1[3], R1[6] );
   const Vec3 c2_up_dir( R2[0], R2[3], R2[6] );

   // Calculating the displacement of the center of the upper cap-spheres in world space coordinates
   const Vec3 c1_up( real(0.5) * c1->getLength() * c1_up_dir );
   const Vec3 c2_up( real(0.5) * c2->getLength() * c2_up_dir );

   // calculate the closest points of the two center lines
   Vec3 cp1, cp2;
   getClosestLineSegmentPoints( c1->getPosition()+c1_up, c1->getPosition()-c1_up,
                                c2->getPosition()+c2_up, c2->getPosition()-c2_up, cp1, cp2);

   Vec3 normal( cp1 - cp2 );
   const real dist( normal.length() - c1->getRadius() - c2->getRadius() );

   if( dist < contactThreshold )
   {
      normal.normalize();

      // Calculating the relative x-position of the second capsule in the frame of the first capsule
      const real c2x( trans(c1_up_dir) * ( c2->getPosition() - c1->getPosition() ) );

      // Creating two contact points if the capsules are parallel to each other
      if( ( std::fabs( trans(c1_up_dir) * c2_up_dir ) - real(1) ) > -parallelThreshold &&
          c2x > -c1->getLength() && c2x < c1->getLength() )
      {
         const real k( c1->getRadius() + real(0.5) * dist );
         const real hl1( real(0.5) * c1->getLength() );
         const real hl2( real(0.5) * c2->getLength() );

         pe_LOG_DEBUG_SECTION( log ) {
            log << "      First contact created between capsule " << c1->getID()
                << " and capsule " << c2->getID() << " (dist=" << dist << ")";
         }

         // Creating the "upper" contact point in world coordinates
         if( hl1 < c2x + hl2 ) {
            contacts.addVertexFaceContact( c1, c2,
                                           c1->getPosition() + c1_up - k*normal,
                                           normal, dist );
         }
         else {
            contacts.addVertexFaceContact( c1, c2,
                                           c2->getPosition() + hl2 * c1_up_dir + k*normal,
                                           normal, dist );
         }

         pe_LOG_DEBUG_SECTION( log ) {
            log << "      Second contact created between capsule " << c1->getID()
                << " and capsule " << c2->getID() << " (dist=" << dist << ")";
         }

         // Creating the "lower" contact point in world coordinates
         if( -hl1 > c2x - hl2 ) {
            contacts.addVertexFaceContact( c1, c2,
                                           c1->getPosition() - c1_up - k*normal,
                                           normal, dist );
         }
         else {
            contacts.addVertexFaceContact( c1, c2,
                                           c2->getPosition() - hl2 * c1_up_dir + k*normal,
                                           normal, dist );
         }
      }

      // Creating a single contact point
      else
      {
         const real k( c2->getRadius() + real(0.5) * dist );
         const Vec3 gPos( cp2 + normal * k );

         pe_LOG_DEBUG_SECTION( log ) {
            log << "      Single contact created between capsule " << c1->getID()
                << " and capsule " << c2->getID() << " (dist=" << dist << ")";
         }

         contacts.addVertexFaceContact( c1, c2, gPos, normal, dist );
      }
   }
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Contact generation between a Capsule and a Cylinder.
 * \ingroup contact_generation
 *
 * \param ca The colliding capsule.
 * \param cy The colliding cylinder.
 * \param contacts Contact container for the generated contacts.
 * \return void
 *
 * GJK/EPA gives the deepest point and the normal; addFeatureManifold() then turns it into two
 * contacts where the capsule touches along a line: lying on a cylinder cap (the capsule line
 * clipped to the cap) or parallel to a lying cylinder (the overlap of the two lines).
 */
template< typename CC >  // Type of the contact container
void MaxContacts::collideCapsuleCylinder( CapsuleID ca, CylinderID cy, CC& contacts )
{
   Vec3 normal;
   Vec3 contactPoint;
   real penetrationDepth;

   if(gjkEPAcollideHybrid< CapsuleID, CylinderID >(ca, cy, normal, contactPoint, penetrationDepth)) {
      //normal points form object2 (cy) to object1 (ca)
      addFeatureManifold( ca, cy, normal, contactPoint, penetrationDepth, contacts );
   }
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Contact generation between a Capsule and a Plane.
 * \ingroup contact_generation
 *
 * \param c The colliding capsule.
 * \param p The colliding plane.
 * \param contacts Contact container for the generated contacts.
 * \return void
 *
 * The collision between a capsule and a plane is handled as two collisions between the two
 * cap spheres and the plane: the contact points are calculated with a projection of the
 * global positions of the spheres' center of mass on the plane's normal. If the length of
 * the projection is smaller than the radius of the cap sphere, a contact point is generated,
 * which results in a maximum of two contact points.
 */
template< typename CC >  // Type of the contact container
void MaxContacts::collideCapsulePlane( CapsuleID c, PlaneID p, CC& contacts )
{
   const Rot3& R( c->getRotation() );

   // Computing the location of the sphere caps of the capsule
   const Vec3 c_up ( real(0.5) * c->getLength() * Vec3( R[0], R[3], R[6] ) );
   const Vec3 posUp( c->getPosition() + c_up );
   const Vec3 posDn( c->getPosition() - c_up );

   // Computing the distance between the sphere caps and the plane
   const real distUp( trans(posUp) * p->getNormal() - p->getDisplacement() - c->getRadius() );
   const real distDn( trans(posDn) * p->getNormal() - p->getDisplacement() - c->getRadius() );

   // Collision of the upper sphere with the plane
   if( distUp < contactThreshold )
   {
      pe_LOG_DEBUG_SECTION( log ) {
         log << "      Contact created between capsule " << c->getID()
             << " and plane " << p->getID() << " (dist=" << distUp << ")";
      }

      contacts.addVertexFaceContact( c, p, posUp - c->getRadius()*p->getNormal(),
                                     p->getNormal(), distUp );
   }

   // Collision of the lower sphere with the plane
   if( distDn < contactThreshold )
   {
      pe_LOG_DEBUG_SECTION( log ) {
         log << "      Contact created between capsule " << c->getID()
             << " and plane " << p->getID() << " (dist=" << distDn << ")";
      }

      contacts.addVertexFaceContact( c, p, posDn - c->getRadius()*p->getNormal(),
                                     p->getNormal(), distDn );
   }
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Contact generation between a Capsule and a Triangle Mesh.
 * \ingroup contact_generation
 *
 * \param c The colliding capsule.
 * \param m The colliding triangle mesh.
 * \param contacts Contact container for the generated contacts.
 * \return void
 *
 * With a DistanceMap on the mesh the contacts come from collideTMeshWithDistanceMap() (surface
 * samples of the capsule against the signed distance field; valid for non-convex meshes), otherwise
 * from the hybrid GJK/EPA on the support mappings (one contact, the mesh treated as convex).
 */
template< typename CC >  // Type of the contact container
void MaxContacts::collideCapsuleTMesh( CapsuleID c, TriangleMeshID m, CC& contacts )
{
   // A mesh with a DistanceMap is handled on the DistanceMap alone: the mesh may be non-convex,
   // for which the GJK/EPA path below (convex support mapping) would report wrong contacts.
   if( m->hasDistanceMap() ) {
      collideTMeshWithDistanceMap( c, m, contacts );
      return;
   }

   Vec3 normal;
   Vec3 contactPoint;
   real penetrationDepth;
   if(gjkEPAcollideHybrid< CapsuleID, TriangleMeshID >(c, m, normal, contactPoint, penetrationDepth)) {
   //if(gjkEPAcollide< CapsuleID >(c, m, normal, contactPoint, penetrationDepth)) {
      //bodys possibly overlap
      //normal points form object2 (m) to object1 (c)
      contacts.addVertexFaceContact( c, m, contactPoint, normal, penetrationDepth );
      pe_LOG_DEBUG_SECTION( log ) {
         log << "      Contact created between capsule " << c->getID()
            << " and triangle mesh " << m->getID() << " (dist=" << penetrationDepth << ")";
      }
   }
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Contact generation between a Capsule and a Union.
 * \ingroup contact_generation
 *
 * \param c The colliding capsule.
 * \param u The colliding union.
 * \param contacts Contact container for the generated contacts.
 * \return void
 *
 * The collision between a capsule and a union is treated as collisions between the
 * capsule and all the subbodies of the union.
 */
template< typename CC >  // Type of the contact container
inline void MaxContacts::collideCapsuleUnion( CapsuleID c, UnionID u, CC& contacts )
{
   for( Union::Iterator it=u->begin(); it!=u->end(); ++it ) {
      collide( *it, c, contacts );
   }
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Contact generation between two colliding Cylinder primitives.
 * \ingroup contact_generation
 *
 * \param c1 The first colliding cylinder.
 * \param c2 The second colliding cylinder.
 * \param contacts Contact container for the generated contacts.
 * \return void
 *
 * GJK/EPA gives the deepest point and the normal; addFeatureManifold() then turns it into a
 * multi-point manifold where the cylinders touch along a line or over an area: coaxial caps
 * (one cap clipped to the other, up to four points), parallel lying cylinders (the overlap of
 * the two contact lines), a cap resting on a lying cylinder (the wall line clipped to the cap).
 * Crossed cylinders and rim contacts keep the single contact.
 */
template< typename CC >  // Type of the contact container
void MaxContacts::collideCylinderCylinder( CylinderID c1, CylinderID c2, CC& contacts )
{
   Vec3 normal;
   Vec3 contactPoint;
   real penetrationDepth;

   if(gjkEPAcollideHybrid< CylinderID, CylinderID >(c1, c2, normal, contactPoint, penetrationDepth)) {
      //normal points form object2 (c2) to object1 (c1)
      addFeatureManifold( c1, c2, normal, contactPoint, penetrationDepth, contacts );
   }
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Contact generation between a Cylinder and a Plane.
 * \ingroup contact_generation
 *
 * \param c The colliding cylinder.
 * \param p The colliding plane.
 * \param contacts Contact container for the generated contacts.
 * \return void
 *
 * The cylinder surface closest to a plane is always on one of the two rims (the circular edges
 * of the end caps). Per rim four candidate points are tested: the rim point deepest along the
 * plane's inverse normal \f$ -n \f$, the opposite rim point and the two rim points in between.
 * Every candidate whose signed distance to the plane is below pe::contactThreshold becomes a
 * contact. This yields
 *  - one contact for a cylinder standing on its rim (tilted),
 *  - two contacts, the end points of the contact line, for a cylinder lying on its side,
 *  - four contacts, a square support like the corners of collideBoxPlane(), for a cylinder
 *    standing flat on an end cap.
 * When the axis is parallel to \f$ n \f$ the deepest rim direction is undefined; the body
 * frame y axis is used instead, which only rotates the square of support points.
 *
 * The normal is the plane normal (pointing from the plane towards the cylinder) and the
 * contact points are placed on the plane's surface, the convention of collideSpherePlane()
 * and collideEllipsoidPlane() for a body against a flat one.
 */
template< typename CC >  // Type of the contact container
void MaxContacts::collideCylinderPlane( CylinderID c, PlaneID p, CC& contacts )
{
   const Vec3& n( p->getNormal() );
   const Rot3& R( c->getRotation() );
   const Vec3  axis( R[0], R[3], R[6] );     // body frame x axis in world coordinates
   const real  r( c->getRadius() );
   const Vec3  halfAxis( real(0.5) * c->getLength() * axis );

   // Rim direction of steepest descent: -n projected onto the cap plane. For an axis (nearly)
   // parallel to n every rim point is equally deep; the body y axis then fixes the square.
   Vec3 u( -( n - ( trans( n ) * axis ) * axis ) );
   const real ulen( u.length() );
   if( ulen > real(1e-12) )
      u /= ulen;
   else
      u = Vec3( R[1], R[4], R[7] );
   const Vec3 v( axis % u );                 // completes the rim frame, |v| = 1

   const Vec3 rimOffsets[4] = { r * u, -r * u, r * v, -r * v };

   for( int cap = 0; cap < 2; ++cap ) {
      const Vec3 capCenter( c->getPosition() + ( cap == 0 ? -halfAxis : halfAxis ) );
      for( const Vec3& offset : rimOffsets ) {
         const Vec3 point( capCenter + offset );
         const real dist( trans( n ) * point - p->getDisplacement() );
         if( dist < contactThreshold ) {
            pe_LOG_DEBUG_SECTION( log ) {
               log << "      Contact created between cylinder " << c->getID()
                   << " and plane " << p->getID() << " (dist=" << dist << ")";
            }

            contacts.addVertexFaceContact( c, p, point - dist * n, n, dist );
         }
      }
   }
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Contact generation between a Cylinder and a Triangle Mesh.
 * \ingroup contact_generation
 *
 * \param c The colliding cylinder.
 * \param m The colliding triangle mesh.
 * \param contacts Contact container for the generated contacts.
 * \return void
 *
 * With a DistanceMap on the mesh the contacts come from collideTMeshWithDistanceMap() (surface
 * samples of the cylinder against the signed distance field; valid for non-convex meshes), otherwise
 * from the hybrid GJK/EPA on the support mappings (one contact, the mesh treated as convex).
 */
template< typename CC >  // Type of the contact container
void MaxContacts::collideCylinderTMesh( CylinderID c, TriangleMeshID m, CC& contacts )
{
   // A mesh with a DistanceMap is handled on the DistanceMap alone: the mesh may be non-convex,
   // for which the GJK/EPA path below (convex support mapping) would report wrong contacts.
   if( m->hasDistanceMap() ) {
      collideTMeshWithDistanceMap( c, m, contacts );
      return;
   }

   Vec3 normal;
   Vec3 contactPoint;
   real penetrationDepth;

   if(gjkEPAcollideHybrid< CylinderID >(c, m, normal, contactPoint, penetrationDepth)) {
      //bodys possibly overlap
      //normal points form object2 (m) to object1 (c)
      contacts.addVertexFaceContact( c, m, contactPoint, normal, penetrationDepth );
      pe_LOG_DEBUG_SECTION( log ) {
         log << "      Contact created between cylinder " << c->getID()
            << " and triangle mesh " << m->getID() << " (dist=" << penetrationDepth << ")";
      }
   }
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Contact generation between a Cylinder and a Union.
 * \ingroup contact_generation
 *
 * \param c The colliding cylinder.
 * \param u The colliding union.
 * \param contacts Contact container for the generated contacts.
 * \return void
 *
 * The collision between a cylinder and a union is treated as collisions between the
 * cylinder and all the subbodies of the union.
 */
template< typename CC >  // Type of the contact container
inline void MaxContacts::collideCylinderUnion( CylinderID c, UnionID u, CC& contacts )
{
   for( Union::Iterator it=u->begin(); it!=u->end(); ++it ) {
      collide( *it, c, contacts );
   }
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Contact generation between a Plane and a Triangle Mesh.
 * \ingroup contact_generation
 *
 * \param p The colliding plane.
 * \param m The colliding triangle mesh.
 * \param contacts Contact container for the generated contacts.
 * \return void
 *
 * TODO
 */
template< typename CC >  // Type of the contact container
void MaxContacts::collidePlaneTMesh( PlaneID p, TriangleMeshID m, CC& contacts )
{

#if FALSE
   static timing::WcTimer gesamt;
   static timing::WcTimer total;
   static timing::WcTimer dreieck;
   static timing::WcTimer viereck;
   static timing::WcTimer hinzufuegen;
   static timing::WcTimer sucher;
   static timing::WcTimer sucher2;
   static timing::WcTimer sucher3;
   static timing::WcTimer part1;
   static timing::WcTimer part2;
#endif
   static size_t counter = 0;
   static size_t maxQue = 0;
   static size_t maxRes = 0;

   // NEW: Priority-based collision detection
   // Try DistanceMap-based collision detection first (if available)
   if (m->hasDistanceMap()) {
      if (collidePlaneTMeshWithDistanceMap(p, m, contacts)) {
         return; // DistanceMap collision successful
      }
   }


   pe_LOG_DEBUG_SECTION( log ) {
      log << "If we get here it is a mistake\n";
   }

   // Existing support-based fallback for non-convex or non-DistanceMap meshes
   size_t supportIdx = 0;
   Vec3 support = m->supportContactThreshold(-p->getNormal(),0, &supportIdx);

   real penetraionDepth = p->getDepth(support) - contactThreshold; //the support point is contactThreshold further than it actually is
/*
   std::cerr <<std::endl << "////////////////\npenetraionDepth=" <<  penetraionDepth <<std::endl;
   std::cerr << "support=" << support  <<std::endl;
*/
   if(penetraionDepth <= -contactThreshold) {
      //negative penetraionDepth means we are in normal direction off the plane
      //<= -contactThreshold means that meshe is close to the plane are considered to be in contact
      //do not overlap
      return;
   }

   const bool sympel = false;
   if(sympel) {
      //calac closest point on plane to point(support)
      //Buch 127
      Vec3 pointOnPlane = support - penetraionDepth * p->getNormal();

      Vec3 contactPoint = 0.5*(support + pointOnPlane);

      //normal points form object2 (plain) to object1 (mesh)
      //penetration penetraionDepth was positive
      contacts.addVertexFaceContact( m, p, contactPoint, p->getNormal(), -penetraionDepth );
      pe_LOG_DEBUG_SECTION( log ) {
         log << "      Contact created between plane " << p->getID()
             << " and triangle mesh " << m->getID() << " (dist=" << -penetraionDepth << ")";
      }
      return;
   }

   //gesamt.start();
   //sucher2.start();
   real area = 0.0; //total area of all parts of the penetration

   typedef std::pair< real, Vec3> Schwerpunkt; //first area of the face, second the COM of the face

#define VECTORS
//#define MAP_SET

#ifdef MAP_SET
   typedef std::map< size_t, Schwerpunkt> FaceList;

   FaceList faceList;
   std::set< size_t > facesToProcess;

   size_t currentFace = m->vertexEdge_[supportIdx] / 3;
   facesToProcess.insert(currentFace);

   //add the three neighbouring faces if they are not processed or already in the set
   size_t neigbourFace= m->edgeEdge_[(currentFace*3 +0)] / 3;
   facesToProcess.insert(neigbourFace);

   neigbourFace= m->edgeEdge_[(currentFace*3 +1)] / 3;
   facesToProcess.insert(neigbourFace);

   neigbourFace= m->edgeEdge_[(currentFace*3 +2)] / 3;
   facesToProcess.insert(neigbourFace);
#endif

#ifdef VECTORS
   std::vector< size_t > facesToProcess;
   facesToProcess.reserve(10); //maximum encountered was 8
   std::vector< char > workItems(m->faceIndices_.size(), 0);

   typedef std::vector< Schwerpunkt >FaceList;
   FaceList faceList;
   faceList.reserve(20); //maximum encountered was 14


   size_t currentFace = m->vertexEdge_[supportIdx] / 3;
   facesToProcess.push_back(currentFace);
   workItems[currentFace] = 1;

   //add the three neighbouring faces if they are not processed or already in the set
   size_t neigbourFace= m->edgeEdge_[(currentFace*3 +0)] / 3;
   facesToProcess.push_back(neigbourFace);
   workItems[neigbourFace] = 1;

   neigbourFace= m->edgeEdge_[(currentFace*3 +1)] / 3;
   facesToProcess.push_back(neigbourFace);
   workItems[neigbourFace] = 1;

   neigbourFace= m->edgeEdge_[(currentFace*3 +2)] / 3;
   facesToProcess.push_back(neigbourFace);
   workItems[neigbourFace] = 1;
#endif

//   sucher2.end();

   while(!facesToProcess.empty()) {
      if(facesToProcess.size() > maxQue) {
         maxQue = facesToProcess.size();
      }
//      sucher3.start();
#ifdef MAP_SET
      std::set< size_t >::const_iterator citer = facesToProcess.begin();
      currentFace = *citer;
      facesToProcess.erase(citer);
#endif
#ifdef VECTORS
      currentFace = facesToProcess.back();
      facesToProcess.pop_back();
#endif
//      sucher3.end();

      //sucher.start(); TODO
//      part1.start();
      const Vec3 A = m->pointFromBFtoWF(m->verticesOriginal_[m->faceIndices_[currentFace][0]]);
      const Vec3 B = m->pointFromBFtoWF(m->verticesOriginal_[m->faceIndices_[currentFace][1]]);
      const Vec3 C = m->pointFromBFtoWF(m->verticesOriginal_[m->faceIndices_[currentFace][2]]);

      //Positive if penetrating
      //+contactThreshold so close point are conidered to be below the plane surface
      const real depthA = p->getDepth(A) + contactThreshold; //Positive if penetrating
      const real depthB = p->getDepth(B) + contactThreshold;
      const real depthC = p->getDepth(C) + contactThreshold;

      unsigned char bitFieldCBA = 0; // Bits are ordert ?????CBA, 1 means point is below plane

      bitFieldCBA |= (depthA > 0.0)<<0;
      bitFieldCBA |= (depthB > 0.0)<<1;
      bitFieldCBA |= (depthC > 0.0)<<2;

/*
      std::cerr << "currentFace="<<currentFace << std::endl;
      std::cerr << "depthA="<<depthA  << " A="<< A<< std::endl;
      std::cerr << "depthB="<<depthB  << " B="<< B<< std::endl;
      std::cerr << "depthC="<<depthC  << " C="<< C<< std::endl;
      std::cerr << "bitFieldCBA="<< (unsigned int)bitFieldCBA << std::endl;
*/
      real currentArea = 0;
      Vec3 currentCOM;
      unsigned char whatToDoNext = 0;

      //variables for the on point penetrats case
      const Vec3* pentrater = NULL;
      const real* pentratorDepth = NULL;

      //variables for the two points penetrate case
      const Vec3* outsieder = NULL;
      const real* outsiederDepth = NULL;

      //Variables for both cases
      const Vec3* next = NULL;
      const real* nextDepth = NULL;
      const Vec3* last = NULL;
      const real* lastDepth = NULL;

//      part1.end();

//      part2.start();
      switch(bitFieldCBA) {
      case 7:{ //the howl face is penetrating
         whatToDoNext=0;
         break;
      }

      case 0: { //the howl face is NOT penetrating at all
//         part2.end();
         //sucher.end(); TODO
         continue; //do not add the triangles hanging on this on
      }

      case 1:{ //only point A is penetrating
         pentrater = &A;
         pentratorDepth = &depthA;
         next = &B;
         nextDepth = &depthB;
         last = &C;
         lastDepth = &depthC;

         whatToDoNext = 1;
         break;
      }

      case 2: {//only point B is penetrating
         pentrater = &B;
         pentratorDepth = &depthB;
         next = &C;
         nextDepth = &depthC;
         last = &A;
         lastDepth = &depthA;

         whatToDoNext = 1;
         break;
      }

      case 4: {//only point C is penetrating
         pentrater = &C;
         pentratorDepth = &depthC;
         next = &A;
         nextDepth = &depthA;
         last = &B;
         lastDepth = &depthB;

         whatToDoNext = 1;
         break;
      }

      case 3: { //A+B penetrate
         outsieder = &C;
         outsiederDepth = &depthC;
         next = &A;
         nextDepth = &depthA;
         last = &B;
         lastDepth = &depthB;

         whatToDoNext = 2;
         break;
      }

      case 6: { //B+C penetrate
         outsieder = &A;
         outsiederDepth = &depthA;
         next = &B;
         nextDepth = &depthB;
         last = &C;
         lastDepth = &depthC;

         whatToDoNext = 2;
         break;
      }

      case 5: { //C+A penetrate
         outsieder = &B;
         outsiederDepth = &depthB;
         next = &C;
         nextDepth = &depthC;
         last = &A;
         lastDepth = &depthA;

         whatToDoNext = 2;
         break;
      }

      default:
         //never happens
         break;
      }
//      part2.end();
      //sucher.end(); TODO

      static const real oneThird = 1.0/3.0;
      switch(whatToDoNext) {
      case 0: {//the howl face is penetrating
//         total.start();
         currentArea = ((B-A) % (C-A)).length(); //*0.5
         currentCOM = (A+B+C);// *1/3 at the end
//         total.end();
         break;
      }

      case 1: {//calculate area and all if only one point penetrates
         //Die durchdringunstiefen ist im gleichen verhaeltnis wie die Strecken
         //- bevore nextDepth because it is negativ

//         dreieck.start();
         real penetration1 = (*pentratorDepth) - (*nextDepth);
         Vec3 pointOnAB = -(*nextDepth)/penetration1 * (*pentrater) + (*pentratorDepth)/penetration1 * (*next);
         real penetration2 = (*pentratorDepth) - (*lastDepth);
         Vec3 pointOnAC = -(*lastDepth)/penetration2 * (*pentrater) + (*pentratorDepth)/penetration2 * (*last);

         //std::cerr << "pointOnAB="<<pointOnAB << std::endl;
         //std::cerr << "pointOnAC="<<pointOnAC << std::endl;

         currentArea = ((pointOnAB-(*pentrater)) % (pointOnAC-(*pentrater))).length(); //*0.5
         //http://de.wikipedia.org/wiki/Geometrischer_Schwerpunkt#Dreieck
         currentCOM = ((*pentrater)+pointOnAB+pointOnAC);// *1/3 at the end
//         dreieck.end();
         break;
      }

      case 2: { //calculate are and all if two points penetrate
//         viereck.start();
         real penetration1 = -(*outsiederDepth) + (*nextDepth);
         Vec3 extraPoint1 = (*nextDepth)/penetration1 * (*outsieder) - (*outsiederDepth)/penetration1 * (*next);
         real penetration2 = -(*outsiederDepth) + (*lastDepth);
         Vec3 extraPoint2 = (*lastDepth)/penetration2 * (*outsieder) - (*outsiederDepth)/penetration2 * (*last);

         const Vec3& a = extraPoint1;
         const Vec3& b = (*next);
         const Vec3& c = (*last);
         const Vec3& d = extraPoint2;

         currentArea = (((b - a) % (c - a)).length() + ((c - a) % (d - a)).length()); //*0.5

         //http://de.wikipedia.org/wiki/Viereck#Schwerpunkt
         Vec3 comABC = (a + b + c)*oneThird;
         Vec3 comACD = (a + c + d)*oneThird;
         Vec3 comABD = (a + b + d)*oneThird;
         Vec3 comBCD = (b + c + d)*oneThird;

         //closes points of two lines
         //Buch 146
         Vec3  d1  = comACD - comABC;
         Vec3T d1T = trans(d1);
         Vec3  d2  = comBCD - comABD;
         Vec3T d2T = trans(d2);
         Vec3  r   = comABC - comABD;

         //s = (bf - ce)/ddx ; a=d1*d1, b=d1*d2; f=d2*r; c=d1*r; e=d2*d2; dd=(ae-b*b)
         real dd = (d1T*d1 * d2T*d2 - d1T*d2 * d1T*d2);
         //        (   a   *    e   -    b   *    b  )
         real s = (d1T*d2 * d2T*r - d1T*r * d2T*d2) / dd;
         //       (   b   *    f  -    c  *    e  ) / dd;

         if(dd==0.0) { //quad is very thin so lines become parallel
            s = 0.5;
         }

         currentCOM = (comABC + s* d1)*3.0;// *1/3 at the end

//         viereck.end();
         break;
      }
      default:
         //never happens
         break;
      }

      //std::cerr << "currentArea=" << currentArea << std::endl;
      //std::cerr << "currentCOM=" << currentCOM << std::endl;
//      hinzufuegen.start();
#ifdef MAP_SET
      faceList[currentFace] = std::make_pair(currentArea, currentCOM);
      area += currentArea;

      //add the three neighbouring faces if they are not processed or already in the set
      neigbourFace= m->edgeEdge_[(currentFace*3 +0)] / 3;
      if(faceList.find(neigbourFace) == faceList.end()) {
         facesToProcess.insert(neigbourFace);
      }

      neigbourFace= m->edgeEdge_[(currentFace*3 +1)] / 3;
      if(faceList.find(neigbourFace) == faceList.end()) {
         facesToProcess.insert(neigbourFace);
      }

      neigbourFace= m->edgeEdge_[(currentFace*3 +2)] / 3;
      if(faceList.find(neigbourFace) == faceList.end()) {
         facesToProcess.insert(neigbourFace);
      }
#endif
#ifdef VECTORS
      faceList.push_back(std::make_pair(currentArea, currentCOM));
      area += currentArea;

      //add the three neighbouring faces if they are not processed or already in the set
      neigbourFace= m->edgeEdge_[(currentFace*3 +0)] / 3;
      if(workItems[neigbourFace] == 0) {
         facesToProcess.push_back(neigbourFace);
         workItems[neigbourFace] = 1;
      }

      neigbourFace= m->edgeEdge_[(currentFace*3 +1)] / 3;
      if(workItems[neigbourFace] == 0) {
         facesToProcess.push_back(neigbourFace);
         workItems[neigbourFace] = 1;
      }

      neigbourFace= m->edgeEdge_[(currentFace*3 +2)] / 3;
      if(workItems[neigbourFace] == 0) {
         facesToProcess.push_back(neigbourFace);
         workItems[neigbourFace] = 1;
      }
#endif
//      hinzufuegen.end();
      /*
      std::cerr << "facesToProcess:"<<std::endl;
      for (std::set<size_t>::const_iterator it=facesToProcess.begin(); it!=facesToProcess.end(); ++it) {
          std::cerr << ' ' << *it;
      }

      std::cerr << "\nfaceList:"<<std::endl;
      for (FaceList::const_iterator it=faceList.begin(); it!=faceList.end(); ++it) {
          std::cerr << " [" << it->first << "]=(" << it->second.first << ", " << it->second.second << ")" <<std::endl;
      }
      */
   }

   if(area == 0.0) {
      //no intersectoin volumn found, how ever this happened?!
      //std::cerr << "done no volumn found" << std::endl;
      return;
   }

   //calculte weighted COM
   Vec3 contactPoint(0.0, 0.0, 0.0);
#ifdef MAP_SET
   for (FaceList::const_iterator it=faceList.begin(); it!=faceList.end(); ++it) {
       contactPoint += it->second.first * it->second.second ;
   }
#endif
#ifdef VECTORS
   for (FaceList::const_iterator it=faceList.begin(); it!=faceList.end(); ++it) {
       contactPoint += it->first * it->second ;
   }
#endif
   contactPoint /= (3*area); //instead of /3 in every iteration

   if(faceList.size() > maxRes) {
      maxRes = faceList.size();
   }

   //std::cerr<< "done COM="<< contactPoint<< std::endl;


   //normal points form object2 (plain) to object1 (mesh)
   //penetration penetraionDepth was positive
   contacts.addVertexFaceContact( m, p, contactPoint, p->getNormal(), -penetraionDepth );
   pe_LOG_DEBUG_SECTION( log ) {
      log << "      Contact created between plane " << p->getID()
          << " and triangle mesh " << m->getID() << " (dist=" << -penetraionDepth << ")";
   }
//   gesamt.end();

#if FALSE
   if(counter % 1000 == 0) {
      std::cerr << counter << std::endl;
      real totalTime = total.total() + dreieck.total() + viereck.total() + hinzufuegen.total() + part1.total() + part2.total()
               + sucher2.total() + sucher3.total();

      std::cerr << gesamt.getCounter()<<  "\tgesamt: \t" << gesamt.average() << "\tmin:" <<gesamt.min() << "\tmax:" << gesamt.max()
               << "\ttotal:" << gesamt.total() << " totalTime:" << totalTime<< std::endl;
      std::cerr << total.getCounter()<<   "\ttotal:  \t" << total.average() << "\tmin:" <<total.min() << "\tmax:" << total.max()
               << "\t" << total.total()/totalTime*100.0 << "%"<< std::endl;
      std::cerr << dreieck.getCounter()<< "\tdreieck:\t" << dreieck.average() << "\tmin:" <<dreieck.min() << "\tmax:" << dreieck.max()
               << "\t" << dreieck.total()/totalTime*100.0 << "%"<< std::endl;
      std::cerr << viereck.getCounter()<< "\tviereck:\t" << viereck.average() << "\tmin:" <<viereck.min() << "\tmax:" << viereck.max()
               << "\t" << viereck.total()/totalTime*100.0 << "%"<<  std::endl;
      std::cerr << hinzufuegen.getCounter()<< "\thinzufu:\t" << hinzufuegen.average() << "\tmin:" <<hinzufuegen.min() << "\tmax:" << hinzufuegen.max()
               <<  "\t" << hinzufuegen.total()/totalTime*100.0 << "%" << std::endl;

      std::cerr << sucher.getCounter()<<  "\tsucher: \t" << sucher.average() << "\tmin:" <<sucher.min() << "\tmax:" << sucher.max()
               <<  "\t" << sucher.total()/totalTime*100.0 << "%" << std::endl;
      std::cerr << part1.getCounter()<<  "\tpart1:  \t" << part1.average() << "\tmin:" <<part1.min() << "\tmax:" << part1.max()
               <<  "\t" << part1.total()/totalTime*100.0 << "%" << std::endl;
      std::cerr << part2.getCounter()<<  "\tpart2:  \t" << part2.average() << "\tmin:" <<part2.min() << "\tmax:" << part2.max()
               <<  "\t" << part2.total()/totalTime*100.0 << "%" << std::endl;


      std::cerr << sucher2.getCounter()<< "\tsetup:  \t" << sucher2.average() << "\tmin:" <<sucher2.min() << "\tmax:" << sucher2.max()
               <<  "\t" << sucher2.total()/totalTime*100.0 << "%" << std::endl;
      std::cerr << sucher3.getCounter()<< "\tfirstEl:\t" << sucher3.average() << "\tmin:" <<sucher3.min() << "\tmax:" << sucher3.max()
               <<  "\t" << sucher3.total()/totalTime*100.0 << "%" << std::endl;

      std::cerr << "maxQue:" << maxQue << " maxRes:" << maxRes << std::endl;
      std::cerr << "Contact: p-ID="<<p->getID() << " mesh-ID="<<m->getID() << " dist=" << - penetraionDepth << " point=" << contactPoint << std::endl;

   }
#endif
   counter++;

   return;





}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Contact generation between a Plane and a Union.
 * \ingroup contact_generation
 *
 * \param p The colliding plane.
 * \param u The colliding union.
 * \param contacts Contact container for the generated contacts.
 * \return void
 *
 * The collision between a plane and a union is treated as collisions between the plane
 * and all the subbodies of the union.
 */
template< typename CC >  // Type of the contact container
inline void MaxContacts::collidePlaneUnion( PlaneID p, UnionID u, CC& contacts )
{
   for( Union::Iterator it=u->begin(); it!=u->end(); ++it ) {
      collide( *it, p, contacts );
   }
}
//*************************************************************************************************



//*************************************************************************************************
/*!\brief Contact generation between two colliding Triangle Mesh primitives.
 * \ingroup contact_generation
 *
 * \param m1 The first colliding triangle mesh.
 * \param m2 The second colliding triangle mesh.
 * \param contacts Contact container for the generated contacts.
 * \return void
 *
 * TODO
 */
template< typename CC >  // Type of the contact container
void MaxContacts::collideTMeshTMesh( TriangleMeshID mA, TriangleMeshID mB, CC& contacts )
{
   // Force a defined order of collision detection across processes
   if( mB->getSystemID() < mA->getSystemID() )
     std::swap( mA, mB );

   // NEW: Priority-based collision detection
   // Try DistanceMap-based collision detection first (if available)
   if (mA->hasDistanceMap() || mB->hasDistanceMap()) {
      collideWithDistanceMap(mA, mB, contacts);
      // If a DistanceMap is present, do NOT fall back to GJK/EPA since meshes are non-convex
      return;
   }

   // Existing GJK/EPA fallback
   Vec3 normal;
   Vec3 contactPoint;
   real penetrationDepth;

   if(gjkEPAcollideHybrid< TriangleMeshID, TriangleMeshID >(mA, mB, normal, contactPoint, penetrationDepth)) {
      //normal points form object2 (mB) to object1 (mA)
      //as the wittnes points are placed within the other body the normal must be inverted
      //negative penetraionDepth means penetration

      contacts.addVertexFaceContact( mA, mB, contactPoint, normal, penetrationDepth );
      pe_LOG_DEBUG_SECTION( log ) {
         log << "      Contact created between triangle mesh " << mA->getID()
            << " and triangle mesh " << mB->getID() << " (dist=" << penetrationDepth << ")";
      }
   }
   return;

   //TODO remove this or not?
/*
   GJK gjk;
   if(!gjk.doGJKcontactThreshold(mA, mB)) {
      //not penetration
      return;
   }

   EPA epa;
   Vec3 normal;
   Vec3 contactPoint;
   real penetrationDepth;

   if(!epa.doEPAcontactThreshold(mA, mB, gjk, normal, contactPoint, penetrationDepth)) {
      //touching contact
      //or EPA problem
      return;
   }
   //mA and mB overlap

   //normal points form object2 (mB) to object1 (mA)
   //as the wittnes points are placed within the other body the normal must be inverted
   //negative penetraionDepth means penetration

   contacts.addVertexFaceContact( mA, mB, contactPoint, normal, penetrationDepth );
   pe_LOG_DEBUG_SECTION( log ) {
      log << "      Contact created between triangle mesh " << mA->getID()
         << " and triangle mesh " << mB->getID() << " (dist=" << penetrationDepth << ")";
   }

   return;
*/
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Contact generation between a Triangle Mesh and a Union.
 * \ingroup contact_generation
 *
 * \param m The colliding triangle mesh.
 * \param p The colliding union.
 * \param contacts Contact container for the generated contacts.
 * \return void
 *
 * The collision between a triangle mesh and a union is treated as collisions between the
 * triangle mesh and all the subbodies of the union.
 */
template< typename CC >  // Type of the contact container
inline void MaxContacts::collideTMeshUnion( TriangleMeshID m, UnionID u, CC& contacts )
{
   for( Union::Iterator it=u->begin(); it!=u->end(); ++it ) {
      collide( *it, m, contacts );
   }
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Contact generation between two colliding Union primitives.
 * \ingroup contact_generation
 *
 * \param u1 The first colliding union.
 * \param u2 The second colliding union.
 * \param contacts Contact container for the generated contacts.
 * \return void
 *
 * The collision between two unions is treated as the collision between each of the subbodies of
 * both unions.
 */
template< typename CC >  // Type of the contact container
inline void MaxContacts::collideUnionUnion( UnionID u1, UnionID u2, CC& contacts )
{
   // Force a defined order of collision detection across processes
   if( u2->getSystemID() < u1->getSystemID() )
      std::swap( u1, u2 );

   for( Union::Iterator it1=u1->begin(); it1!=u1->end(); ++it1 ) {
      for( Union::Iterator it2=u2->begin(); it2!=u2->end(); ++it2 ) {
         collide( *it1, *it2, contacts );
      }
   }
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Contact generation between two colliding Ellipsoid primitives.
 * \ingroup contact_generation
 *
 * \param e1 The first colliding ellipsoid.
 * \param e2 The second colliding ellipsoid.
 * \param contacts Contact container for the generated contacts.
 * \return void
 *
 * Two ellipsoids are handled by the hybrid GJK/EPA algorithm on their exact support mappings
 * (see EllipsoidBase::support()). A single contact is generated at the midpoint of the two
 * witness points; the normal points from \a e2 to \a e1 and a negative distance denotes
 * penetration, as for all other contact functions.
 */
template< typename CC >  // Type of the contact container
void MaxContacts::collideEllipsoidEllipsoid( EllipsoidID e1, EllipsoidID e2, CC& contacts )
{
   // Force a defined order of collision detection across processes
   if( e2->getSystemID() < e1->getSystemID() )
      std::swap( e1, e2 );

   Vec3 normal;
   Vec3 contactPoint;
   real penetrationDepth;

   if(gjkEPAcollideHybrid< EllipsoidID, EllipsoidID >(e1, e2, normal, contactPoint, penetrationDepth)) {
      //bodys possibly overlap
      //normal points form object2 (e2) to object1 (e1)
      contacts.addVertexFaceContact( e1, e2, contactPoint, normal, penetrationDepth );
      pe_LOG_DEBUG_SECTION( log ) {
         log << "      Contact created between ellipsoid " << e1->getID()
            << " and ellipsoid " << e2->getID() << " (dist=" << penetrationDepth << ")";
      }
   }
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Contact generation between an Ellipsoid and a Sphere.
 * \ingroup contact_generation
 *
 * \param e The colliding ellipsoid.
 * \param s The colliding sphere.
 * \param contacts Contact container for the generated contacts.
 * \return void
 *
 * Hybrid GJK/EPA on the support mappings; the normal points from the sphere to the ellipsoid.
 */
template< typename CC >  // Type of the contact container
void MaxContacts::collideEllipsoidSphere( EllipsoidID e, SphereID s, CC& contacts )
{
   Vec3 normal;
   Vec3 contactPoint;
   real penetrationDepth;

   if(gjkEPAcollideHybrid< EllipsoidID, SphereID >(e, s, normal, contactPoint, penetrationDepth)) {
      //bodys possibly overlap
      //normal points form object2 (s) to object1 (e)
      contacts.addVertexFaceContact( e, s, contactPoint, normal, penetrationDepth );
      pe_LOG_DEBUG_SECTION( log ) {
         log << "      Contact created between ellipsoid " << e->getID()
            << " and sphere " << s->getID() << " (dist=" << penetrationDepth << ")";
      }
   }
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Contact generation between an Ellipsoid and a Box.
 * \ingroup contact_generation
 *
 * \param e The colliding ellipsoid.
 * \param b The colliding box.
 * \param contacts Contact container for the generated contacts.
 * \return void
 *
 * Hybrid GJK/EPA on the support mappings; the normal points from the box to the ellipsoid.
 */
template< typename CC >  // Type of the contact container
void MaxContacts::collideEllipsoidBox( EllipsoidID e, BoxID b, CC& contacts )
{
   Vec3 normal;
   Vec3 contactPoint;
   real penetrationDepth;

   if(gjkEPAcollideHybrid< EllipsoidID, BoxID >(e, b, normal, contactPoint, penetrationDepth)) {
      //bodys possibly overlap
      //normal points form object2 (b) to object1 (e)
      contacts.addVertexFaceContact( e, b, contactPoint, normal, penetrationDepth );
      pe_LOG_DEBUG_SECTION( log ) {
         log << "      Contact created between ellipsoid " << e->getID()
            << " and box " << b->getID() << " (dist=" << penetrationDepth << ")";
      }
   }
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Contact generation between an Ellipsoid and a Capsule.
 * \ingroup contact_generation
 *
 * \param e The colliding ellipsoid.
 * \param c The colliding capsule.
 * \param contacts Contact container for the generated contacts.
 * \return void
 *
 * Hybrid GJK/EPA on the support mappings; the normal points from the capsule to the ellipsoid.
 */
template< typename CC >  // Type of the contact container
void MaxContacts::collideEllipsoidCapsule( EllipsoidID e, CapsuleID c, CC& contacts )
{
   Vec3 normal;
   Vec3 contactPoint;
   real penetrationDepth;

   if(gjkEPAcollideHybrid< EllipsoidID, CapsuleID >(e, c, normal, contactPoint, penetrationDepth)) {
      //bodys possibly overlap
      //normal points form object2 (c) to object1 (e)
      contacts.addVertexFaceContact( e, c, contactPoint, normal, penetrationDepth );
      pe_LOG_DEBUG_SECTION( log ) {
         log << "      Contact created between ellipsoid " << e->getID()
            << " and capsule " << c->getID() << " (dist=" << penetrationDepth << ")";
      }
   }
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Contact generation between an Ellipsoid and a Cylinder.
 * \ingroup contact_generation
 *
 * \param e The colliding ellipsoid.
 * \param c The colliding cylinder.
 * \param contacts Contact container for the generated contacts.
 * \return void
 *
 * Hybrid GJK/EPA on the support mappings; the normal points from the cylinder to the ellipsoid.
 */
template< typename CC >  // Type of the contact container
void MaxContacts::collideEllipsoidCylinder( EllipsoidID e, CylinderID c, CC& contacts )
{
   Vec3 normal;
   Vec3 contactPoint;
   real penetrationDepth;

   if(gjkEPAcollideHybrid< EllipsoidID, CylinderID >(e, c, normal, contactPoint, penetrationDepth)) {
      //bodys possibly overlap
      //normal points form object2 (c) to object1 (e)
      contacts.addVertexFaceContact( e, c, contactPoint, normal, penetrationDepth );
      pe_LOG_DEBUG_SECTION( log ) {
         log << "      Contact created between ellipsoid " << e->getID()
            << " and cylinder " << c->getID() << " (dist=" << penetrationDepth << ")";
      }
   }
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Contact generation between an Ellipsoid and an InnerCylinder.
 * \ingroup contact_generation
 *
 * \param e The colliding ellipsoid.
 * \param c The colliding inner cylinder.
 * \param contacts Contact container for the generated contacts.
 * \return void
 *
 * The inner cylinder is a hollow container (the ellipsoid lives inside it), so the GJK/EPA
 * route on the convex hull does not apply. Mirroring collideSphereInnerCylinder(), the
 * lateral wall and the two end caps are treated separately:
 *
 * - Lateral wall: the radial extent of the ellipsoid, i.e. the largest distance of one of its
 *   surface points from the cylinder axis, is
 *   \f$ \max_\theta f(\theta) \f$ with \f$ f(\theta) = ( s(\hat{r}(\theta)) - c ) \cdot
 *   \hat{r}(\theta) \f$, \f$ \hat{r}(\theta) = \cos\theta\, v + \sin\theta\, w \f$ a unit
 *   radial direction, \f$ s \f$ the support mapping and \f$ c \f$ a point on the axis: for
 *   every point \f$ |r(p)| = \max_\theta (p - c) \cdot \hat{r}(\theta) \f$ and the two maxima
 *   commute. \f$ f \f$ is the support function of the projected ellipse, a smooth periodic
 *   function whose stationary points are those of the radial distance on that ellipse (at most
 *   four, hence at most two local maxima). It is sampled on a 1-degree grid, every grid local
 *   maximum is refined by golden-section search to an azimuth tolerance of 1e-12 (the value is
 *   then accurate to rounding since it is stationary there), and the best is kept. A certified
 *   upper bound of the extent, radial center offset plus the largest semi-axis, skips the
 *   search when it already proves clearance; an unconverged search (defensive, the bracketed
 *   golden section cannot fail) falls back to that upper bound instead of concluding clearance
 *   from a partial maximisation, which is only a LOWER bound of the extent. The former
 *   fixed-point iteration \f$ p_{k+1} = s( \hat{r}(p_k) ) \f$ stopped after 64 unconverged steps
 *   and missed a 1.9e-5 wall penetration of a nearly axisymmetric ellipsoid that way.
 *   The gap to the wall is \f$ R_c - |r(p)| \f$; the contact normal points inward (from the
 *   wall to the ellipsoid), as in the sphere case.
 * - End caps: the deepest points towards the caps are the support points along \f$ \pm u \f$
 *   (\f$ u \f$ the axis direction); their gaps to the cap planes give plane-like contacts with
 *   the normal pointing from the cap into the cylinder.
 */
template< typename CC >  // Type of the contact container
void MaxContacts::collideEllipsoidInnerCylinder( EllipsoidID e, InnerCylinderID c, CC& contacts )
{
   const Rot3& Rc( c->getRotation() );
   const Vec3  u( Rc[0], Rc[3], Rc[6] );          // cylinder axis (body x) in world frame
   const Vec3& cpos( c->getPosition() );
   const real  Rcyl( c->getRadius() );
   const real  hlength( real(0.5) * c->getLength() );

   //----- Lateral wall --------------------------------------------------------------------------
   {
      // Orthonormal basis ( v, w ) of the plane perpendicular to the axis
      Vec3 v( std::fabs( u[0] ) < real(0.9) ? Vec3( 1, 0, 0 ) : Vec3( 0, 1, 0 ) );
      v -= ( trans( u ) * v ) * u;
      v.normalize();
      const Vec3 w( u % v );

      // Radial extent of a world point and radial support function f(theta)
      const auto radialLength = [&]( const Vec3& p ) -> real {
         const Vec3 r( p - cpos );
         return ( r - ( trans( u ) * r ) * u ).length();
      };
      const auto radialSupport = [&]( real theta, Vec3& dir, Vec3& p ) -> real {
         dir = std::cos( theta ) * v + std::sin( theta ) * w;
         p   = e->support( dir );
         return trans( p - cpos ) * dir;
      };

      // Certified upper bound of the radial extent: the ellipsoid lies inside the sphere of
      // radius max( A, B, C ) about its center.
      const Vec3 semi( e->getRadius() );
      const real radialUpper( radialLength( e->getPosition() ) + std::max( semi[0], std::max( semi[1], semi[2] ) ) );

      if( Rcyl - radialUpper < contactThreshold ) {
         // Clearance is not certified by the bound: locate the radial extent.
         const size_t numSamples( 360 );
         const real   dTheta( real(2) * M_PI / real(numSamples) );
         real  fs[numSamples];
         Vec3  dirTmp, pTmp;
         for( size_t i=0; i<numSamples; ++i )
            fs[i] = radialSupport( real(i) * dTheta, dirTmp, pTmp );

         // Grid local maxima (plateaus excluded; if none qualifies, the grid argmax is used)
         size_t candidates[numSamples];
         size_t numCandidates( 0 );
         size_t argmax( 0 );
         for( size_t i=0; i<numSamples; ++i ) {
            const real fPrev( fs[( i + numSamples - 1 ) % numSamples] );
            const real fNext( fs[( i + 1 ) % numSamples] );
            if( fs[i] >= fPrev && fs[i] >= fNext && ( fs[i] > fPrev || fs[i] > fNext ) )
               candidates[numCandidates++] = i;
            if( fs[i] > fs[argmax] ) argmax = i;
         }
         if( numCandidates == 0 )
            candidates[numCandidates++] = argmax;
         // Keep the best few candidates only (rounding noise on a numerically flat f, e.g. a
         // spheroid coaxial with the cylinder, can flag many grid points).
         const size_t maxRefine( 16 );
         if( numCandidates > maxRefine ) {
            std::sort( candidates, candidates + numCandidates,
                       [&]( size_t a, size_t b ) { return fs[a] > fs[b]; } );
            numCandidates = maxRefine;
         }

         // Golden-section refinement of each bracket [ theta_{i-1}, theta_{i+1} ]
         const real thetaTol( real(1e-12) );
         const real invPhi( real(0.5) * ( std::sqrt( real(5) ) - real(1) ) );   // 0.618...
         bool converged( true );
         real bestRadial( -real(1) );
         Vec3 bestPoint, bestDir;
         for( size_t k=0; k<numCandidates; ++k ) {
            real a( ( real(candidates[k]) - real(1) ) * dTheta );
            real b( ( real(candidates[k]) + real(1) ) * dTheta );
            real x1( b - invPhi * ( b - a ) ), x2( a + invPhi * ( b - a ) );
            real f1( radialSupport( x1, dirTmp, pTmp ) ), f2( radialSupport( x2, dirTmp, pTmp ) );
            size_t iter( 0 );
            for( ; iter<200 && ( b - a ) > thetaTol; ++iter ) {
               if( f1 < f2 ) { a = x1; x1 = x2; f1 = f2; x2 = a + invPhi * ( b - a ); f2 = radialSupport( x2, dirTmp, pTmp ); }
               else          { b = x2; x2 = x1; f2 = f1; x1 = b - invPhi * ( b - a ); f1 = radialSupport( x1, dirTmp, pTmp ); }
            }
            if( ( b - a ) > thetaTol )
               converged = false;
            Vec3 dir, p;
            radialSupport( real(0.5) * ( a + b ), dir, p );
            const real radial( radialLength( p ) );      // = f at the maximiser, exact radial distance of p
            if( radial > bestRadial ) {
               bestRadial = radial;
               bestPoint  = p;
               bestDir    = dir;
            }
         }

         if( !converged ) {
            // Never conclude clearance from an unconverged maximisation: use the certified upper
            // bound of the extent (conservative: may overstate the penetration, never miss it).
            pe_LOG_DEBUG_SECTION( log ) {
               log << "      Ellipsoid " << e->getID() << " / inner cylinder " << c->getID()
                   << ": radial maximisation did not converge, using the upper bound";
            }
            bestRadial = radialUpper;
            Vec3 dir( e->getPosition() - cpos );
            dir -= ( trans( u ) * dir ) * u;
            if( dir.sqrLength() < real(1e-28) ) dir = v; else dir.normalize();
            bestDir   = dir;
            // point at the bound distance from the axis, in the axial plane of the center
            bestPoint = cpos + ( trans( u ) * ( e->getPosition() - cpos ) ) * u + radialUpper * dir;
         }

         const real dist( Rcyl - bestRadial );
         if( dist < contactThreshold ) {
            // Contact point midway between the ellipsoid surface and the wall, normal inward
            const Vec3 gPos( bestPoint + ( real(0.5) * dist ) * bestDir );
            const Vec3 normal( -bestDir );

            pe_LOG_DEBUG_SECTION( log ) {
               log << "      Contact created between ellipsoid " << e->getID()
                   << " and inner cylinder wall " << c->getID() << " (dist=" << dist << ")";
            }

            contacts.addVertexFaceContact( e, c, gPos, normal, dist );
         }
      }
   }

   //----- End caps ------------------------------------------------------------------------------
   {
      // Cap at +u
      const Vec3 pUp( e->support( u ) );
      const real distUp( hlength - trans( u ) * ( pUp - cpos ) );
      if( distUp < contactThreshold ) {
         pe_LOG_DEBUG_SECTION( log ) {
            log << "      Contact created between ellipsoid " << e->getID()
                << " and inner cylinder cap " << c->getID() << " (dist=" << distUp << ")";
         }
         contacts.addVertexFaceContact( e, c, pUp + ( real(0.5) * distUp ) * u, -u, distUp );
      }

      // Cap at -u
      const Vec3 pDn( e->support( -u ) );
      const real distDn( hlength + trans( u ) * ( pDn - cpos ) );
      if( distDn < contactThreshold ) {
         pe_LOG_DEBUG_SECTION( log ) {
            log << "      Contact created between ellipsoid " << e->getID()
                << " and inner cylinder cap " << c->getID() << " (dist=" << distDn << ")";
         }
         contacts.addVertexFaceContact( e, c, pDn - ( real(0.5) * distDn ) * u, u, distDn );
      }
   }
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Contact generation between an Ellipsoid and a Plane.
 * \ingroup contact_generation
 *
 * \param e The colliding ellipsoid.
 * \param p The colliding plane.
 * \param contacts Contact container for the generated contacts.
 * \return void
 *
 * Analytic, mirroring collideSpherePlane(): the deepest point of the ellipsoid with respect
 * to the plane is its support point in direction \f$ -n \f$ (\f$ n \f$ the plane normal). The
 * signed gap is \f$ n \cdot p_{deep} - d \f$ with \f$ d \f$ the plane displacement (negative
 * means penetration); the contact point is the deepest point shifted onto the plane surface
 * and the contact normal is the plane normal (pointing from the plane to the ellipsoid).
 */
template< typename CC >  // Type of the contact container
inline void MaxContacts::collideEllipsoidPlane( EllipsoidID e, PlaneID p, CC& contacts )
{
   const Vec3& n( p->getNormal() );
   const Vec3 deepest( e->support( -n ) );
   const real k( trans( n ) * deepest );
   const real dist( k - p->getDisplacement() );

   if( dist < contactThreshold ) {
      const Vec3 gPos( deepest - dist * n );

      pe_LOG_DEBUG_SECTION( log ) {
         log << "      Contact created between ellipsoid " << e->getID()
             << " and plane " << p->getID() << " (dist=" << dist << ")";
      }

      contacts.addVertexFaceContact( e, p, gPos, n, dist );
   }
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Contact generation between an Ellipsoid and a Triangle Mesh.
 * \ingroup contact_generation
 *
 * \param e The colliding ellipsoid.
 * \param m The colliding triangle mesh.
 * \param contacts Contact container for the generated contacts.
 * \return void
 *
 * Hybrid GJK/EPA on the support mappings (the mesh is treated through its convex support
 * mapping, as for boxes and capsules); the normal points from the mesh to the ellipsoid.
 *
 * With a DistanceMap on the mesh the contacts come from collideTMeshWithDistanceMap() (surface
 * samples of the ellipsoid against the signed distance field; valid for non-convex meshes).
 */
template< typename CC >  // Type of the contact container
void MaxContacts::collideEllipsoidTMesh( EllipsoidID e, TriangleMeshID m, CC& contacts )
{
   // A mesh with a DistanceMap is handled on the DistanceMap alone: the mesh may be non-convex,
   // for which the GJK/EPA path below (convex support mapping) would report wrong contacts.
   if( m->hasDistanceMap() ) {
      collideTMeshWithDistanceMap( e, m, contacts );
      return;
   }

   Vec3 normal;
   Vec3 contactPoint;
   real penetrationDepth;

   if(gjkEPAcollideHybrid< EllipsoidID, TriangleMeshID >(e, m, normal, contactPoint, penetrationDepth)) {
      //bodys possibly overlap
      //normal points form object2 (m) to object1 (e)
      contacts.addVertexFaceContact( e, m, contactPoint, normal, penetrationDepth );
      pe_LOG_DEBUG_SECTION( log ) {
         log << "      Contact created between ellipsoid " << e->getID()
            << " and triangle mesh " << m->getID() << " (dist=" << penetrationDepth << ")";
      }
   }
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Contact generation between an Ellipsoid and a Union.
 * \ingroup contact_generation
 *
 * \param e The colliding ellipsoid.
 * \param u The colliding union.
 * \param contacts Contact container for the generated contacts.
 * \return void
 *
 * The collision between an ellipsoid and a union is treated as collisions between the
 * ellipsoid and all the subbodies of the union.
 */
template< typename CC >  // Type of the contact container
inline void MaxContacts::collideEllipsoidUnion( EllipsoidID e, UnionID u, CC& contacts )
{
   for( Union::Iterator it=u->begin(); it!=u->end(); ++it ) {
      collide( e, *it, contacts );
   }
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief DistanceMap-based collision detection between two triangle meshes.
 * \ingroup contact_generation
 *
 * \param mA The first triangle mesh.
 * \param mB The second triangle mesh.
 * \param contacts Contact container for the generated contacts.
 * \return True if collision detection was successful using DistanceMap, false otherwise.
 *
 * This method attempts to use DistanceMap acceleration for fast mesh-mesh collision detection.
 * It queries the DistanceMap of one mesh to determine penetration depth and contact information
 * with respect to the other mesh. If either mesh has a DistanceMap available, it is used for
 * efficient collision detection.
 */
template< typename CC >  // Type of the contact container
bool MaxContacts::collideWithDistanceMap( TriangleMeshID mA, TriangleMeshID mB, CC& contacts )
{
#ifdef PE_USE_CGAL
   // Determine which mesh has the DistanceMap
   const DistanceMap* distMap = nullptr;
   TriangleMeshID queryMesh = nullptr;
   TriangleMeshID referenceMesh = nullptr;

   if (mA->hasDistanceMap()) {
      distMap = mA->getDistanceMap();
      referenceMesh = mA;
      queryMesh = mB;
   } else if (mB->hasDistanceMap()) {
      distMap = mB->getDistanceMap();
      referenceMesh = mB;
      queryMesh = mA;
   } else {
      return false; // No DistanceMap available
   }

   if (!distMap) {
      return false;
   }
   
   try {
      // Multi-contact manifold approach: collect all penetrating points and build contact manifold
      // This replaces the single deepest contact with multiple distributed contacts for better stability
      
      // Contact candidate structure for manifold building
      
      std::vector<DistanceMapCandidate> candidates;
      candidates.reserve(32); // Reserve space for typical contact manifold
      
      const auto& queryVertices = queryMesh->getWFVertices();
      const auto& queryFaceIndices = queryMesh->getFaceIndices();

      // Helper function to process a query point for contact detection
      auto processQueryPoint = [&](const Vec3& queryPoint) {
         // Transform point from world coordinates to reference mesh local coordinates
         Vec3 localPoint = referenceMesh->pointFromWFtoBF(queryPoint);
         
         // Query distance from this point to the reference mesh surface (in local coordinates)
         real distance = distMap->interpolateDistance(localPoint[0], localPoint[1], localPoint[2]);

         // Detect out-of-grid queries (DistanceMap returns large sentinel)
         if( distance > real(1e5) ) {
            return;
         }
         
         // Collect all penetrating candidates (negative distance = penetration)
         if (distance < contactThreshold) {
            pe_LOG_DETAIL_SECTION( log ) { 
               // Validate against exact signed distance to avoid false negatives from coarse SDF interpolation
               const real validationSlack = std::max(distMap->getSpacing() * real(0.05), contactThreshold);
               real exactSignedDistance = referenceMesh->signedDistance(localPoint);
               if( exactSignedDistance > -validationSlack ) {
                  log << "   rejected by exact signed distance check: exactSignedDistance="
                      << exactSignedDistance << " slack=" << validationSlack << "\n";
                  return; // Skip spurious penetration reports
               }
            }

            // Get normal and contact point from DistanceMap (in local coordinates)
            Vec3 localNormal = distMap->interpolateNormal(localPoint[0], localPoint[1], localPoint[2]);
            Vec3 localContactPoint = distMap->interpolateContactPoint(localPoint[0], localPoint[1], localPoint[2]);
            
            // Transform results back to world coordinates for collision response
            Vec3 worldNormal = referenceMesh->vectorFromBFtoWF(localNormal);
            if( worldNormal.length() > real(0) ) {
               worldNormal.normalize();
            }
            Vec3 worldContactPoint = referenceMesh->pointFromBFtoWF(localContactPoint);
            
            // Calculate penetration depth (positive for penetration)
            real penetration = std::max(0.0, -distance);
            
            // Add to contact candidates
            candidates.emplace_back(queryPoint, worldNormal, penetration, worldContactPoint);

         }
      };

      // Phase 1: Collect penetrating contact candidates from vertices
      // Process all vertices for comprehensive collision detection
      for (size_t i = 0; i < queryVertices.size(); ++i) {
         processQueryPoint(queryVertices[i]);
      }
      pe_LOG_DEBUG_SECTION( log ) {
         log << "DistanceMap processed " << queryVertices.size() << " vertices, candidates so far: "
             << candidates.size() << "\n";
      }
      
      // Phase 2: Sample edge midpoints to catch edge-face penetrations
      // This addresses the issue where face-face contacts may have no vertex penetrations
      std::set<std::pair<size_t, size_t>> processedEdges; // Track processed edges to avoid duplicates
      
      for (const auto& face : queryFaceIndices) {
         if (face.size() >= 3) { // Process triangular faces
            for (size_t i = 0; i < face.size(); ++i) {
               size_t v1 = face[i];
               size_t v2 = face[(i + 1) % face.size()];
               
               // Ensure consistent edge ordering to avoid duplicates
               if (v1 > v2) std::swap(v1, v2);
               
               // Process each edge only once
               if (processedEdges.find({v1, v2}) == processedEdges.end()) {
                  processedEdges.insert({v1, v2});
                  
                  // Sample edge midpoint
                  Vec3 edgeMidpoint = (queryVertices[v1] + queryVertices[v2]) * 0.5;
                  processQueryPoint(edgeMidpoint);
               }
            }
         }
      }
      pe_LOG_DEBUG_SECTION( log ) {
         log << "DistanceMap processed edge midpoints, candidates: " << candidates.size() << "\n";
      }
      
      // Phase 3: Sample triangle barycenters to catch face-face penetrations
      // This is crucial for detecting contact when two flat surfaces meet
      for (const auto& face : queryFaceIndices) {
         if (face.size() >= 3) { // Process triangular faces
            // Calculate triangle barycenter (centroid)
            Vec3 barycenter(0.0, 0.0, 0.0);
            for (size_t idx = 0; idx < face.size(); ++idx) {
               barycenter += queryVertices[face[idx]];
            }
            barycenter /= static_cast<real>(face.size());
            
            processQueryPoint(barycenter);
         }
      }
      pe_LOG_DEBUG_SECTION( log ) {
         log << "DistanceMap processed face barycenters, total candidates: " << candidates.size() << "\n";
      }

      // Phase 4: Contact manifold generation from candidates (shared with the primitive-mesh
      // path, see emitDistanceMapContacts())
      // The query mesh's samples (vertices, edge midpoints, barycentres) are at most an edge
      // length apart; link up to twice the grid spacing or 1.5 mean edge lengths.
      real meanEdge( 0 );
      {
         size_t edges( 0 );
         for( const auto& face : queryFaceIndices )
            for( size_t i = 0; i < face.size(); ++i ) {
               meanEdge += ( queryVertices[face[i]] - queryVertices[face[( i + 1 ) % face.size()]] ).length();
               ++edges;
            }
         meanEdge = ( edges > 0 ) ? meanEdge / static_cast<real>( edges ) : real(0);
      }
      const size_t contactsGenerated( emitDistanceMapContacts( queryMesh, referenceMesh, candidates,
                                                               std::max( real(2) * distMap->getSpacing(), real(1.5) * meanEdge ),
                                                               contacts ) );

      return contactsGenerated > 0;
   } catch (const std::exception& e) {
      pe_LOG_DEBUG_SECTION( log ) {
         log << "      DistanceMap collision detection failed: " << e.what();
      }
   }
   
#endif
   return false; // DistanceMap collision detection failed or not available
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Contact manifold from DistanceMap candidates: connected components and outline points.
 *
 * \param query The body whose surface samples were tested (becomes geom1 of the contacts).
 * \param reference The body that owns the field the samples were tested against (geom2).
 * \param candidates The samples within contactThreshold (world coordinates).
 * \param linkRadius Two candidates within this distance of each other with agreeing normals
 *        belong to the same patch; about 2.5 sample pitches, so that a patch of any size is
 *        one component while separate patches stay apart.
 * \param contacts Contact container for the generated contacts.
 * \return The number of contacts generated.
 *
 * The candidates are grouped into connected components (union-find, links by distance and
 * normal agreement; transitive, hence geometry adaptive: a flat resting patch of any extent is
 * one component, two patches with the same normal are two). The components are emitted deepest
 * first; each contributes its deepest candidate plus the members farthest along eight tangent
 * directions (the patch outline), at most six per component and twelve per pair. Contact points
 * and normals are the candidates' own; the distance is minus the penetration. Candidates on the
 * footprint boundary of a patch that the field attributed to the adjacent side face (body normal
 * anti-parallel to the patch's mesh normal, field normal different, position below the patch's
 * face plane) are re-attributed to the patch with their depth below its face plane; see the
 * comment in the function. Shared by the mesh-mesh (no body normals, hence no re-attribution),
 * plane-mesh and primitive-mesh DistanceMap paths.
 */
template< typename CC >  // Type of the contact container
size_t MaxContacts::emitDistanceMapContacts( GeomID query, GeomID reference,
                                             std::vector<DistanceMapCandidate>& candidates, real linkRadius,
                                             CC& contacts )
{
#ifdef PE_USE_CGAL
   if( candidates.empty() )
      return 0;

   const real   normalSimilarityThreshold( 0.9 );   // cos( 26 degrees )
   const size_t maxContactsPerCluster( 6 );          // deepest plus outline points
   const size_t maxContactsPerPair( 12 );
   const size_t n( candidates.size() );
   const real   linkSq( linkRadius * linkRadius );

   // Connected components (union-find): two candidates are linked if they lie within the link
   // radius of each other AND their normals agree. Linking is transitive, so a contact patch of
   // any size is one component, while two patches with the same normal stay separate as long as
   // no chain of samples connects them.
   std::vector<size_t> parent( n );
   for( size_t i = 0; i < n; ++i )
      parent[i] = i;
   const auto root = [&parent]( size_t i ) {
      while( parent[i] != i ) {
         parent[i] = parent[parent[i]];
         i = parent[i];
      }
      return i;
   };
   for( size_t i = 0; i < n; ++i )
      for( size_t j = i + 1; j < n; ++j ) {
         if( ( candidates[i].worldPos - candidates[j].worldPos ).sqrLength() > linkSq )
            continue;
         if( trans( candidates[i].worldNormal ) * candidates[j].worldNormal < normalSimilarityThreshold )
            continue;
         const size_t ri( root( i ) ), rj( root( j ) );
         if( ri != rj )
            parent[ri] = rj;
      }

   struct Cluster {
      std::vector<size_t> members;
      size_t deepest;
      Vec3   normal;   // sum of the member normals, normalised afterwards
   };
   std::vector<Cluster> clusters;
   std::vector<long>    clusterOf( n, -1 );   // component root -> cluster index
   for( size_t i = 0; i < n; ++i ) {
      const size_t r( root( i ) );
      if( clusterOf[r] < 0 ) {
         clusterOf[r] = static_cast<long>( clusters.size() );
         clusters.push_back( Cluster{ std::vector<size_t>(), i, Vec3() } );
      }
      Cluster& c( clusters[static_cast<size_t>( clusterOf[r] )] );
      c.members.push_back( i );
      c.normal += candidates[i].worldNormal;
      if( candidates[i].penetration > candidates[c.deepest].penetration )
         c.deepest = i;
   }

   // Deepest clusters first: with the per-pair limit the deepest contact is never dropped.
   std::stable_sort( clusters.begin(), clusters.end(), [&candidates]( const Cluster& a, const Cluster& b ) {
      return candidates[a.deepest].penetration > candidates[b.deepest].penetration;
   } );

   // Convex-edge artefact. A sample of the body's face that presses against a planar mesh face,
   // but lying within a grid cell of that face's edge, is nearer to the adjacent side face (or
   // sees a blend of both faces' normals): the field reports a sideways or tilted normal at a
   // depth that is too small, and the resulting contact resists sliding across the edge. Such
   // candidates are recognised by their BODY normal: anti-parallel to the patch's mesh normal,
   // i.e. the sample belongs to the face pressing against the patch. For a planar patch (most
   // members' field normals agree within 2 degrees; a curved contact band spreads them over
   // several degrees) every such member, and every such candidate of a neighbouring cluster
   // with a different normal lying below the patch's face plane, takes the face normal and its
   // depth below the face plane. A genuine contact with a second face is left alone: there the
   // body normal is anti-parallel to that second face's normal, not to the patch's.
   const auto patchFrame = [&candidates]( const Cluster& patch, Vec3& faceNormal, Vec3& facePoint ) {
      const DistanceMapCandidate& deepest( candidates[patch.deepest] );
      faceNormal = deepest.fieldNormal;
      facePoint  = deepest.worldPos + deepest.penetration * faceNormal;   // on the mesh face
      if( faceNormal.sqrLength() <= real(0) || deepest.penetration <= real(0) || patch.members.size() < 3 )
         return false;
      size_t agreeing( 0 );
      for( size_t m : patch.members )
         if( trans( candidates[m].fieldNormal ) * faceNormal > real(0.9994) )
            ++agreeing;
      return real(2) * static_cast<real>( agreeing ) >= static_cast<real>( patch.members.size() );
   };
   const auto reattribute = [&candidates]( DistanceMapCandidate& cand, const Cluster& patch, real depth ) {
      const DistanceMapCandidate& deepest( candidates[patch.deepest] );
      const real scale( depth / deepest.penetration );
      cand.contactPoint = cand.worldPos + scale * ( deepest.contactPoint - deepest.worldPos );
      cand.penetration  = depth;
      cand.worldNormal  = deepest.worldNormal;
      cand.fieldNormal  = deepest.fieldNormal;
   };

   for( size_t pi = 0; pi < clusters.size(); ++pi ) {
      Cluster& patch( clusters[pi] );
      Vec3 faceNormal, facePoint;
      if( !patchFrame( patch, faceNormal, facePoint ) )
         continue;

      // Members of the patch itself (blended normals, under-read depth near the edge).
      for( size_t idx : patch.members ) {
         DistanceMapCandidate& cand( candidates[idx] );
         if( idx == patch.deepest || cand.bodyNormal.sqrLength() <= real(0) )
            continue;
         if( trans( cand.bodyNormal ) * faceNormal >= real(-0.9) )
            continue;
         const real depth( trans( faceNormal ) * ( facePoint - cand.worldPos ) );
         if( depth > cand.penetration )
            reattribute( cand, patch, depth );
      }

      // Candidates of shallower clusters next to the patch with a different normal (the side
      // face's), lying below the patch's face plane.
      for( size_t k = pi + 1; k < clusters.size(); ++k ) {
         Cluster& c( clusters[k] );
         std::vector<size_t> kept;
         for( size_t idx : c.members ) {
            DistanceMapCandidate& cand( candidates[idx] );
            bool move( cand.bodyNormal.sqrLength() > real(0)
                       && trans( cand.bodyNormal ) * faceNormal < real(-0.9)
                       && trans( cand.fieldNormal ) * faceNormal < normalSimilarityThreshold );
            real depth( 0 );
            if( move ) {
               depth = trans( faceNormal ) * ( facePoint - cand.worldPos );
               move  = depth > real(0) && depth > cand.penetration;
            }
            if( move ) {
               bool adjacent( false );
               for( size_t m : patch.members )
                  if( ( candidates[m].worldPos - cand.worldPos ).sqrLength() <= linkSq ) { adjacent = true; break; }
               move = adjacent;
            }
            if( move ) {
               reattribute( cand, patch, depth );
               patch.members.push_back( idx );
               patch.normal += cand.worldNormal;
            }
            else {
               kept.push_back( idx );
            }
         }
         if( kept.size() != c.members.size() ) {
            c.members.swap( kept );
            if( !c.members.empty() ) {   // the deepest member may have moved
               c.deepest = c.members[0];
               for( size_t idx : c.members )
                  if( candidates[idx].penetration > candidates[c.deepest].penetration )
                     c.deepest = idx;
            }
         }
      }
   }
   clusters.erase( std::remove_if( clusters.begin(), clusters.end(),
                                   []( const Cluster& c ) { return c.members.empty(); } ), clusters.end() );

   size_t contactsGenerated( 0 );
   for( const Cluster& cluster : clusters ) {
      if( contactsGenerated >= maxContactsPerPair )
         break;

      std::vector<size_t> representatives;
      representatives.push_back( cluster.deepest );

      // Outline of the patch: the members farthest along eight directions in the patch's
      // tangent plane (axes and diagonals), relative to the deepest point.
      if( cluster.members.size() > 1 ) {
         const Vec3 nrm( cluster.normal.sqrLength() > real(0) ? cluster.normal.getNormalized()
                                                              : candidates[cluster.deepest].worldNormal );
         Vec3 t1( std::fabs( nrm[0] ) < real(0.9) ? nrm % Vec3( 1, 0, 0 ) : nrm % Vec3( 0, 1, 0 ) );
         t1 = t1.getNormalized();
         const Vec3 t2( nrm % t1 );
         const Vec3 dirs[8] = { t1, -t1, t2, -t2, t1 + t2, t1 - t2, -t1 - t2, -t1 + t2 };
         const Vec3 origin( candidates[cluster.deepest].worldPos );
         for( const Vec3& d : dirs ) {
            size_t best( cluster.deepest );
            real   bestProj( -std::numeric_limits<real>::max() );
            for( size_t idx : cluster.members ) {
               const real proj( trans( candidates[idx].worldPos - origin ) * d );
               if( proj > bestProj ) {
                  bestProj = proj;
                  best     = idx;
               }
            }
            if( representatives.size() >= maxContactsPerCluster )
               break;
            if( std::find( representatives.begin(), representatives.end(), best ) == representatives.end() )
               representatives.push_back( best );
         }
      }

      for( size_t idx : representatives ) {
         if( contactsGenerated >= maxContactsPerPair )
            break;
         const DistanceMapCandidate& c( candidates[idx] );
         contacts.addVertexFaceContact( query, reference, c.contactPoint, c.worldNormal, -c.penetration );
         ++contactsGenerated;
      }
   }

   pe_LOG_DEBUG_SECTION( log ) {
      log << "      DistanceMap contact manifold created between body " << query->getID()
          << " and triangle mesh " << reference->getID() << " (" << contactsGenerated
          << " contacts from " << candidates.size() << " candidates in " << clusters.size() << " clusters)";
   }
   return contactsGenerated;
#else
   (void)query; (void)reference; (void)candidates; (void)linkRadius; (void)contacts;
   return 0;
#endif
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief \a n directions spread evenly over the unit sphere (Fibonacci lattice).
 */
inline void MaxContacts::fibonacciSphere( size_t n, std::vector<Vec3>& directions )
{
   const real golden( real(3.14159265358979323846) * ( real(3) - std::sqrt( real(5) ) ) );
   directions.reserve( directions.size() + n );
   for( size_t k = 0; k < n; ++k ) {
      const real z( real(1) - real(2) * ( static_cast<real>( k ) + real(0.5) ) / static_cast<real>( n ) );
      const real rho( std::sqrt( std::max( real(0), real(1) - z * z ) ) );
      const real phi( golden * static_cast<real>( k ) );
      directions.push_back( Vec3( rho * std::cos( phi ), rho * std::sin( phi ), z ) );
   }
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Surface samples of a sphere for DistanceMap queries (world coordinates).
 *
 * Points spread evenly over the surface at about the given spacing (at least 12, at most 400).
 * The region of interest is not used: the deepest point of a sphere is exact through the
 * support-point sample of collideTMeshWithDistanceMap(), the lattice only adds manifold points.
 */
inline void MaxContacts::distanceMapSamples( SphereID s, real spacing, const Vec3&, const Vec3&, std::vector<SurfaceSample>& samples )
{
   const real r( s->getRadius() );
   const real area( real(4) * real(3.14159265358979323846) * r * r );
   const size_t n( std::min<size_t>( 400, std::max<size_t>( 12, static_cast<size_t>( std::ceil( area / ( spacing * spacing ) ) ) ) ) );
   std::vector<Vec3> dirs;
   fibonacciSphere( n, dirs );
   for( const Vec3& d : dirs )
      samples.push_back( SurfaceSample{ s->getPosition() + r * d, d } );
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Body-frame axis-aligned bounds of the world-frame box [lo, hi].
 *
 * The bounds of its eight corners after the inverse transform: conservative for a rotated body.
 * Used to restrict the surface sampling of a primitive to the part that can touch the mesh.
 */
template< typename Type >
inline void MaxContacts::bodyFrameRegion( Type body, const Vec3& lo, const Vec3& hi, Vec3& blo, Vec3& bhi )
{
   blo = Vec3(  std::numeric_limits<real>::max(),  std::numeric_limits<real>::max(),  std::numeric_limits<real>::max() );
   bhi = Vec3( -std::numeric_limits<real>::max(), -std::numeric_limits<real>::max(), -std::numeric_limits<real>::max() );
   for( int i = 0; i < 8; ++i ) {
      const Vec3 corner( ( i & 1 ) ? hi[0] : lo[0], ( i & 2 ) ? hi[1] : lo[1], ( i & 4 ) ? hi[2] : lo[2] );
      const Vec3 c( body->pointFromWFtoBF( corner ) );
      for( int k = 0; k < 3; ++k ) {
         blo[k] = std::min( blo[k], c[k] );
         bhi[k] = std::max( bhi[k], c[k] );
      }
   }
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Surface samples of a box for DistanceMap queries (world coordinates).
 *
 * A grid at the given spacing on the part of each face that lies inside the region [lo, hi]
 * (the mesh's bounding box), so that the pitch follows the grid resolution whatever the size of
 * the box: a 5-unit box over a 1-unit mesh samples only the 1-unit overlap. Faces outside the
 * region are skipped. The overlap is never larger than the mesh, so the sample count is bounded
 * by the mesh's resolution (about (resolution / 2)^2 per face), not by the box.
 */
inline void MaxContacts::distanceMapSamples( BoxID b, real spacing, const Vec3& lo, const Vec3& hi, std::vector<SurfaceSample>& samples )
{
   const Vec3 h( real(0.5) * b->getLengths() );
   Vec3 rlo, rhi;
   bodyFrameRegion( b, lo, hi, rlo, rhi );

   real a[3], z[3];   // overlap of the box with the region, per body axis
   for( int k = 0; k < 3; ++k ) {
      a[k] = std::max( -h[k], rlo[k] );
      z[k] = std::min(  h[k], rhi[k] );
      if( a[k] > z[k] )
         return;
   }

   int n[3];
   for( int k = 0; k < 3; ++k )
      n[k] = std::min( 101, std::max( 2, static_cast<int>( std::ceil( ( z[k] - a[k] ) / spacing ) ) + 1 ) );
   samples.reserve( samples.size() + 2 * static_cast<size_t>( n[0] * n[1] + n[1] * n[2] + n[2] * n[0] ) );

   for( int axis = 0; axis < 3; ++axis ) {
      const int u( ( axis + 1 ) % 3 ), v( ( axis + 2 ) % 3 );
      for( int side = -1; side <= 1; side += 2 ) {
         const real face( side * h[axis] );
         if( face < a[axis] || face > z[axis] )
            continue;   // this face lies outside the region
         Vec3 nLocal;
         nLocal[axis] = static_cast<real>( side );
         const Vec3 nWorld( b->vectorFromBFtoWF( nLocal ) );
         for( int i = 0; i < n[u]; ++i )
            for( int j = 0; j < n[v]; ++j ) {
               Vec3 local;
               local[axis] = face;
               local[u]    = a[u] + ( z[u] - a[u] ) * static_cast<real>( i ) / static_cast<real>( n[u] - 1 );
               local[v]    = a[v] + ( z[v] - a[v] ) * static_cast<real>( j ) / static_cast<real>( n[v] - 1 );
               samples.push_back( SurfaceSample{ b->pointFromBFtoWF( local ), nWorld } );
            }
      }
   }
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Surface samples of a capsule for DistanceMap queries (world coordinates).
 *
 * Rings around the cylindrical part (axis = body x) over its overlap with the region [lo, hi]
 * (the mesh's bounding box), ring points outside the region dropped, plus evenly spread points
 * on the two hemispherical caps (at most 4096, dropped outside the region as well).
 */
inline void MaxContacts::distanceMapSamples( CapsuleID c, real spacing, const Vec3& lo, const Vec3& hi, std::vector<SurfaceSample>& samples )
{
   const real r( c->getRadius() ), half( real(0.5) * c->getLength() );
   const real pi( real(3.14159265358979323846) );
   Vec3 rlo, rhi;
   bodyFrameRegion( c, lo, hi, rlo, rhi );
   if( rlo[0] > half + r || rhi[0] < -half - r || rlo[1] > r || rhi[1] < -r || rlo[2] > r || rhi[2] < -r )
      return;
   const auto inRegion = [&rlo, &rhi]( const Vec3& q ) {
      return q[1] >= rlo[1] && q[1] <= rhi[1] && q[2] >= rlo[2] && q[2] <= rhi[2];
   };

   const real xa( std::max( -half, rlo[0] ) ), xz( std::min( half, rhi[0] ) );
   if( xa <= xz ) {
      const int nAxial( std::min( 101, std::max( 2, static_cast<int>( std::ceil( ( xz - xa ) / spacing ) ) + 1 ) ) );
      const int nCirc ( std::min( 1024, std::max( 6, static_cast<int>( std::ceil( real(2) * pi * r / spacing ) ) ) ) );
      for( int i = 0; i < nAxial; ++i ) {
         const real x( xa + ( xz - xa ) * static_cast<real>( i ) / static_cast<real>( nAxial - 1 ) );
         for( int j = 0; j < nCirc; ++j ) {
            const real phi( real(2) * pi * static_cast<real>( j ) / static_cast<real>( nCirc ) );
            const Vec3 q( x, r * std::cos( phi ), r * std::sin( phi ) );
            if( inRegion( q ) )
               samples.push_back( SurfaceSample{ c->pointFromBFtoWF( q ), c->vectorFromBFtoWF( Vec3( 0, std::cos( phi ), std::sin( phi ) ) ) } );
         }
      }
   }

   const real area( real(4) * pi * r * r );
   const size_t n( std::min<size_t>( 4096, std::max<size_t>( 12, static_cast<size_t>( std::ceil( area / ( spacing * spacing ) ) ) ) ) );
   std::vector<Vec3> dirs;
   fibonacciSphere( n, dirs );
   for( const Vec3& d : dirs ) {
      // The lattice has z as its polar axis; the capsule axis is x: the hemisphere d[0] >= 0
      // belongs to the +x cap, the other to the -x cap.
      const real x( d[0] >= real(0) ? half : -half );
      const Vec3 q( Vec3( x, real(0), real(0) ) + r * d );
      if( q[0] >= rlo[0] && q[0] <= rhi[0] && inRegion( q ) )
         samples.push_back( SurfaceSample{ c->pointFromBFtoWF( q ), c->vectorFromBFtoWF( d ) } );
   }
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Surface samples of a cylinder for DistanceMap queries (world coordinates).
 *
 * Rings around the wall (axis = body x) over its overlap with the region [lo, hi] (the mesh's
 * bounding box) including the rims, plus concentric rings and the centre on each end cap that
 * lies in the region, only at radii the region reaches; points outside the region are dropped.
 */
inline void MaxContacts::distanceMapSamples( CylinderID c, real spacing, const Vec3& lo, const Vec3& hi, std::vector<SurfaceSample>& samples )
{
   const real r( c->getRadius() ), half( real(0.5) * c->getLength() );
   const real pi( real(3.14159265358979323846) );
   Vec3 rlo, rhi;
   bodyFrameRegion( c, lo, hi, rlo, rhi );
   if( rlo[0] > half || rhi[0] < -half || rlo[1] > r || rhi[1] < -r || rlo[2] > r || rhi[2] < -r )
      return;
   const auto inRegion = [&rlo, &rhi]( const Vec3& q ) {
      return q[1] >= rlo[1] && q[1] <= rhi[1] && q[2] >= rlo[2] && q[2] <= rhi[2];
   };

   const real xa( std::max( -half, rlo[0] ) ), xz( std::min( half, rhi[0] ) );
   const int  nAxial( std::min( 101, std::max( 2, static_cast<int>( std::ceil( ( xz - xa ) / spacing ) ) + 1 ) ) );
   const int  nCirc ( std::min( 1024, std::max( 6, static_cast<int>( std::ceil( real(2) * pi * r / spacing ) ) ) ) );
   for( int i = 0; i < nAxial; ++i ) {
      const real x( xa + ( xz - xa ) * static_cast<real>( i ) / static_cast<real>( nAxial - 1 ) );
      for( int j = 0; j < nCirc; ++j ) {
         const real phi( real(2) * pi * static_cast<real>( j ) / static_cast<real>( nCirc ) );
         const Vec3 q( x, r * std::cos( phi ), r * std::sin( phi ) );
         if( inRegion( q ) )
            samples.push_back( SurfaceSample{ c->pointFromBFtoWF( q ), c->vectorFromBFtoWF( Vec3( 0, std::cos( phi ), std::sin( phi ) ) ) } );
      }
   }

   // Radii of the cap discs that the region reaches: between the nearest and the farthest
   // point of the region's (y, z) box from the axis.
   const auto axisDistance = [&rlo, &rhi]( bool farthest ) {
      real d2( 0 );
      for( int k = 1; k < 3; ++k ) {
         const real near( ( rlo[k] > real(0) ) ? rlo[k] : ( rhi[k] < real(0) ) ? -rhi[k] : real(0) );
         const real far ( std::max( std::fabs( rlo[k] ), std::fabs( rhi[k] ) ) );
         const real d( farthest ? far : near );
         d2 += d * d;
      }
      return std::sqrt( d2 );
   };
   const real rhoMin( axisDistance( false ) ), rhoMax( std::min( r, axisDistance( true ) ) );
   const int  nRings( std::min( 512, std::max( 1, static_cast<int>( std::ceil( r / spacing ) ) ) ) );
   for( int side = -1; side <= 1; side += 2 ) {
      const real x( side * half );
      if( x < rlo[0] || x > rhi[0] )
         continue;   // this cap lies outside the region
      const Vec3 capNormal( c->vectorFromBFtoWF( Vec3( static_cast<real>( side ), real(0), real(0) ) ) );
      if( rhoMin <= real(0) )
         samples.push_back( SurfaceSample{ c->pointFromBFtoWF( Vec3( x, real(0), real(0) ) ), capNormal } );
      for( int k = 1; k < nRings; ++k ) {
         const real rho( r * static_cast<real>( k ) / static_cast<real>( nRings ) );
         if( rho < rhoMin - spacing || rho > rhoMax + spacing )
            continue;
         const int m( std::min( 1024, std::max( 6, static_cast<int>( std::ceil( real(2) * pi * rho / spacing ) ) ) ) );
         for( int j = 0; j < m; ++j ) {
            const real phi( real(2) * pi * static_cast<real>( j ) / static_cast<real>( m ) );
            const Vec3 q( x, rho * std::cos( phi ), rho * std::sin( phi ) );
            if( inRegion( q ) )
               samples.push_back( SurfaceSample{ c->pointFromBFtoWF( q ), capNormal } );
         }
      }
   }
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Surface samples of an ellipsoid for DistanceMap queries (world coordinates).
 *
 * Evenly spread unit-sphere directions scaled by the semi-axes, at about the given spacing
 * relative to the mean radius (at least 12, at most 400).
 */
inline void MaxContacts::distanceMapSamples( EllipsoidID e, real spacing, const Vec3&, const Vec3&, std::vector<SurfaceSample>& samples )
{
   const Vec3 a( e->getRadius() );
   const real mean( ( a[0] + a[1] + a[2] ) / real(3) );
   const real area( real(4) * real(3.14159265358979323846) * mean * mean );
   const size_t n( std::min<size_t>( 400, std::max<size_t>( 12, static_cast<size_t>( std::ceil( area / ( spacing * spacing ) ) ) ) ) );
   std::vector<Vec3> dirs;
   fibonacciSphere( n, dirs );
   for( const Vec3& d : dirs ) {
      // Surface normal of the ellipsoid at the point (a d0, b d1, c d2): (d0 / a, d1 / b, d2 / c).
      const Vec3 n( e->vectorFromBFtoWF( Vec3( d[0] / a[0], d[1] / a[1], d[2] / a[2] ).getNormalized() ) );
      samples.push_back( SurfaceSample{ e->pointFromBFtoWF( Vec3( a[0] * d[0], a[1] * d[1], a[2] * d[2] ) ), n } );
   }
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief DistanceMap-based contact generation between a primitive and a triangle mesh.
 *
 * \param geom The primitive (sphere, box, capsule, cylinder or ellipsoid).
 * \param mesh The triangle mesh with DistanceMap acceleration.
 * \param contacts Contact container for the generated contacts.
 * \return \a true if contacts were generated.
 *
 * The part of the primitive's surface inside the mesh's bounding box is sampled at about twice
 * the grid spacing (distanceMapSamples());
 * every sample is transformed into the mesh frame and looked up in the DistanceMap, and the
 * samples within pe::contactThreshold become candidates with the mesh's interpolated normal and
 * the surface point along it. The primitive's support point against the mesh normal at its
 * centre is added as a sample (while the centre is outside the mesh), so that the deepest point
 * of a smooth primitive on a locally flat mesh region is exact rather than limited by the
 * sampling. Since only the overlap with the mesh's bounding box is sampled, the pitch stays at
 * twice the grid spacing whatever the size of the primitive, and the sample count is bounded by
 * the mesh's resolution. Samples deep inside the mesh get the
 * nearest-surface normal, like every signed-distance method. The manifold is built by
 * emitDistanceMapContacts() with 2.5 sample pitches as link radius. Contacts are
 * created as (primitive, mesh) with the normal pointing from the mesh towards the primitive.
 * DistanceMap pairs emit hard contacts only (no lubrication contacts).
 */
template< typename Type, typename CC >
bool MaxContacts::collideTMeshWithDistanceMap( Type geom, TriangleMeshID mesh, CC& contacts )
{
#ifdef PE_USE_CGAL
   if( !mesh->hasDistanceMap() )
      return false;
   const DistanceMap* distMap( mesh->getDistanceMap() );
   if( distMap == nullptr )
      return false;

   try {
      const real spacing( real(2) * distMap->getSpacing() );

      // Only the part of the primitive inside the mesh's bounding box (inflated by the
      // threshold) can touch: the samplers restrict themselves to it, so the pitch is the grid
      // based spacing whatever the size of the primitive, and samples outside it are rejected
      // below before the transform and the interpolation. For a map that is inverted for a
      // domain boundary the contact region is the outside of the surface; the box of such a
      // mesh is the box of the map's grid (TriangleMesh::widenBoundingBoxForDistanceMap()), so
      // points that have passed through the wall are kept as far as the grid reaches.
      const RigidBody::AABB& mbb( mesh->getAABB() );
      const Vec3 mlo( mbb[0] - contactThreshold, mbb[1] - contactThreshold, mbb[2] - contactThreshold );
      const Vec3 mhi( mbb[3] + contactThreshold, mbb[4] + contactThreshold, mbb[5] + contactThreshold );

      std::vector<SurfaceSample> samples;
      distanceMapSamples( geom, spacing, mlo, mhi, samples );

      // Deepest point of the primitive against the mesh surface facing its centre: the support
      // point against the mesh's outward normal there. Only meaningful while the centre is
      // outside the mesh (inside, -n points away from the nearest surface and the sample lands
      // against the opposite wall). A centre outside the grid (a primitive taller than the grid
      // padding) is clamped into the interpolation domain, which keeps the normal of the
      // nearest mesh region.
      {
         Vec3 centre( mesh->pointFromWFtoBF( geom->getPosition() ) );
         const Vec3 lo( distMap->getOrigin() );
         const real h( distMap->getSpacing() );
         const int  dims[3] = { distMap->getNx(), distMap->getNy(), distMap->getNz() };
         for( int k = 0; k < 3; ++k )
            centre[k] = std::max( lo[k], std::min( centre[k], lo[k] + static_cast<real>( dims[k] - 2 ) * h ) );
         const real d( distMap->interpolateDistance( centre[0], centre[1], centre[2] ) );
         if( d > real(0) && d < real(1e5) ) {
            Vec3 n( mesh->vectorFromBFtoWF( distMap->interpolateNormal( centre[0], centre[1], centre[2] ) ) );
            if( n.sqrLength() > real(0.25) ) {
               n.normalize();
               samples.push_back( SurfaceSample{ geom->support( -n ), -n } );
            }
         }
      }

      std::vector<DistanceMapCandidate> candidates;
      candidates.reserve( samples.size() / 4 + 8 );
      for( const SurfaceSample& sample : samples ) {
         const Vec3& p( sample.pos );
         if( p[0] < mlo[0] || p[0] > mhi[0] || p[1] < mlo[1] || p[1] > mhi[1] || p[2] < mlo[2] || p[2] > mhi[2] )
            continue;
         const Vec3 local( mesh->pointFromWFtoBF( p ) );
         const real distance( distMap->interpolateDistance( local[0], local[1], local[2] ) );
         if( distance > real(1e5) )   // outside the grid
            continue;
         if( distance >= contactThreshold )
            continue;
         // Interpolated normals of nodes that disagree (across a medial axis, at a concave edge)
         // blend to a short vector: rejected rather than normalised into noise.
         Vec3 worldNormal( mesh->vectorFromBFtoWF( distMap->interpolateNormal( local[0], local[1], local[2] ) ) );
         if( worldNormal.sqrLength() < real(0.25) )
            continue;
         worldNormal.normalize();
         // Contact point on the mesh surface along the normal (the blended surface point of the
         // DistanceMap can lie off the surface in the same regions).
         const Vec3 worldContact( p - distance * worldNormal );
         candidates.push_back( DistanceMapCandidate( p, worldNormal, std::max( real(0), -distance ), worldContact,
                                                     worldNormal, sample.normal ) );
      }

      pe_LOG_DEBUG_SECTION( log ) {
         log << "DistanceMap primitive-mesh: " << samples.size() << " samples, " << candidates.size() << " candidates\n";
      }
      // Link radius: 2.5 sample pitches.
      return emitDistanceMapContacts( geom, mesh, candidates, real(2.5) * spacing, contacts ) > 0;
   }
   catch( const std::exception& e ) {
      pe_LOG_DEBUG_SECTION( log ) {
         log << "      DistanceMap primitive-mesh collision detection failed: " << e.what();
      }
   }
   return false;
#else
   (void)geom; (void)mesh; (void)contacts;
   return false;
#endif
}
//*************************************************************************************************


//*************************************************************************************************
/*!\brief DistanceMap-based plane-mesh collision detection.
 *
 * \param plane The plane for collision detection.
 * \param mesh The triangle mesh with DistanceMap acceleration.
 * \param contacts Contact container for generated contacts.
 * \return True if collision detected and contacts generated, false otherwise.
 *
 * This function uses DistanceMap acceleration to efficiently detect collisions between a plane
 * and a triangle mesh. It samples points on the plane surface in the region where the mesh's
 * AABB projects onto the plane, then queries the DistanceMap for penetration information.
 * Contact candidates are clustered to generate a stable contact manifold.
 */
template< typename CC >  // Type of the contact container
bool MaxContacts::collidePlaneTMeshWithDistanceMap( PlaneID plane, TriangleMeshID mesh, CC& contacts )
{
   // Configuration: Enable/disable clustering for DistanceMap plane collision

#ifdef PE_USE_CGAL
   // Check if mesh has DistanceMap acceleration
   if (!mesh->hasDistanceMap()) {
      pe_LOG_DEBUG_SECTION( log ) {
         log << "Mesh " << mesh->getID() << " does not have DistanceMap available.\n";
      }
      return false; // No DistanceMap available
   } else {
      pe_LOG_DEBUG_SECTION( log ) {
         log << "Mesh " << mesh->getID() << " has DistanceMap available.\n";
      }
   }

   const DistanceMap* distMap = mesh->getDistanceMap();
   if (!distMap) {
      pe_LOG_DEBUG_SECTION( log ) {
         log << "DEBUG: DistanceMap pointer is null, returning false\n";
      }
      return false;
   }

   pe_LOG_DEBUG_SECTION( log ) {
      log << "DEBUG: DistanceMap pointer is valid, proceeding with collision detection\n";
   }

   try {
      // Phase 1: AABB-Plane Proximity Check
      const auto& meshAABB = mesh->getAABB();

      pe_LOG_DEBUG_SECTION( log ) {
         log << "DEBUG: Mesh AABB bounds: [" << meshAABB[0] << ", " << meshAABB[1] << ", " << meshAABB[2]
             << "] to [" << meshAABB[3] << ", " << meshAABB[4] << ", " << meshAABB[5] << "]\n";
         log << "DEBUG: Mesh position: " << mesh->getPosition() << "\n";
         log << "DEBUG: Plane normal: " << plane->getNormal() << ", displacement: " << plane->getDisplacement() << "\n";
      }

      // Calculate maximum distance (closest approach) from AABB to plane by checking all 8 corners
      real maxDistance = std::numeric_limits<real>::lowest();

      // Check all 8 AABB corners
      Vec3 corners[8] = {
         Vec3(meshAABB[0], meshAABB[1], meshAABB[2]), // min corner
         Vec3(meshAABB[3], meshAABB[1], meshAABB[2]),
         Vec3(meshAABB[0], meshAABB[4], meshAABB[2]),
         Vec3(meshAABB[0], meshAABB[1], meshAABB[5]),
         Vec3(meshAABB[3], meshAABB[4], meshAABB[2]),
         Vec3(meshAABB[3], meshAABB[1], meshAABB[5]),
         Vec3(meshAABB[0], meshAABB[4], meshAABB[5]),
         Vec3(meshAABB[3], meshAABB[4], meshAABB[5])  // max corner
      };

      pe_LOG_DEBUG_SECTION( log ) {
         log << "DEBUG: AABB corner distances to plane:\n";
      }

      for (int i = 0; i < 8; ++i) {
         real distance = plane->getDepth(corners[i]);
         pe_LOG_DEBUG_SECTION( log ) {
            log << "  Corner " << i << ": " << corners[i] << " -> distance = " << distance << "\n";
         }
         maxDistance = std::max(maxDistance, distance);
      }

      pe_LOG_DEBUG_SECTION( log ) {
         log << "DEBUG: Maximum AABB distance to plane (closest approach): " << maxDistance << "\n";
         log << "DEBUG: contactThreshold: " << contactThreshold << "\n";
      }

      // Early exit if AABB is too far from plane
      if (maxDistance < -contactThreshold) {
         pe_LOG_DEBUG_SECTION( log ) {
            log << "DEBUG: AABB too far from plane (maxDistance=" << maxDistance
                << " < -contactThreshold=" << -contactThreshold << "), returning false\n";
         }
         return false; // No collision possible
      }

      pe_LOG_DEBUG_SECTION( log ) {
         log << "DEBUG: AABB proximity check passed (maxDistance=" << maxDistance << ")\n";
      }

      pe_LOG_DEBUG_SECTION( log ) {
         log << "DistanceMap plane collision: AABB maximum distance to plane = " << maxDistance << "\n";
      }

      // Phase 2: AABB Projection onto Plane Surface
      // Project all 8 AABB corners onto the plane to determine sampling region
      std::vector<Vec3> projectedCorners;
      projectedCorners.reserve(8);

      for (int i = 0; i < 8; ++i) {
         real depth = plane->getDepth(corners[i]);
         Vec3 projectedPoint = corners[i] - depth * plane->getNormal();
         projectedCorners.push_back(projectedPoint);
      }

      // Create orthonormal tangent vectors for the plane
      Vec3 planeNormal = plane->getNormal();
      Vec3 planeU, planeV;

      // Choose first tangent vector perpendicular to normal
      if (std::abs(planeNormal[0]) < 0.9) {
         planeU = planeNormal % Vec3(1.0, 0.0, 0.0);
      } else {
         planeU = planeNormal % Vec3(0.0, 1.0, 0.0);
      }
      planeU = planeU.getNormalized();
      planeV = planeNormal % planeU;
      planeV = planeV.getNormalized();

      // Find 2D bounding box in plane's tangent space
      real minU = std::numeric_limits<real>::max();
      real maxU = -std::numeric_limits<real>::max();
      real minV = std::numeric_limits<real>::max();
      real maxV = -std::numeric_limits<real>::max();

      // Get a reference point on the plane surface
      // For a plane ax + by + cz = d with normalized normal n, a point on the plane is p = d * n
      Vec3 planeOrigin = plane->getDisplacement() * planeNormal;

      for (const Vec3& projected : projectedCorners) {
         Vec3 relative = projected - planeOrigin;
         real u = trans(relative) * planeU;
         real v = trans(relative) * planeV;
         minU = std::min(minU, u); maxU = std::max(maxU, u);
         minV = std::min(minV, v); maxV = std::max(maxV, v);
      }

      pe_LOG_DEBUG_SECTION( log ) {
         log << "Projected AABB bounds: U=[" << minU << ", " << maxU << "], V=[" << minV << ", " << maxV << "]\n";
      }

      // Phase 3: Adaptive Grid Sampling in Projected Region
      real projectedWidth = maxU - minU;
      real projectedHeight = maxV - minV;
      real samplingSpacing = 2.0 * distMap->getSpacing(); // Adaptive to DistanceMap resolution

      int samplesU = static_cast<int>(std::ceil(projectedWidth / samplingSpacing)) + 1;
      int samplesV = static_cast<int>(std::ceil(projectedHeight / samplingSpacing)) + 1;

      // Limit maximum samples for performance
      samplesU = std::min(samplesU, 25);
      samplesV = std::min(samplesV, 25);

      pe_LOG_DEBUG_SECTION( log ) {
         log << "Sampling grid: " << samplesU << " x " << samplesV << " = " << (samplesU * samplesV) << " points\n";
      }

      // Contact candidate structure for plane contacts
      struct PlaneContactCandidate {
         Vec3 planePoint;        // Sample point on plane (world coordinates)
         Vec3 worldNormal;       // Contact normal from DistanceMap
         real penetration;       // Penetration depth (positive = penetrating)
         Vec3 contactPoint;      // Closest surface point on mesh

         PlaneContactCandidate(const Vec3& plane, const Vec3& normal, real pen, const Vec3& contact)
            : planePoint(plane), worldNormal(normal), penetration(pen), contactPoint(contact) {}
      };

      std::vector<PlaneContactCandidate> candidates;
      candidates.reserve(samplesU * samplesV);

      // Generate grid samples and query DistanceMap
      for (int i = 0; i < samplesU; ++i) {
         for (int j = 0; j < samplesV; ++j) {
            real u = minU + i * (projectedWidth / std::max(1, samplesU - 1));
            real v = minV + j * (projectedHeight / std::max(1, samplesV - 1));

            // Convert (u,v) back to world coordinates on plane
            Vec3 planeSamplePoint = planeOrigin + u * planeU + v * planeV;

            // Transform plane point to mesh local coordinates for DistanceMap query
            Vec3 localPoint = mesh->pointFromWFtoBF(planeSamplePoint);

            // Query signed distance
            real distance = distMap->interpolateDistance(localPoint[0], localPoint[1], localPoint[2]);

            // Check for penetration (negative distance = inside mesh)
            if (distance < contactThreshold) {
               // Get contact geometry
               Vec3 surfaceNormal = distMap->interpolateNormal(localPoint[0], localPoint[1], localPoint[2]);
               Vec3 contactPointLocal = distMap->interpolateContactPoint(localPoint[0], localPoint[1], localPoint[2]);

               // Transform back to world coordinates
               Vec3 worldNormal = mesh->vectorFromBFtoWF(surfaceNormal);
               Vec3 worldContactPoint = mesh->pointFromBFtoWF(contactPointLocal);

               // Create candidate
               real penetration = -distance; // Positive penetration
               candidates.emplace_back(planeSamplePoint, worldNormal, penetration, worldContactPoint);
            }
         }
      }

      if (candidates.empty()) {
         pe_LOG_DEBUG_SECTION( log ) {
            log << "No penetrating contacts found in DistanceMap plane collision\n";
         }
         return false; // No penetrating contacts found
      }

      pe_LOG_DEBUG_SECTION( log ) {
         log << "Found " << candidates.size() << " contact candidates\n";
      }

      // Phase 4: Contact Generation (Configurable Clustering)
      size_t contactsGenerated = 0;

      // Contact manifold through the shared connectivity clustering (emitDistanceMapContacts):
      // a mesh resting on the plane gives one patch with its outline points instead of every
      // sample. Contacts are (mesh, plane) with the plane normal (body 2 to body 1); the point
      // lies midway between the mesh surface point and its projection onto the plane and the
      // distance is the depth of the mesh surface point below the plane.
      std::vector<DistanceMapCandidate> patchCandidates;
      patchCandidates.reserve( candidates.size() );
      for( const PlaneContactCandidate& candidate : candidates ) {
         const real meshDepth( plane->getDepth( candidate.contactPoint ) );
         const Vec3 projectedMeshPoint( candidate.contactPoint - meshDepth * plane->getNormal() );
         // Field normal: the mesh's outward normal at the sample; body normal: the plane's, the
         // face that presses against the mesh. Boundary samples that the field attributes to a
         // side face are re-attributed by emitDistanceMapContacts().
         patchCandidates.push_back( DistanceMapCandidate( candidate.planePoint, plane->getNormal(), meshDepth,
                                                          real(0.5) * ( candidate.contactPoint + projectedMeshPoint ),
                                                          candidate.worldNormal, plane->getNormal() ) );
      }
      contactsGenerated = emitDistanceMapContacts( mesh, plane, patchCandidates, real(2.5) * samplingSpacing, contacts );

      return contactsGenerated > 0;

   } catch (const std::exception& e) {
      pe_LOG_WARNING_SECTION( log ) {
         log << "DistanceMap plane collision failed: " << e.what() << "\n";
         log << "DEBUG: Exception caught, returning false\n";
      }
      return false;
   }

#endif
   return false; // DistanceMap plane collision not available

}
//*************************************************************************************************


} // namespace fine

} // namespace detection

} // namespace pe

#endif
