//=================================================================================================
/*!
 *  \file pe/interface/coupling/Types.h
 *  \brief Value types of the typed C++ coupling API (pe::coupling)
 *
 *  Copyright (C) 2026 Raphael Münster
 *
 *  This file is part of pe.
 *
 *  pe is free software: you can redistribute it and/or modify it under the terms of the GNU
 *  General Public License as published by the Free Software Foundation, either version 3 of the
 *  License, or (at your option) any later version.
 *
 *  pe is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even
 *  the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU
 *  General Public License for more details.
 *
 *  You should have received a copy of the GNU General Public License along with pe. If not,
 *  see <http://www.gnu.org/licenses/>.
 *
 *  The coupling API headers (pe/interface/coupling/) include C++ standard library headers only.
 *  They define no macros except their include guards and PE_COUPLING_API (Export.h, symbol
 *  visibility, independent of every pe header) and nothing outside namespace pe::coupling, so
 *  a CFD code can include them in any translation unit, including one that also includes
 *  <mpi.h>. All pe types stay in the implementation (src/interface/coupling/).
 *
 *  Conventions used by every function of the API:
 *  - Units: pe is unit-agnostic. All quantities are expressed in one consistent unit system
 *    chosen by the caller (e.g. SI: m, kg, s, N, N m).
 *  - Vectors are Cartesian (x, y, z) in the global frame.
 *  - Quaternions are stored in the order (r, i, j, k), i.e. the real part first, and are
 *    unit quaternions that rotate body-frame vectors into the global frame.
 *  - Bodies are identified by pe's 64-bit system id (BodyId), which is assigned by pe when a
 *    body is created and never changes (see BodyId for when an id can be issued again).
 */
//=================================================================================================

#ifndef _PE_INTERFACE_COUPLING_TYPES_H_
#define _PE_INTERFACE_COUPLING_TYPES_H_


//*************************************************************************************************
// Includes
//*************************************************************************************************

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>


namespace pe {

namespace coupling {

//=================================================================================================
//
//  TYPE DEFINITIONS
//
//=================================================================================================

//*************************************************************************************************
/*!\brief Identity of a rigid body: pe's 64-bit system id.
 * \ingroup coupling
 *
 * The system id is assigned by pe when a body is created (by this API or by any native pe
 * call) and is stable for the lifetime of the body. Ids are not reused within one process,
 * with one exception: pe's binary checkpoint reader (a native reload of the world) destroys
 * all bodies and restores pe's id counters, after which earlier ids can be issued again; an
 * Engine must be recreated after such a reload, and Engine::acknowledgeWorldReload() called. A world rebuilt in a fresh process by the same
 * sequence of creation calls gets the same ids, which is what makes the coupling checkpoints
 * restorable (see Engine::readCheckpoint()).
 */
typedef std::uint64_t  BodyId;
//*************************************************************************************************


//*************************************************************************************************
/*!\brief The "no body" value of BodyId.
 * \ingroup coupling
 *
 * Returned by the point classification for a point that lies in no body. pe never assigns this
 * value to a body (its id generator throws before reaching it).
 */
inline constexpr BodyId noBody = std::numeric_limits<BodyId>::max();
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Handle of a material, the index of the material in pe's global material table.
 * \ingroup coupling
 */
typedef std::size_t  MaterialId;
//*************************************************************************************************


//*************************************************************************************************
/*!\brief A Cartesian 3-vector (x, y, z) in the global frame.
 * \ingroup coupling
 */
typedef std::array<double,3>  Vec3d;
//*************************************************************************************************


//*************************************************************************************************
/*!\brief A unit quaternion in the order (r, i, j, k), real part first.
 * \ingroup coupling
 */
typedef std::array<double,4>  Quatd;
//*************************************************************************************************




//=================================================================================================
//
//  ENUMERATIONS
//
//=================================================================================================

//*************************************************************************************************
/*!\brief The geometric kind of a rigid body.
 * \ingroup coupling
 */
enum class ShapeKind {
   sphere,        //!< pe::Sphere (also hollow spheres).
   capsule,       //!< pe::Capsule.
   ellipsoid,     //!< pe::Ellipsoid.
   box,           //!< pe::Box.
   cylinder,      //!< pe::Cylinder.
   triangleMesh,  //!< pe::TriangleMesh.
   plane,         //!< pe::Plane (infinite).
   innerCylinder, //!< pe::InnerCylinder: a closed cylindrical container, bodies live inside.
   other          //!< Anything else: unions, inner meshes.
};
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Which bodies an enumeration (Engine::bodyIds(), Engine::states()) returns.
 * \ingroup coupling
 *
 * Bodies are returned in pe's storage order. That order is not stable when bodies are removed
 * (pe swaps the last body into the gap), so use the BodyId, not the position in the list, to
 * identify a body across steps.
 */
enum class Selection {
   movable,       //!< Local bodies that are finite and not fixed: the particles.
   all,           //!< All local bodies, including fixed bodies and planes.
   shadowCopies   //!< Shadow copies of bodies owned by another MPI process (empty without MPI).
};
//*************************************************************************************************


//*************************************************************************************************
/*!\brief How a point classification query finds the bodies to test.
 * \ingroup coupling
 *
 * Both methods apply the same containment test and the same ownership rule, so they return
 * the same owners as long as the spatial index is current (see Engine::refreshSpatialIndex()).
 */
enum class QueryMethod {
   exhaustive,    //!< Test every local body and every shadow copy: O(number of bodies) per point.
   spatialIndex   //!< Test only the candidates pe's hash grid files near the point.
};
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Who applies a body force (gravity, buoyancy) with the compiled constraint solver.
 * \ingroup coupling
 */
enum class BodyForce {
   appliedBySolver,  //!< pe's solver applies it; the load handed to pe must not contain it.
   appliedByDriver,  //!< The solver does not apply it; the CFD driver must include it in the load.
   unknown           //!< The solver does not declare its semantics; nobody classified it.
};
//*************************************************************************************************


//*************************************************************************************************
/*!\brief A world setting whose availability depends on the compiled constraint solver.
 * \ingroup coupling
 *
 * Query availability with pe::coupling::isSupported(); a setter of an unsupported setting
 * throws std::runtime_error naming the setting and the solver.
 */
enum class Setting {
   gravity,            //!< Engine::setGravity(): the solver must apply gravity itself.
   fluidDensity,       //!< Engine::setFluidDensity(): the solver must apply buoyancy itself.
   fluidViscosity,     //!< Engine::setFluidViscosity(): always available.
   errorReduction,     //!< Engine::setErrorReduction(): contact error reduction parameter.
   maxIterations,      //!< Engine::setMaxIterations(): contact solver iteration limit.
   contactRelaxation,  //!< Engine::setContactRelaxation(): contact solver relaxation.
   splitImpulse,       //!< Engine::setSplitImpulse() and Engine::splitImpulse().
   lubrication         //!< Engine::configureLubrication() with a model other than off: the
                       //!< solver must run pe's lubrication stage (configuring off always works).
};
//*************************************************************************************************


//*************************************************************************************************
/*!\brief The pairwise lubrication model of pe's lubrication add-on (Engine::configureLubrication()).
 * \ingroup coupling
 *
 * pe's add-on (pe/core/lubrication/, doc/technical-notes/lubrication-contacts.md) acts on
 * sphere-sphere and sphere-plane pairs whose surface gap lies in the lubrication band.
 */
enum class LubricationModel {
   off,            //!< No lubrication (the default; pe's results are those of a build without it).
   kroupaDeficit,  //!< The Kroupa et al. 2016 resistances minus their value at the activation gap:
                   //!< the sub-grid deficit for a resolved coupling (pe's modelKroupaDeficit).
   kroupa2016,     //!< The full Kroupa et al. 2016 resistance set (pe's modelKroupa2016).
   legacy          //!< pe's pre-2026 model: leading-order normal term, approach only (modelLegacy).
};
//*************************************************************************************************


//*************************************************************************************************
/*!\brief The time integration of the lubrication impulses within a pe step.
 * \ingroup coupling
 */
enum class LubricationScheme {
   semiImplicit,   //!< Exact integration of the stiff normal mode (pe's schemeSemiImplicit, default).
   explicitCapped  //!< Explicit, impulse capped at alphaImpulseCap (pe's schemeExplicitCapped).
};
//*************************************************************************************************


//*************************************************************************************************
/*!\brief The configuration of pe's lubrication add-on (Engine::configureLubrication()).
 * \ingroup coupling
 *
 * The defaults are pe's native defaults (SimulationConfig, pe/core/lubrication/Params.cpp) with
 * the model off. The dynamic viscosity is not part of it: the add-on uses the one of
 * Engine::setFluidViscosity(). Lengths are in the units of the body positions; a_ref is the
 * reference radius of a pair (the harmonic mean of two sphere radii, the sphere's radius
 * against a plane).
 *
 * The outer cutoff (the surface gap below which a pair is lubricated) is
 * h_cut = cutoffFactor * a_ref, reduced to meshClampFactor * meshWidth if that is smaller and
 * both are positive; cutoffFactor = 0 selects the legacy absolute cutoff absoluteCutoff.
 * meshWidth is the width of the CFD mesh near the pairs: the resolved flow carries the
 * lubrication forces down to about that width, the add-on supplies the rest. One scalar for
 * the whole world (exact for a uniform mesh only).
 */
struct LubricationConfig
{
   LubricationModel  model = LubricationModel::off;               //!< The model.
   LubricationScheme scheme = LubricationScheme::semiImplicit;    //!< The integration scheme.
   double cutoffFactor    = 0.5;    //!< h_cut / a_ref; 0 selects absoluteCutoff (legacy).
   double absoluteCutoff  = 1e-2;   //!< The legacy absolute cutoff (cutoffFactor = 0), > 0.
   double meshWidth       = 0.0;    //!< The CFD mesh width (0: none).
   double meshClampFactor = 0.0;    //!< h_cut <= meshClampFactor * meshWidth (0: no clamp);
                                    //!< with a model other than off a positive clamp needs a
                                    //!< positive meshWidth (with off it is not checked).
   double epsCritical     = 0.1;    //!< h_c / a_ref: the slip length and saturation gap.
   double minGap          = 1e-8;   //!< The numerical gap floor, > 0.
   double alphaImpulseCap = 1.0;    //!< Impulse cap factor (explicitCapped only), > 0.
   double lubricationBlendHalfWidth = 1e-3;  //!< Half-width of the lubrication blend band (an
                                             //!< absolute length; used when the fraction is 0).
   double lubricationBlendFraction  = 0.0;   //!< f > 0: the pair's blend half-width is f h_cut
                                             //!< (relative; 0 <= f <= 0.5), 0: the absolute one.
   double contactBlendHalfWidth     = 1e-9;  //!< Half-width of the hard-contact blend band.
   bool tangential       = true;    //!< Sliding (tangential) resistance.
   bool twisting         = true;    //!< Twisting resistance.
   bool slipCorrection   = true;    //!< Vinogradova slip correction f*.
   bool resistSeparation = true;    //!< Resist separation as well as approach.
   bool wallTerms        = true;    //!< Sphere-plane (wall) resistances.
   bool aabbInflation    = true;    //!< Pad the detection boxes by the lubrication band.
   bool cylinderWallTerms = false;  //!< Sphere-cylinder wall pairs: the lateral surfaces of
                                    //!< cylinder walls and inner cylinder walls, the wall
                                    //!< resistances with the curvature factor of the normal
                                    //!< term (off: no lubrication with cylinder walls).
};
//*************************************************************************************************




//=================================================================================================
//
//  STRUCTURES
//
//=================================================================================================

//*************************************************************************************************
/*!\brief The load the bodies exerted on a wall during the last Engine::advance().
 * \ingroup coupling
 *
 * The sum of the impulses the wall received in all pe steps of the last advance() (the final
 * impulses of the hard contacts with the wall and the lubrication impulses of the add-on's
 * pairs with the wall), divided by the advanced time: a time average over the coupling step.
 * The torques are about the wall's reference point, BodyState::position of the wall (a cylinder
 * wall's centre on its axis, a plane's anchor point normal * offset). Forces act ON the wall.
 * Fluid loads are not part of it (the wall is not coupled to a fluid by the layer).
 */
struct WallLoad
{
   Vec3d  force;              //!< Total force on the wall (contact + lubrication).
   Vec3d  torque;             //!< Total torque on the wall about its reference point.
   Vec3d  contactForce;       //!< Part of the hard contacts.
   Vec3d  contactTorque;      //!< Part of the hard contacts.
   Vec3d  lubricationForce;   //!< Part of the lubrication add-on.
   Vec3d  lubricationTorque;  //!< Part of the lubrication add-on.
   double time;               //!< The advanced time the impulses were divided by (0: none).
   bool   available;          //!< False (all zero) before the first advance() and after
                              //!< readCheckpoint() until the next advance().
};
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Snapshot of the state of one rigid body.
 * \ingroup coupling
 */
struct BodyState
{
   BodyId        id;               //!< pe system id.
   std::uint64_t userId;           //!< User id given at creation (pe's getID()).
   ShapeKind     shape;            //!< Geometric kind.
   Vec3d         position;         //!< Centre of mass (for a plane: its anchor point).
   Vec3d         linearVelocity;   //!< Linear velocity of the centre of mass.
   Vec3d         angularVelocity;  //!< Angular velocity in the global frame.
   Quatd         orientation;      //!< Orientation quaternion (r, i, j, k).
   double        mass;             //!< Mass as stored by pe.
   double        radius;           //!< Sphere radius; 0 for every other shape.
   double        volume;           //!< Volume enclosed by the surface (the displaced fluid
                                   //!< volume; a hollow sphere reports its full sphere) for
                                   //!< sphere, capsule, ellipsoid, box, cylinder and triangle
                                   //!< mesh; 0 where pe has none (plane, union, inner types).
   Vec3d         aabbMin;          //!< Lower corner of the axis-aligned bounding box.
   Vec3d         aabbMax;          //!< Upper corner of the axis-aligned bounding box.
   bool          fixed;            //!< Whether the body is fixed (infinite mass).
   bool          shadow;           //!< Whether this is a shadow copy of a remote body (MPI only).
   bool          wall;             //!< Whether the body is a wall: a plane, an inner cylinder, or
                                   //!< a cylinder created by Engine::createCylinderWall().
};
//*************************************************************************************************


//*************************************************************************************************
/*!\brief A dividing plane of a slab domain decomposition (Engine::decomposeSlabs()).
 * \ingroup coupling
 *
 * The plane through \a point with normal \a normal; its positive side is the closed half space
 * \f$ n \cdot (x - p) \ge 0 \f$. The normal need not be normalized but must not be zero.
 */
struct SlabPlane
{
   Vec3d point;   //!< A point on the plane.
   Vec3d normal;  //!< The normal (towards the positive side).
};
//*************************************************************************************************


//*************************************************************************************************
/*!\brief The coupling history of a body that the next Engine::applyLoads() relaxes against.
 * \ingroup coupling
 *
 * Two parts, both needed for a continuation that is bit for bit the one of a single process:
 * the Engine's previous raw load F_(n-1), T_(n-1) (the under-relaxation of applyLoads() blends
 * against it; absent before the first load: the first load is applied unrelaxed), and pe's
 * body-level fluid-force history (RigidBody::hasPrevFluidForce() and the force and torque of the
 * last RigidBody::applyFluidForces() call, which applyLoads() goes through with relaxation 1;
 * it still decides the sign of a zero). pe's MPI migration does not carry either part, so a
 * caller that runs pe on several processes reads the history of every body after
 * applyLoads() (Engine::loadHistory()) and restores it on the body's current owner before the
 * next one (Engine::setLoadHistory()).
 */
struct LoadHistory
{
   bool  hasPrevious = false;  //!< Whether the Engine has a previous load of the body.
   Vec3d previousForce{};      //!< F_(n-1) (raw, as added in the previous coupling step).
   Vec3d previousTorque{};     //!< T_(n-1).
   bool  hasFluid = false;     //!< pe's body-level history flag.
   Vec3d fluidForce{};         //!< pe's stored fluid force of the body.
   Vec3d fluidTorque{};        //!< pe's stored fluid torque of the body.
};
//*************************************************************************************************


//*************************************************************************************************
/*!\brief Kinematic state of a rigid body, as overridden by Engine::setKinematicState().
 * \ingroup coupling
 */
struct KinematicState
{
   Vec3d position;         //!< Centre of mass.
   Quatd orientation;      //!< Orientation quaternion (r, i, j, k), must be a unit quaternion.
   Vec3d linearVelocity;   //!< Linear velocity of the centre of mass.
   Vec3d angularVelocity;  //!< Angular velocity in the global frame.
};
//*************************************************************************************************

} // namespace coupling

} // namespace pe

#endif
