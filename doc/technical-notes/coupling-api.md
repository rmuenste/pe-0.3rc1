# The typed C++ coupling API (`pe::coupling`)

`pe::coupling` is the C++ interface through which a particle-resolved CFD code drives pe with
the fictitious boundary method (FBM). The CFD code asks which mesh points lie inside which rigid
body, imposes the rigid-body velocity there, integrates the hydrodynamic force and torque on
each body, hands them to pe and lets pe advance the bodies (contacts, gravity, buoyancy where
the solver owns them). The API covers exactly that loop, plus build information and
checkpoints. It was written for FEAT3 (C++), whose application-side wrapper
`FEAT::Control::RigidBody::PhysicsEngine` (`control/rigid_body/pe_world.cpp` in FEAT3) it
replaces, but nothing in it is FEAT3-specific.

Stage 1 (this state): serial-mode semantics, i.e. every CFD process holds the complete world
(pe built without MPI, or an MPI build on one process; on several processes see
[MPI builds](#mpi-builds)). Particle-resolved FBM only; there is no unresolved
Euler-Lagrange path.

## Files

| Where | What |
|---|---|
| `pe/interface/coupling/Types.h` | `BodyId`, `noBody`, `MaterialId`, `Vec3d`, `Quatd`, the enums `ShapeKind`, `Selection`, `QueryMethod`, `BodyForce`, `Setting`, the structs `BodyState`, `KinematicState` |
| `pe/interface/coupling/BuildInfo.h` | `BuildInfo`, `buildInfo()`, `isSupported( Setting )` |
| `pe/interface/coupling/Engine.h` | `class Engine` (includes the other headers) |
| `pe/interface/coupling/Export.h` | `PE_COUPLING_API`, the symbol-visibility attribute |
| `src/interface/coupling/Engine.cpp`, `BuildInfo.cpp` | Implementation, compiled into every pe library |
| `src/interface/coupling/SolverFeatures.h` | Internal: compile-time detection and dispatch of solver-dependent features |
| `src/interface/PointOwnership.h` | Internal: containment test, ownership rule and traversals, shared with `src/interface/object_queries.cpp` |
| `tests/interface/pe_coupling_*` | Tests, see [Tests](#tests) |

**The public headers include C++ standard library headers only**, declare nothing outside
`pe::coupling` and use no `using` at namespace scope. All pe types live behind a pimpl. The only
macros are the include guards and `PE_COUPLING_API` (`Export.h`), a documented exception: pe's
shared library is built with `-fvisibility=hidden`, so the API marks its own symbols
`visibility("default")` (GCC/Clang; empty elsewhere, where pe builds no shared library). It
depends on no pe header and not on `config.h`. A CFD code can therefore include `Engine.h` in
any translation unit, also one that includes `<mpi.h>`. That matters because pe's own headers,
in a build without MPI, define MPI stand-in types (`pe/core/MPI.h`) that clash with `<mpi.h>`;
with the old wrapper FEAT3 had to confine pe to a single translation unit for that reason. Link
against `pe::pe` (`pe_static` or `pe_shared`). The tests `pe-coupling-header-standalone-*`
compile each header with the bare compiler (no pe flags, no forced `config.h`, `-Werror`), alone
and after `<mpi.h>`; `pe-coupling-shared-smoke` links a coupling-only program against `libpe.so`.

## Minimal example

```cpp
#include <pe/interface/coupling/Engine.h>
namespace pc = pe::coupling;

const pc::BuildInfo info( pc::buildInfo() );
if( info.constraintSolver.find( "HardContactAndFluid" ) == std::string::npos )
   throw std::runtime_error( "pe must be built with HardContactAndFluid" );

pc::Engine engine;
engine.setGravity( { { 0.0, 0.0, -9.81 } } );
engine.setFluidDensity( 970.0 );
engine.setFluidViscosity( 0.373 );
engine.setSplitImpulse( true );
const pc::MaterialId particle( engine.createMaterial( "particle", 1120.0, 0.0, 0.25, 0.25 ) );
const pc::MaterialId wall( engine.createMaterial( "wall", 2500.0, 0.0, 0.25, 0.25 ) );
engine.createPlane( { { 0.0, 0.0, 1.0 } }, 0.0, wall );          // z = 0, fluid above
const pc::BodyId sphere( engine.createSphere( { { 0.0, 0.0, 0.1 } }, 0.0075, particle ) );

std::vector<pc::BodyState> bodies;
std::vector<pc::BodyId> owners( numDofs );
for( ... coupling steps ... ) {
   engine.states( pc::Selection::movable, bodies );               // rigid velocities to impose
   engine.refreshSpatialIndex();                                   // positions changed
   engine.classify( dofCoords, numDofs, owners.data(), pc::QueryMethod::spatialIndex );
   ... solve the flow, integrate force/torque per body, reduce them over all CFD processes ...
   for( const pc::BodyState& b : bodies )
      engine.addLoad( b.id, force[b.id], torque[b.id] );        // every body the flow acts on
   engine.applyLoads( 0.5, dt );                                   // under-relaxation 0.5
   engine.advance( dt, 1 );                                        // one pe step per CFD step
}
```

## Conventions

- **Units.** pe is unit-agnostic. All quantities are in one consistent unit system chosen by
  the caller (SI in FEAT3). pe never converts.
- **Vectors** are Cartesian `(x, y, z)` in the global frame, `std::array<double,3>`.
- **Quaternions** are `(r, i, j, k)`, real part first, unit length, rotating body-frame vectors
  into the global frame (pe's `Quat` order).
- **Planes.** `createPlane( n, d, ... )` creates the plane $\hat n \cdot x = d$. pe normalizes
  `n`; `d` is the offset along the *unit* normal. The normal points into the fluid; the
  half-space $\hat n \cdot x < d$ behind the plane is solid (pe's "inside", see
  [plane-conventions.md](plane-conventions.md)).
- **Identity.** A body is its pe system id (`BodyId = std::uint64_t`), assigned by pe at
  creation, stable for the life of the body, not reused in a process -- except after a native
  reload of the world by pe's binary checkpoint reader, which destroys all bodies and restores
  pe's id counters (recreate the Engine then). `noBody` (the maximum `uint64`) is never
  assigned. A world rebuilt in a fresh process by the same creation calls in the same order
  gets the same ids.
- **Precision.** The coupling API is supported and tested with pe built in double precision
  (pe's default, `pe/config/Precision.h`). Values are still checked after their conversion to `pe::real`, and
  `BuildInfo::realSize` / `realDigits` report the type, but no promise is made for float or
  long double builds.
- **Errors** are exceptions (`std::invalid_argument` for bad arguments, `std::runtime_error`
  for unsupported or unimplemented operations and bad checkpoints, `std::logic_error` for call
  order mistakes). The API writes nothing to stdout or stderr. It is not thread-safe. Each
  function validates and prepares everything that can throw (allocations, every value after
  its conversion to `pe::real`) before its first change, so what a throwing call leaves behind
  is, per operation:

  | Operation | World and Engine | Caller's buffers / stream |
  |---|---|---|
  | all not listed below | unchanged | unchanged (`bodyIds()`, `states()` replace the vector only on success) |
  | `refreshSpatialIndex()` | pe's guarantee: on an allocation failure the index can be incomplete (pe removes a body from its old cell before adding it to the new one) | - |
  | `createMaterial()` | API checks first; if one of pe's table allocations fails after pe registered the material, it stays (pe's guarantee) | - |
  | `createSphere()`, `createPlane()` | unchanged when the API's or pe's argument checks throw (both run before registration); if an allocation fails during pe's registration, pe's own guarantee applies (pe files the body with the coarse detector before adding it to the body storage) | - |
  | `owners()` | unchanged | `ids` may be cleared |
  | `classify()`, `containsPoints()` | unchanged | invalid arguments are found before the first result is written; an allocation failure later (spatial-index candidates per point, CGAL mesh predicates) can leave the results of earlier points written |
  | `advance()` | its checks are local and run before any collective and any step; a pe step that throws may leave bodies partially moved (pe gives no guarantee) | - |
  | `writeCheckpoint()` | never changed | text built in memory, written with one unformatted `write()`; on a stream failure the stream may hold a part |
  | `readCheckpoint()` | unchanged (everything validated before the first change; the commit cannot throw) | the stream may be consumed up to the error |
- **Inputs are checked against pe's preconditions** (`std::invalid_argument`), before pe sees
  them, so that in the supported double-precision build nothing that passes the API trips a pe
  assertion (each value is checked after its conversion to `pe::real`): finite vectors and
  material coefficients everywhere; quaternions unit within
  pe's own tolerance ($|r^2+i^2+j^2+k^2-1| <$ `Limits<real>::accuracy()`, 1e-8 for double, never
  normalized by the API, so restarts stay bitwise); plane normals whose squared length is a
  finite, normal (not subnormal) positive `real` (pe's normalization would otherwise overflow
  or underflow; a valid normal is handed to pe unchanged); spheres, and bodies moved by
  `setKinematicState()` or `readCheckpoint()`, that are representable at their position (the
  ends of the bounding box must be finite and strictly ordered around the centre in every
  coordinate, else the box overflows or collapses). The check is exact for spheres (pe's
  padded radius). For other bodies whose target orientation equals the current one it tests
  the current per-axis offsets of the box from the position at the target position: a body at
  its own pose (every pose of a checkpoint this build wrote, read back into the same world) is
  accepted; for a translated target the offsets come from world coordinates pe has already
  rounded, so a body whose half extent is about one unit in the last place of its coordinate
  can be refused at a target pe could represent (or accepted where its box collapses). For
  another orientation the target box is not known without moving the body, so an upper bound
  is tested (the distance from the position to the farthest corner of the current box): it
  never refuses a pose pe can represent (short of positions within a few body sizes of the
  largest `real`) -- so this build reads its own checkpoints -- but can accept a pose whose box
  collapses along one axis (a thin body turned so that its thin side faces a huge coordinate;
  pe asserts on it in Debug). Only the start and the target pose are checked: the override sets
  the position before the orientation (the FEAT3 wrapper's order, kept for bitwise
  equivalence), so pe also forms the box of the intermediate pose "target position, current
  orientation", which for a thin body can collapse although both checked poses are
  representable (pe asserts on it in Debug); error reduction in $[0, 1]$, contact relaxation positive, at least
  one solver iteration; accumulated loads that stay finite (`addLoad()` sums into a temporary
  and keeps the previous sum on overflow) and effective loads finite in `real`; query points
  finite and, for the spatial index, within the range the hash grid can index ($|x|$ up to
  $2^{d-2}$ times its smallest cell span, $d$ the bits of `size_t`: the grid converts
  $|x|$/span to `size_t`).

## Who owns gravity and buoyancy

The constraint solver is fixed when pe is built (`PE_CONSTRAINT_SOLVER`), and the solvers make
opposite decisions about body forces
([euler-lagrange-solver-conventions.md](euler-lagrange-solver-conventions.md)):

| Solver | Gravity | Buoyancy | The load handed to pe must ... |
|---|---|---|---|
| `HardContactAndFluid` (particle-resolved FBM) | `appliedBySolver` | `appliedBySolver`: $V(\rho_p-\rho_f)\,m^{-1}\,g\,\Delta t$ per step for spheres, capsules, cylinders, boxes, ellipsoids ($V$ the volume enclosed by the surface, $m$ the body's mass) | **not** contain the submerged weight or the hydrostatic pressure force |
| `HardContactSemiImplicitTimesteppingSolvers` | `appliedBySolver` | `appliedByDriver` | contain the buoyancy ($-\rho_f V g$) if it matters |
| `HardContactEulerLagrange` (pe's default) | `appliedByDriver` | `appliedByDriver` | contain the submerged weight $(m-\rho_f V)\,g$ with $m$ the body's mass and $V$ its displaced volume (`BodyState::mass`, `volume`); for a solid body this is $(\rho_p-\rho_f) V g$ |
| any solver without a declaration | `unknown` | `unknown` | (nobody classified it) |

For a solid body $m = \rho_p V$, so the increment is $(1-\rho_f/\rho_p)\,g\,\Delta t$; a hollow
sphere has the shell mass, so its increment is larger.

`BuildInfo::gravity` / `buoyancy` (enum `BodyForce`) report this for the linked library. They
come from the collision systems' explicit declarations `static constexpr bool appliesGravity` /
`appliesBuoyancy` (next to `hasLubricationStage`): behaviour cannot be detected from a type. A
solver that declares nothing is reported as `BodyForce::unknown`, not as "the driver applies
it", so a driver is never told to supply gravity for a solver nobody looked at; the refusal
message of `setGravity()` / `setFluidDensity()` says "the driver owns" only for a declared
`false`, and "does not declare" for an unknown solver. Note that
`HardContactAndFluid` applies *bare* gravity, without buoyancy, to every other shape (triangle
meshes, unions).

## Build information and settings

`buildInfo()` needs no engine and touches no pe singleton (callable before `MPI_Init`):
`mpi`, `constraintSolver` (the full `pe_CONSTRAINT_SOLVER` name), `gravity`, `buoyancy`,
`realSize` (`sizeof(pe::real)`), `realDigits` (its mantissa digits), `cgal`, `mobileInfinite`,
`sleepMode` (nonzero `PE_SLEEP_THRESHOLD`), `checkpointsSupported` (no sleep mode and
`realDigits` $\le 53$), `lubricationStage` (the solver runs pe's lubrication stage). A CFD code that needs a particular solver checks `constraintSolver`, as
FEAT3 does for `HardContactAndFluid`.

A world setting whose availability depends on the solver throws `std::runtime_error` naming
the setting and the solver when the solver lacks it; `isSupported( Setting )` asks beforehand:

| Setting / setter | Available when | Detection |
|---|---|---|
| `gravity` / `setGravity()` | gravity is `appliedBySolver` | declared `appliesGravity` |
| `fluidDensity` / `setFluidDensity()` | buoyancy is `appliedBySolver` | declared `appliesBuoyancy` |
| `fluidViscosity` / `setFluidViscosity()` | always (only lubrication models read it) | - |
| `errorReduction` / `setErrorReduction()` | `setErrorReductionParameter( real )` exists | `std::void_t` detector |
| `maxIterations` / `setMaxIterations()` | `setMaxIterations( size_t )` exists | detector |
| `contactRelaxation` / `setContactRelaxation()` | `setRelaxationParameter( real )` exists | detector |
| `splitImpulse` / `setSplitImpulse()`, `splitImpulse()` | `setSplitImpulse( bool )`, `getSplitImpulse()` exist | detector |
| `lubrication` / `configureLubrication()` with a model other than off | the solver runs the lubrication stage | declared `hasLubricationStage` (as pe's native setup) |

Under `HardContactEulerLagrange`, `setGravity()` and `setFluidDensity()` throw even for zero
values: a gravity set there would be silently ignored, which is exactly the trap of the table
above. `setFluidDensity()` also switches pe's liquid-solid mode on (`World::setLiquidSolid`), as
the FEAT3 wrapper did. All three solvers pe's tests build have the contact parameters and split
impulses.

**The contact relaxation acts only between processes.** pe applies `setRelaxationParameter()`
only to the velocity corrections exchanged between processes (`synchronizeVelocities()`, which
returns at once on one process), in all three solvers. On one process the value has no effect;
`pe-coupling-build-info*` pins that, `pe-coupling-mpi` shows its effect across a subdomain cut.

**Detection.** Every solver-dependent call goes through a dispatch *template* on the
collision-system or detector type (`SolverFeatures.h`, `PointOwnership.h`): only inside a
template is the discarded branch of `if constexpr` not instantiated, so a type without the
member really compiles (`pe-coupling-detection` checks that with stand-in types). This does not
make the whole library build under any solver: under `pe::response::FFDSolver`, for example,
`World.cpp` and the extern "C" interface do not build on master either.

## Engine lifetime

- `pc::Engine` is a handle on pe's process-wide world. It is not copyable or movable.
- **One Engine per process at a time.** The constructor throws `std::logic_error` when another
  Engine exists (a process-wide flag, the only global state of the API). After the first one is
  destroyed a new one may be created.
- The Engine does **not** own the bodies and does not reset the world: it works on whatever is
  in pe's world, including bodies created by native pe calls (`pe::createBox(...)`) or by an
  existing setup function (`pe/interface/setup/*.h`). Destroying the Engine leaves the world
  and its bodies alone. pe's materials are global as well.
- The Engine owns the coupling state: the loads added in the current coupling step, the
  previous load $F_{n-1}, T_{n-1}$ of every body that received one, and the triangle-mesh
  volume cache. **Replacing the handle forfeits the load history** (the next load of every body
  is applied unrelaxed) **and the cache.** What lives in the world survives: the marker "loads
  applied, step not advanced yet" is kept process-wide next to the one-Engine flag (set by
  `applyLoads()`, cleared by a successful `advance()` or `readCheckpoint()`), so a new handle
  still refuses a second `applyLoads()` and `writeCheckpoint()` until `advance()` has run (a
  successful `readCheckpoint()` is allowed: it replaces the velocities and clears the marker).
- **After a native reload of the world** (pe's binary checkpoint reader: it destroys the bodies
  and restores the id counters, so ids can be issued again, and an impulse applied before the
  reload is gone with the old bodies): create a new Engine (an old one would apply its id-keyed
  history and cache to other bodies) and call `acknowledgeWorldReload()`, which declares that
  the world stands at a coupling-step boundary: it clears the process-wide marker and that
  Engine's pending loads, load history and volume cache, and pe's body-level fluid-force
  history on every local body (bodies created by the reload start without it anyway; a body
  that survived, or was given a fluid force natively since, is reset to the same state, so the
  world matches the Engine's empty load history). It is never called implicitly;
  without it, a marker left by an interrupted step keeps refusing `applyLoads()` and
  `writeCheckpoint()` (advancing just to clear it would integrate a step without its load).
  Calling it while the world still holds an applied impulse would allow a second one.
- In MPI builds MPI must be initialized before the Engine is constructed.

## Creation

- `createMaterial( name, density, restitution, staticFriction, dynamicFriction )` creates a pe
  material (unique name). The parameters only pe's soft-contact solvers read are set to the
  values of the FEAT3 wrapper (Poisson 0.3, Young 2e6, stiffness 1e6, damping 1e3 / 2e3).
- `createSphere( centre, radius, material, userId = 0 )` creates a movable sphere and returns
  its system id. In an MPI build the centre must lie in the local subdomain (pe's check).
- `createPlane( normal, offset, material, userId = 0 )` creates a fixed plane. Once MPI is
  initialized (also on one process) pe creates planes only inside a global section, so
  `createPlane()` opens one itself (unless one is open). On more than one process a plane is a
  global body: every process must make the same `createPlane()` calls in the same order, so the
  plane gets the same id everywhere (`pe-coupling-mpi` checks that).

- `createCylinderWall( centre, axis, radius, length, material, userId = 0 )` creates a fixed
  solid cylinder (bodies live outside it, e.g. the bob of a Couette cell);
  `createInnerCylinderWall( ... )` a fixed `InnerCylinder`, a closed cylindrical container
  (lateral surface and both end caps; bodies live inside). The axis need not be normalized; pe's
  cylinders have their axis along the local x axis, so the Engine sets the orientation that
  rotates x onto the given axis u: the half-way quaternion normalize( 1 + u_x, 0, -u_z, u_y )
  (no angle from `acos()`, which loses the tilt of an axis close to x), for u_x < 0 composed of
  a half turn about z and the half-way quaternion from -x onto u. `pe-coupling-walls-api` checks
  |R e_x - u| <= 4 eps for axes close to +x and -x (tilts 1e-8 and 1e-5), along each coordinate
  axis and inclined, as Euclidean norms: measured at most 3.1e-16 (about 1.4 eps), also for the z
  axis; |w / Omega - R e_x| of `setWallRotation()` is at most the same. One process only (not
  implemented on several). The feature is announced by the macro
  `PE_COUPLING_WALLS_AND_LUBRICATION` (defined as 1 in `Engine.h`).
- `setWallRotation( wall, Omega )` prescribes the rotation of such a cylinder about its axis: the
  wall stays fixed (infinite mass) and gets the angular velocity Omega times the unit axis given
  at creation. pe uses a fixed body's velocity as the surface velocity in its contacts (friction
  included: a contact point p moves with Omega axis x (p - centre)); this needs `MOBILE_INFINITE`
  (the default of `PE_MOBILE_INFINITE`; without it the call throws). pe integrates the wall's
  orientation with that angular velocity in every step; the shape is invariant under it, the
  orientation is state: the checkpoint records fixed bodies with their orientation and
  velocities, so a restart that recreates the walls in the same order and reads the checkpoint
  continues bit for bit (`pe-coupling-walls-cpwrite`/`-cpread`).
- **Walls.** `BodyState::wall` (and `isWall()`) marks planes, inner cylinders and the cylinders
  created by `createCylinderWall()` (a process-wide registry, like pe's world; a record matches
  only the body object it was made for, by system id, address and type, and the records of
  destroyed bodies are dropped when the next wall is created. pe's ids grow monotonically; only
  its native binary reader restores the id counter, and `acknowledgeWorldReload()` drops all
  records. A wall that is moved into a union natively leaves pe's body storage and loses its
  record at the next wall creation; the FEAT exchange never does that). A CFD code does
  not couple walls to its fluid: its mesh ends at them. The selections are unchanged (walls are
  fixed, so `Selection::movable` excludes them; `Selection::all` includes them).
  `ShapeKind::innerCylinder` is new (inner cylinders were `other`).
- Contacts: sphere-cylinder through GJK/EPA, sphere-inner cylinder analytically
  (`MaxContacts::collideSphereInnerCylinder()`, which also creates contacts at a positive gap
  below `wallThreshold`). **Lubrication between a sphere and the lateral surface of a cylinder
  wall exists only with `LubricationConfig::cylinderWallTerms`** (off by default; see
  "Lubrication"). Tested with the switch off (`pe-coupling-walls-lubrication`): a sphere pressed
  against a rotating bob, the lateral surface of a rotating inner cylinder (centred and away from
  the origin) and its end cap behaves bit for bit the same over 60 steps with lubrication off and
  with `kroupaDeficit`: the inner cylinder's positive-gap contacts stay ordinary hard contacts,
  and no lubrication acts on cylinder walls. A sphere moving towards the lateral surface from a gap between
  `contactThreshold` and `wallThreshold` gets its positive-gap hard contact in that step, also
  with `kroupaDeficit` (bit for bit the same; `pe-coupling-walls-positivegap`). Both end caps get
  a contact when both are within the band (a container hardly longer than the sphere;
  `pe-coupling-walls-shortcap`); formerly only the nearer one did. The lateral contact is created
  at the wall point nearest to the sphere's centre only (none for a centre exactly on the axis): in
  a container whose radial clearance R_c - R_s is not large against the sphere's displacement in one
  step, a sphere moving to the far side can overshoot the wall there by up to one step's
  displacement, corrected by the next step's contact. Keep the displacement per step below the
  radial clearance.

Other shapes are created with native pe calls; the Engine enumerates and couples them all the
same.

## Lubrication

`configureLubrication( const LubricationConfig& )` selects and parameterises pe's runtime
lubrication add-on (pe/core/lubrication/, [lubrication-contacts.md](lubrication-contacts.md));
the physics stays in pe: pair detection in the lubrication band, the Kroupa et al. 2016
resistances, the per-step semi-implicit integration. The caller supplies what pe cannot know,
the mesh width of the resolved flow. `LubricationConfig` carries the model (`off`, the default;
`kroupaDeficit`, the resistances minus their value at the activation gap, meant for a resolved
coupling; `kroupa2016`; `legacy`), the integration scheme, the cutoff factor (or 0 and the
legacy absolute cutoff), the mesh width and the mesh clamp factor (outer cutoff
min(cutoffFactor a_ref, meshClampFactor meshWidth)), the slip/saturation scale `epsCritical`,
the gap floor, the impulse cap, the two blend half-widths, the blend fraction and the
tangential, twisting, slip, separation, wall and box-inflation switches; the defaults are pe's
native defaults. The viscosity is the one of `setFluidViscosity()`. `lubrication()` returns what
is installed.

- **The outer blend band.** The outer factor of the lubrication weight ramps from 1 to 0 across
  [c - b, c + b] in surface-gap coordinates, c = contactThreshold + h_cut(pair). With
  `lubricationBlendFraction` f = 0 (pe's default) b is the absolute `lubricationBlendHalfWidth`
  (pe's 1e-3, one length for every pair), exactly as before. With f > 0 the pair's half-width is
  b = f h_cut(pair) and the absolute value is ignored (`pe::lubrication::lubricationBlendHalfWidth()`;
  JSON key `lubricationBlendFraction_` next to `lubricationHysteresisDelta_` for the native setup;
  like every lubrication key, a deck that omits it keeps the value already in the
  `SimulationConfig` singleton, so a second deck loaded in the same process that wants the
  absolute width after a deck with a fraction must give `"lubricationBlendFraction_": 0`).
  Use the fraction whenever the cutoff is not large against the absolute width (sub-millimetre
  spheres in SI units, or a mesh clamp that makes h_cut small): an absolute b >= h_cut keeps the
  weight below 1 everywhere and reaches below the contact threshold. Valid range 0 <= f <= 0.5:
  with `aabbInflation == true` (the default) the coarse detection finds a pair up to the end of
  its ramp, gap < contactThreshold + (1 + f)
  h_cut, only if the two detection paddings (each body's own min(cutoffFactor R, clamp dx), a
  plane's with the largest sphere radius) cover (1 + f) h_cut. For equal radii, without the mesh
  clamp, with both bodies clamped and for sphere-plane pairs that holds for every f < 1; the
  worst case is a very unequal pair whose larger sphere is clamped while the smaller is not (pad
  sum cutoffFactor R1 + clamp dx with clamp dx = 2 cutoffFactor R1 against h_cut -> 2 cutoffFactor
  R1), where it holds for f <= 1/2 only. `pe-coupling-lubrication-blendrange` checks f = 0.2 and
  0.5 in all these configurations (and with pe's absolute cutoff, cutoffFactor 0, where each body
  is padded by h_cut); with the bound lifted, f = 0.6 and 0.9 miss the pair in the worst case.
  With the expert switch `aabbInflation = false` only the contact padding remains and a pair in the
  lubrication band can be missed whatever the blend is; the coverage statement does not hold
  there. With the add-on off the stored fraction is 0.
  **Native runs (without the Engine): a plane created before the spheres.** The coarse detection
  finds a sphere-plane pair only while the two boxes overlap, i.e. up to the gap
  `2 contactThreshold + p_sphere + p_plane`, with p_sphere = `aabbPadding( a )` the sphere's own film
  padding and p_plane the plane's: `aabbPadding()` of the largest sphere radius registered when the
  plane's box was last computed, at its creation and at the end of every pe step. The criterion: an
  axis-aligned plane (normal exactly along a coordinate axis) can miss a pair whose gap lies between
  that sum and the end of the pair's band, `contactThreshold + h_cut + b` (b = f h_cut, or the
  absolute half-width with f = 0), while its cached padding is insufficient, until its box is
  refreshed: in a native run (`World::simulationStep()` without `Engine::advance()`) at the end of
  the first pe step. The tested case (`pe-coupling-wall-load-planefirst-native`) is the radius-scaled
  cutoff (cutoffFactor > 0, p_sphere = h_cut) with a plane created before any sphere (no film
  padding of its own, p_plane = 0): the first world step misses the gaps
  `2 contactThreshold + h_cut <= gap < contactThreshold + (1 + f) h_cut` (a = 0.5, h_cut = 0.25,
  f = 0.5: about (0.25, 0.375)), the second step finds the pair. Not affected, or less: a plane
  created after a smaller sphere already carries that sphere's padding; with pe's absolute cutoff
  (cutoffFactor = 0) `aabbPadding()` is the absolute h_cut whatever the radius, so a plane created
  before every sphere is padded by it and nothing is missed (b <= h_cut); a plane whose normal is not
  along an axis has an unbounded box and misses nothing. The last case includes planes created
  along an axis whose normal pe rebuilds from the orientation quaternion after a step: a plane
  x = 0 (normal +x) gets the normal (1, 0, 2^-52) after its first step and from then on an unbounded
  box (`planefirst-*` therefore use a plane z = 0, whose unit quaternion keeps (0, 0, 1) exactly,
  and assert that its box stays bounded: 1e-8 at creation, 0.25 after a step). The coupling API is
  not affected: `advance()` recomputes the plane boxes before stepping (above). pe's accepted
  native behaviour, unchanged; tests `pe-coupling-wall-load-planefirst-native` and
  `-planefirst-engine` (each in a fresh process). The cylinder walls of `cylinderWallTerms` have no
  such dependence (below).

- **A setup call**: refused (`std::logic_error`) once the world holds a body, because pe pads a
  body's detection box by the lubrication band when it files it.
- **Validation shared with the native setup**: `pe::lubrication::checkParameters()` and
  `applyParameters()` (pe/core/lubrication/Params.h) are what `applyOptionalLubricationParams()`
  uses as well; a deck that enables the add-on with invalid values is now refused there too. The
  Engine additionally refuses a positive mesh clamp without a positive mesh width for an enabled
  model (natively the width is pushed later by `set_lubrication_mesh_dx()`, so the native path
  only warns).
- Refused: an enabled model with a solver without the stage (`Setting::lubrication`), and on
  more than one process (not implemented yet: pe's shadow-copy margin and the reach rules would
  have to include the lubrication band).
- **off** disables the add-on and installs zero blend bands, so the results are those of a world
  that was never configured.
- The parameters live in pe's process-wide store (as natively); every process of a replicated
  coupling configures the same values, and every replica computes its pair impulses inside its
  own world (nothing is summed across processes).
- pe keeps no lubrication state between steps (the per-contact weights live for one step), so a
  checkpoint needs none; a restart configures the same values before recreating the bodies.
- A plane pads its detection box by the lubrication band of the largest registered sphere radius
  when the box is computed, i.e. at its creation (usually before the spheres, radius 0) and at the
  end of every pe step. `advance()` therefore recomputes the boxes of all planes before stepping
  (`RigidBody::refreshBoundingBox()`, the box only), so the first step after a creation, a
  `readCheckpoint()` or a native reload pads the planes exactly as a step of an uninterrupted run
  for the same registered sphere radii. The boxes themselves are identical when the plane's
  geometry is reproduced as well (see the checkpoint caveat on planes: pe recomputes a tilted
  plane's normal and offset at the end of its first step); the exchange's bottom plane, normal
  (0, 0, 1) through the origin, satisfies that. With lubrication off the box is the creation box
  bit for bit. A restart with a sphere-plane pair in the
  outer band of the plane's box continues bit for bit (`pe-coupling-lubrication-plane-legacy-*`,
  `-full-*`). Spheres pad by their own radius; cylinder walls get a lubrication padding only with
  `cylinderWallTerms` (below), so without it no other body depends on the creation order.
- **Sphere-cylinder pairs (`cylinderWallTerms`, JSON key `lubricationCylinderWallTerms_`, off by
  default).** With the switch a sphere and the lateral surface of a cylinder wall (a bob, the
  sphere outside: convex) or of an inner cylinder (the sphere inside: concave) form a lubrication
  pair. Model: a sphere-wall pair with pe's wall resistance set (eps = h / a, aRef = a the
  sphere's radius, the cutoff, the blend band and the deficit reference as for a sphere-plane
  pair), h the exact radial gap rho - (R + a) or R - (rho + a) (rho: the distance of the sphere's
  centre from the axis). The leading singular term of the normal (squeeze) resistance carries the
  curvature factor of the gap h(x,y) = h0 + x^2/(2 R1) + y^2/(2 R2), R1 = a along the axis,
  R2 = a R / (R + a) (convex) or a R / (R - a) (concave): the Reynolds equation
  div(h^3 grad p) = -12 mu V has p = C / h^2 with C = 6 mu V / (1/R1 + 1/R2), and
  F_n = 12 pi mu V (R1 R2)^(3/2) / ((R1 + R2) h0) = g 6 pi mu V a^2 / h0 with
  g = 2 lambda^(3/2) / (1 + lambda), lambda = R2 / a (`lubrication::cylinderCurvatureFactor()`;
  a = 0.5 against R = 5: g = 0.908; inside R = 10: g = 1.052; R -> infinity: g -> 1). Where the
  factor is applied: g multiplies the 1/eps term of the wall coefficient C_n(eps) = g/eps -
  (1/5) ln eps - (1/21) eps ln eps; the saturation (eps from max(h, minGap, h_c)) and the slip
  factor act on that coefficient as for a plane (so g multiplies the leading term at the
  saturated gap, and the slip factor the whole coefficient); the deficit model subtracts
  C_n(eps_cut) with the same g, so the deficit stays zero at the cutoff; the legacy model
  multiplies its force 6 pi mu a^2 V / h by g. The sliding, rolling and twisting (logarithmic)
  terms are the sphere-plane ones unchanged: correct to leading order in a / R only. The wall's
  velocity: its material velocity at the contact point, v_wall = v2 + w2 x r2 (for a bob rotating
  with `setWallRotation()` the surface velocity Omega R e_theta), is the wall's translation past the
  sphere: it enters the relative sliding velocity v_s = tangential part of (v1 - v_wall), with the
  wall's translation coefficients (force 8/15 ln, torque 2/15 ln), and the wall contributes nothing
  to the rotational sliding v_cs = tangential part of w1 x r1 (to leading order in a / R a wall patch
  moving past a sphere is the sphere translating past a wall at rest); the normal velocity
  n . (v1 + w1 x r1 - v_wall) and the twist n . (w1 - w2) keep the wall's velocities; the impulses act
  on the wall at the contact point. Every other pair keeps its arithmetic bit for bit.
  Measured (`-cylsliding`, a = 0.5, gap 0.02, mu = 0.2, U = 0.1): a sphere at rest next to a bob of
  R/a = 10 and 1000, next to a rotating outer wall (R/a = 20), and a sphere moving with -U past a plane
  at rest get the same force and torques about the sphere's centre of equal magnitude (the outer
  wall's with the opposite sign: it touches the sphere on the other side), for both models and both
  schemes, equal to independent values computed in the test from the wall coefficients (force
  6 pi mu a U C_F, C_F = 8/15 L + 64/375 eps L, L = -ln eps; torque 8 pi mu a^2 U C_T + (a + gap) F,
  C_T = 2/15 L + 86/375 eps L; the deficit form with C(eps) - C(eps_cut)): 0.32773873 and 0.22806750
  (kroupa2016), 0.24690673 and 0.16443321 (kroupaDeficit), to 1e-6; a sphere moving with the surface
  gets none. Fixed cylinders
  only (a movable cylinder forms no pair: the model is a wall model). Only the lateral surface: the pair exists while the projection of the
  sphere's centre onto the axis lies within the cylinder's length; the end caps have hard
  contacts only. Exclusion rule: a sphere with 2 a > R forms no pair (hard contacts only;
  `lubrication::cylinderPairAdmissible()`), since the factor holds to leading order in a / R.
  Detection: the fine detection computes the radial gap analytically (independent of the GJK hard
  contact) and creates the pair below contactThreshold + (1 + f) h_cut; a cylinder wall's box is
  padded like a plane's, by `aabbPadding()` of the largest registered sphere radius, and the
  solvers with a lubrication stage recompute the boxes of the fixed cylinders before every contact
  search (only with the switch; also in a native world step without `advance()`), so the coarse
  detection finds every pair up to the end of its blend band for every allowed fraction and every
  creation order (the two paddings sum to at least 2 h_cut >= (1 + f) h_cut); an inner cylinder's box
  is its full extent anyway. pe's planes keep their accepted behaviour: in a native run an
  axis-aligned plane created before the first sphere can miss a pair near the end of the blend band
  in the first world step (see "The outer blend band" above; `-planefirst-native`). The switch acts only with the
  add-on enabled.
  Tests: `pe-coupling-wall-load-cylformula`, `-cyltangential`, `-cylsliding`, `-cylband`,
  `-cylfirst`, `-nativefirst`, `-movable`, `-cpwrite`/`-cpread`, `-native` (below).
- **Symmetry walls (`setSymmetryWall( wall )`).** A wall that stands for a symmetry plane of the
  fluid problem (a sphere there meets its mirror image, which has no tangential and no twisting
  resistance against it): (i) the add-on creates no lubrication pair with it, whatever the model;
  (ii) its hard contacts are frictionless whatever the materials' friction coefficients (the solvers
  use a zero coefficient; `pe/core/response/WallAttributes.h`). Only `HardContactAndFluid` and
  `HardContactSemiImplicitTimesteppingSolvers` honour (ii) (`BuildInfo::symmetryWalls`); with any
  other solver `setSymmetryWall( wall )` refuses (`std::runtime_error`; unmarking is accepted). Its
  hard contacts and its wall load stay (a normal load only). Any wall (plane, cylinder wall, inner
  cylinder wall); `isSymmetryWall()` reads it back. Not part of a checkpoint: a restart that
  recreates the walls sets it again, as `setWallRotation()`; `acknowledgeWorldReload()` drops it.
  It stays with the wall while the wall exists, also across the replacement of the Engine handle;
  the records of bodies that no longer exist are dropped whenever the attribute is set, and the
  detection and the solvers test an inline "any symmetry wall" flag before the lookup.
  Walls without it are bit for bit as before. A mirror-pair normal lubrication is not modelled.
  "Bit for bit as with lubrication off" holds outside the additional entry interval of the
  hard-contact blend band, `contactThreshold <= gap < contactThreshold + contactBlendHalfWidth`
  (1e-8 <= gap < 1.1e-8 with the double defaults; with lubrication off a hard contact starts below
  `contactThreshold`): there the wall has the hard-contact entry of a run with lubrication on, as
  every other pair (a hard contact, which the attribute keeps, not a film force).
  With pe's orthogonal-projection relaxation models
  (`InelasticCoulombContactByOrthogonalProjections` and its approximate variant; not the solvers'
  default, and not selectable through this API) a frictionless contact (mu = 0: a symmetry wall,
  or materials whose friction coefficients sum to 0) is projected onto its degenerate cone, the
  half-line p_n >= 0: without tangential trial impulse (e.g. a purely normal impact) its tangential
  impulse stays zero (the dynamic branch no longer divides by the zero magnitude), and a trial
  impulse that separates (p_n < 0) gives no impulse at all. The latter is a deliberate change of
  pe's native result in exactly this case (these relaxation models, mu = 0, a separating trial
  impulse): before, the dual-cone test, which divides by mu^2 = 0, never held, and the dynamic
  branch kept the tensile normal impulse, so a sphere leaving the wall lost almost all its
  separating speed and the wall took a tensile load. Every result with mu > 0 is bit for bit as
  before. Known limitations, unchanged: `HardContactEulerLagrange` has the same function without
  either correction (a frictionless separating contact keeps the tensile impulse there, and a
  frictionless purely normal impact divides 0/0; it does not honour symmetry walls anyway); with
  mu > 0 the dual-cone test of these models (`fsq < p_n / mu^2`) cannot hold for p_n < 0 either,
  so a separating contact with friction still gets a nonzero impulse in these models (a sphere
  touching a plane of friction coefficient 1 and leaving it normally at 1 leaves at 0.34, the wall
  takes a tensile load; with sliding, mu 0.2, the separating speed is changed in either direction);
  pe's default decoupling model detects separation by the normal velocity and is not affected.
  Tests (`-symmetry`, `-symkeep`, `-opnormal`, `-plainopnormal`, `-refuse`, `-cpwrite`/`-cpread`):
  a sphere sliding, spinning and approaching inside the band of a symmetry plane is bit for bit
  that of lubrication off while an ordinary plane and a cylinder wall in the same world lubricate;
  friction 0.5, a sphere pressed by gravity and sliding: its velocity is kept exactly and the
  plane's load is normal only, an ordinary plane brakes it; the same after a handle replacement;
  a purely normal impact with both orthogonal-projection models and both solvers: finite, stopped
  to the relaxation's convergence (|v_z| below 1e-3 of the impact speed; 8e-5 measured), no
  tangential velocity, bit for bit that on an ordinary plane; a sphere touching the plane and
  leaving it (purely normal, and sliding and spinning), on a symmetry plane and on a plane of
  friction 0, with both models and both solvers: its velocity and spin kept exactly, no wall load,
  the symmetry plane bit for bit the plane of friction 0.
- One scalar mesh width for the whole world: exact only for a uniform mesh.

## Wall loads

`wallLoad( wall )` (announced by `PE_COUPLING_WALL_LOADS`) returns the load the bodies exerted on
a wall (a plane, a cylinder wall, an inner cylinder wall) during the last `advance()`: the sum of
the impulses the wall received in all pe steps of that `advance()` (the final impulses of the
hard contacts with the wall, the lubrication impulses of the add-on's pairs with the wall)
divided by its step size dt, i.e. a time average over the coupling step, with the contact and
the lubrication parts separately (`WallLoad`). The torques are about the wall's reference point,
`BodyState::position` of the wall: a cylinder wall's centre on its axis, a plane's anchor point
normal * offset. Forces act on the wall.

- What pe does with impulses on fixed bodies: they have zero inverse mass and inertia, so the
  solver's velocity updates of a fixed body are no-ops (pe prescribes its velocity; a rotating
  wall keeps its angular velocity), and the impulses it receives existed nowhere. The solvers
  with a lubrication stage (`HardContactAndFluid`, `HardContactSemiImplicitTimesteppingSolvers`)
  now report them (`pe/core/response/WallLoads.h`, opt-in; the Engine switches it on): after
  the iterations (and the restitution post-pass) the final impulse p of every hard contact with a
  fixed body, -p on body 2, and its angular impulse r x p about the body's position (the split
  impulse's pseudo impulses are a position correction and are not counted); the lubrication stage
  every impulse it applies with a fixed body. For a wall pair pe's model has no pure torque on the
  wall side; the film carries no net moment (Stokes, no fluid inertia), so the wall's pure
  torque is the reaction of the sphere's. Recording reads the impulses only: no result changes.
- Zero and `available == false` before the first `advance()` and after `readCheckpoint()` (or
  `acknowledgeWorldReload()`) until the next `advance()`: the checkpoint does not store the
  value that refers to the step before it (its format is unchanged); the series of a restarted
  run equals the uninterrupted one bit for bit from the first resumed `advance()` on
  (`pe-coupling-wall-load-cpwrite`/`-cpread`; `-weight` reads a checkpoint back into the running
  Engine: not available, then the weight again after `advance()`). A wall without contacts in the step has zero
  load.
- One process only (`std::runtime_error` on several, as the cylinder walls). Only the solvers that
  record the impulses (`HardContactAndFluid`, `HardContactSemiImplicitTimesteppingSolvers`,
  `BuildInfo::wallLoads`); with another solver `wallLoad()` throws `std::runtime_error`
  (`pe-coupling-wall-load-refuse`: the configured solver of the build, registered only when it is
  neither of the two, e.g. pe's default `HardContactEulerLagrange`).
- Tests: a settled sphere's wall force equals its weight to the last bit (one and four substeps;
  also with `HardContactSemiImplicitTimesteppingSolvers`); a sphere pressed by a radial load
  against a rotating bob, no fluid: the bob's axial torque impulse plus the change of the
  sphere's angular momentum about the axis is at most 2.4e-17 per step against changes of 7e-3
  (summed 5.5e-17); the lubrication part of a plane equals minus the sphere's momentum change per
  time to 3e-14 (kroupa2016 and legacy, one and four substeps); the same for a sphere-cylinder
  pair, force and axial torque.

## Enumeration and state

- `Selection::movable`: local bodies that are finite and not fixed (the particles);
  `Selection::all`: all local bodies including fixed ones and planes;
  `Selection::shadowCopies`: shadow copies of remote bodies (MPI builds; empty otherwise).
- `count( selection )`, `bodyIds( selection, ids )`, `states( selection, states )` return them in
  pe's storage order. **That order changes when a body is removed** (pe moves the last body into
  the gap); identify bodies by id. The vector forms clear and refill the caller's vector and keep
  its capacity, so a vector reused every step is not reallocated.
- `BodyState`: id, user id, `ShapeKind` (sphere, capsule, ellipsoid, box, cylinder,
  triangleMesh, plane, other for unions and the inner types), position (centre of mass; for a
  plane its anchor point), linear and angular velocity, orientation, mass (as pe stores it),
  sphere radius (0 otherwise), **volume**, axis-aligned bounding box (infinite for planes),
  fixed, shadow.
- **Volume.** pe has no generic volume: `getVolume()` exists per shape for spheres, capsules,
  ellipsoids, boxes, cylinders and triangle meshes, and the API dispatches on the shape. A
  triangle mesh's `getVolume()` sums over all faces, so the Engine computes it once per body and
  caches it (a rigid body's volume does not change); `states()` costs O(1) per body after the
  first call, and `advance()` drops the entries of meshes that left the process (also on
  several processes, where shadow copies pass through). The volume is
  the volume enclosed by the surface, i.e. the displaced fluid volume (a hollow sphere reports
  its full sphere, the value `HardContactAndFluid` uses for buoyancy). Planes, unions and the
  inner types report 0 ("pe has none"); a union's volume would need its members.
- `state( id )`, `hasBody( id )`: lookup through the id map pe's `BodyStorage` keeps for local
  bodies and shadow copies, $O(\log n)$, always consistent with additions and removals (no
  cache to go stale). For an unknown id `hasBody()` returns `false` and `state()` throws
  `std::invalid_argument`.
- `setKinematicState( id, { position, orientation, linearVelocity, angularVelocity } )` overrides
  the kinematic state of a local finite body (for restarts), with the same pe calls in the same
  order as the FEAT3 wrapper. It refuses planes, non-finite values and quaternions outside pe's
  tolerance. Without `MOBILE_INFINITE` pe ignores velocities set on fixed bodies.

## Point classification

**Rule.** A point is owned by the body containing it; a point inside several bodies is owned by
the body with the **minimum system id**. The minimum does not depend on traversal order, so both
methods agree whenever they test the same bodies. Tested are all local bodies and all shadow
copies, with this shape rule:

| Shape | Tested |
|---|---|
| sphere, capsule, box, ellipsoid | always, fixed or not |
| cylinder, triangle mesh | only when **not** fixed (fixed ones are geometry of the CFD domain, not particles) |
| plane, union, inner cylinder, inner mesh | never |

The rule is the one of the extern "C" queries (`pointInsideParticles()`,
`pointInsideParticlesAccelerated()`, `pointOwners()`, `pointOwnersAccelerated()` in
`src/interface/object_queries.cpp`); both use the same code in `src/interface/PointOwnership.h`.

**Containment is pe's own predicate** (`containsPoint()` of each shape); the API is as correct
as that predicate. **Triangle meshes in a build without CGAL:** pe's predicate
(`trianglemeshtrait/Default.h`) is valid for convex meshes only -- it accepts every point
within $10^{-6}$ of the mesh-frame origin and tests the face planes -- so a concave movable
mesh is classified wrongly (a torus owns the points of its hole; points in a lobe in front of
another face's plane are missed). This is existing pe behaviour, shared with the extern "C"
queries. pe does not expose whether a mesh is convex (the flag is protected and user-stated,
and pe marks meshes it instantiates -- shadow copies, meshes restored from a binary checkpoint
-- as convex), so the API cannot refuse such meshes. Use convex movable meshes, or a CGAL build.

**Functions.** `owner( p, method )` returns the owner or `noBody`; `owners( p, ids, method )`
all owners ascending; `classify( xyz, n, ownerIds, method )` a batch of `n` points given
interleaved (`x0 y0 z0 x1 ...`) into a caller-owned array of `n` ids; `contains( id, p )` whether
body `id` contains `p` by the same rule (so a fixed cylinder or a plane never contains a point);
`containsPoints( id, xyz, n, flags )` the same for a batch of points against one body, with one
id lookup for the whole batch (for per-body classification of mesh entities), writing 1 or 0
per point into a caller-owned `unsigned char` array. Batch forms check all points before
writing the first result.

**Methods.** `QueryMethod::exhaustive` applies pe's containment predicate to every body, $O(N)$
per point.
`QueryMethod::spatialIndex` tests the candidates of pe's hierarchical hash grid
(`HashGrids::getBodiesNearPoint()`: the 27 cells around the point in every grid level, the
non-grid bodies, and the bodies added since the last contact search). Pitfalls:

- **Stale filing.** The grid files bodies during the contact search at the *start* of a pe step,
  before positions are integrated. After `advance()`, `setKinematicState()` or any native
  position change the filing is one step old, and a point query (27 cells) can miss interior
  points of a body that moved across a cell boundary. Call `refreshSpatialIndex()` after every
  change of positions and before spatial-index queries; it re-files the bodies (no contact
  detection, no physics). `advance()` does not refresh by itself, so the stepping arithmetic
  stays exactly that of plain pe. With the refresh the two methods return the same owners
  (tested with the grid active, after motion, owner identities and owner lists; a control
  without refresh misses a moved body).
- **Inactive grid.** The grid activates only once more than 32 bodies (`gridActivationThreshold`,
  per process) went through a contact search. Below that, `spatialIndex` tests every body:
  the same answers as the exhaustive method, but $O(N)$. `spatialIndexActive()` tells which case
  applies.
- **Pending bodies.** Bodies created since the last contact search are not in the grid yet;
  `getBodiesNearPoint()` returns them anyway (`bodiesToAdd_`), so they are classified correctly.

## Loads and stepping

One coupling step is: `addLoad()` for the bodies (any number of contributions per body, they
**add up**), `applyLoads( r, dt )`, `advance( dt, substeps )`.

- `addLoad( id, force, torque )` accumulates; the body must be local, movable (finite, not
  fixed), and the load finite. A contribution whose sum with the earlier ones would not be
  finite is refused and the earlier sum stays. `clearLoads()` discards the loads added so far
  (the previous loads stay); `hasPendingLoads()` tells whether some are waiting.
  `acknowledgeWorldReload()` is for a native reload of the world only (see "Engine lifetime").
- `applyLoads( r, dt )` with $r \in (0, 1]$ processes **only the bodies with a pending load**,
  in storage order. For such a body, with $F_n$ the sum added in this step:
  $F_\text{eff} = r F_n + (1-r) F_{n-1}$, the same for the torque. The first load a body gets
  from this Engine is applied unrelaxed ($F_\text{eff} = F_n$), whenever it comes; $F_n$
  becomes $F_{n-1}$ (kept by the Engine, part of the checkpoint). $F_\text{eff}$ is set as the
  body force and applied once as a velocity update through `RigidBody::applyFluidForces( dt, 1 )`
  ($v \mathrel{+}= \Delta t\,F_\text{eff}/m$, $\omega \mathrel{+}= \Delta t\,I^{-1}T_\text{eff}$,
  with the body's DOF masks); the force slot is reset afterwards. **A body without a pending
  load is not touched at all**: its force slot (a force set by a native call survives), its
  velocity and its load history stay as they are. To relax a body against its history with a
  zero load, add a zero load. **The history of a body is kept as long as the body exists**, also
  while it is fixed (a body fixed for a while and released is relaxed against its last load);
  it is dropped only when the body is destroyed. Without pending loads the call does nothing. A second
  `applyLoads()` with pending loads before the next `advance()` throws `std::logic_error`.
  A load added for a body that has been destroyed since throws before anything changes.
- `advance( dt, substeps = 1 )` runs `substeps` pe steps of `dt / substeps` (contact detection,
  the solver's velocity prediction with the body forces it owns, contact solve, integration).
  The relaxation factor and the number of substeps are always arguments. It throws
  `std::logic_error` if loads are pending (added, not applied or cleared) — forgetting
  `applyLoads()` is caught instead of silently carried into the next step.
- **No output.** `HardContactAndFluid` prints a diagnostic block per sphere and step when
  `SimulationConfig::getCfdRank()` is 1 (the serial setups' "representative" rank, also the
  default). The collision system now has a switch for exactly that block,
  `setPredictionDiagnostics( bool )` (default on, so existing drivers print as before);
  `advance()` switches it off for the step and restores it. The CFD rank is not touched, so
  force generators and triggers running inside the step see the caller's configuration.

**Equivalence with the FEAT3 wrapper.** For a sphere that receives a load every step and
`substeps = 1` the API performs the same operations in the same order as
`PhysicsEngine::apply_hydrodynamic_load()` and `advance()` of FEAT3's `pe_world.cpp`
(double-precision blend, `setForce`, `setTorque`, `applyFluidForces( dt, 1 )`,
`World::simulationStep( dt )`); `pe-coupling-feat-equivalence` replicates the wrapper call by
call and compares 1500 steps of a settling sphere bit for bit. One caveat for the owner: the
blend used to be compiled with FEAT3's flags and is now compiled with pe's. If FEAT3 compiles
with FMA contraction enabled (e.g. `-march=native` with GCC's default `-ffp-contract=fast` in GNU
mode) and pe does not, the last bits of the relaxed load can differ from the old FEAT3 binaries.

## Checkpoint

`writeCheckpoint( os )` writes the kinematic state and the load history of all local finite
bodies; `readCheckpoint( is )` restores them. Format version 3 (only version 3 is read), text,
classic locale, 17 significant digits (every double round-trips exactly). The fixed finite bodies are
included because with `MOBILE_INFINITE` (default on) a fixed body can move with a prescribed
velocity, and a restart must not put a moving wall back at its setup position:

```
pe-coupling-checkpoint 3
bodies <n>
body <id> <x y z> <r i j k> <vx vy vz> <wx wy wz> <hasPrevious 0|1> <Fx Fy Fz> <Tx Ty Tz>
     <hasPrevFluid 0|1> <fx fy fz> <tx ty tz>
...
fixed <m>
fixedbody <id> ... (the same fields)
...
end
```

(one line per record). `<hasPrevious> <F> <T>` is the Engine's load history (the raw load
$F_{n-1}, T_{n-1}$); `<hasPrevFluid> <f> <t>` is pe's own body-level fluid-force history
(`RigidBody::hasPrevFluidForce()`, `getPrevFluidForce()`, `getPrevFluidTorque()`): the
inputs `force_`, `torque_` of the last `applyFluidForces()` call, which it stores as given.
`Engine::applyLoads()` hands its already relaxed load in as those inputs, so through the
Engine they are the effective load $F_\text{eff}, T_\text{eff}$; a native caller with a
relaxation below 1 stores its unblended force instead. `applyLoads()` goes through
`applyFluidForces( dt, 1 )`, which adds $0 \cdot f$ when the flag is set; that zero can turn a
`-0` force component into `+0`, and with it a `-0` velocity component, so a rollback without
it is not bit for bit (the earlier format version 2 lacked it and is no longer read). `readCheckpoint()` restores it with the public
setter `RigidBody::setPrevFluidForce()`. **pe's own binary checkpoint (`BodyBinaryWriter` /
`BodyBinaryReader`) does not save this body-level state** (checked: neither touches
`prevFluidForce_`, `prevFluidTorque_` or `hasPrevFluidForce_`; a body it creates starts
without history, nor is it sent with a migrating body in MPI builds). That matters more for
the `extern "C"` serial stepping (`pe/interface/support/serial_stepping.h`), which calls
`applyFluidForces()` with a relaxation of 0.35: after a restart from a binary checkpoint its
first step is applied unrelaxed instead of relaxed against the previous force.

- **Scope.** The checkpoint restores worlds of finite, non-union bodies plus planes at rest,
  with empty force and torque slots. Both functions refuse, before writing or changing
  anything, a world with a plane that has any nonzero velocity component (a kinematic wall
  under `MOBILE_INFINITE`: a rebuilt world puts it back at its setup offset; compared exactly,
  pe's vector comparison has a 1e-8 tolerance), a union (its members accumulate their own
  incremental rotations, which restoring the union's orientation does not reproduce), any
  other body of `ShapeKind::other` (inner meshes), and a finite body whose
  force or torque slot is not exactly zero (a native force waiting for the next step, which the
  checkpoint does not hold; `applyLoads()` and pe's step leave the slots empty). Fixed finite
  bodies carry their kinematic state and their load history; inner cylinders created by
  `createInnerCylinderWall()` (`ShapeKind::innerCylinder`) are such fixed finite bodies and are
  recorded like the others (a native movable inner cylinder is written as an ordinary `body`
  record).
  `readCheckpoint()` also refuses,
  before changing anything, a record the receiving build cannot restore exactly: in a build
  without `MOBILE_INFINITE`, where pe's velocity setters skip fixed bodies, a fixed body whose
  recorded velocity components are not bit for bit the ones the body keeps (a velocity written
  by a build with `MOBILE_INFINITE`, and also a `-0` where the body holds `+0`).
- **Between coupling steps only.** `writeCheckpoint()` refuses while loads are pending and
  after `applyLoads()` until `advance()` has run (also when the Engine handle was replaced in
  between): a checkpoint taken there would let a restored run apply a second load to
  velocities that already contain the first one.
- **Streams.** The text is built in memory in the classic locale and written with one
  unformatted `write()`, so a pending width or fill of the caller's stream adds nothing. The
  read is parsed in the classic locale, decimal, skipping white space, whatever the caller set
  (a stream left in `hex` would read a count of 10 as 16), with the pending width cleared (a
  `setw(3)` would cut the first token); the caller's locale, flags and width are restored. The
  private formatting buffer is checked before its text is copied out.
  `pe-coupling-checkpoint-errors` checks this with preconfigured streams.

- **Restart contract.** Rebuild the world with the same creation calls in the same order (so the
  bodies get the same ids), then `readCheckpoint()`. Bodies are matched by id. The read stops
  after `end`, so other data may follow in the same stream (FEAT3 appends its own coupling
  state). The stream's locale is left as it was.
- **Errors** (`std::runtime_error`, and nothing is changed): not a coupling checkpoint, a version
  other than 3, a movable or fixed body count different from the world's, an id that is not a
  local body of the right kind (movable / fixed finite) or appears twice, a quaternion outside
  pe's tolerance, a truncated or malformed text. `writeCheckpoint()` refuses while loads are
  pending and on non-finite values.
- **Build options.** With a nonzero `PE_SLEEP_THRESHOLD` pe puts slow bodies to sleep; a
  restore would wake them and lose the accumulated motion measure. A `pe::real` wider than
  double cannot round-trip through the 17-digit text. Both checkpoint functions refuse with an
  error in such builds (`BuildInfo::checkpointsSupported`); the default build supports them.
- **What is guaranteed -- two separate statements.**
  1. *Always, and tested:* `readCheckpoint()` restores bit for bit the positions, orientations,
     velocities and load history that `writeCheckpoint()` saved (`pe-coupling-checkpoint-write`
     reads a checkpoint back into the live world and compares every bit; every restart test
     restores into a fresh process).
  2. *Only conditionally:* the continuation is bit-for-bit identical to the uninterrupted run
     if pe processes the contacts in the same order and with the same geometry. That holds in
     the worlds of the restart tests -- `pe-coupling-checkpoint-restart` (three spheres, a
     plane, a fixed sphere moving with a prescribed velocity, grid inactive, all bodies created
     before the first step) and `pe-coupling-checkpoint-pile-restart` (64 spheres settling into
     a pile, grid active) -- and is known **not** to hold in general:
     - when the hash grid is active: it keeps the order of the bodies in each cell from its
       history (a body leaving a cell swaps the last one into its slot), while a rebuilt world
       files them in creation order (`pe-coupling-checkpoint-shake-restart`: 48 spheres
       exchanging cells, 7e-12 m after 400 steps; the same scenario with 27 spheres, grid
       inactive, restarts bitwise);
     - when bodies were created or destroyed after stepping began, also with the grid inactive:
       the coarse detector keeps pending and filed bodies in separate lists with swap-removal,
       so a rebuilt world that replays the creations and destructions before its first step
       traverses the same bodies in another order (`pe-coupling-checkpoint-history-restart`:
       A, B, C, one step, D created, A destroyed; 1e-17 m after 400 steps);
     - when a plane's stored geometry differs from what its creation call reproduces: a wall
       that moved and stopped, and -- measured by `pe-coupling-plane-geometry` -- a tilted
       plane at rest, whose stored normal pe re-derives from the plane's quaternion in the
       first step (normal (1e-5, 0, 1) becomes (0, -1e-5, 1): the tilt moves from x to y), so
       a rebuilt world starts with the creation normal while the uninterrupted one has the
       re-derived normal.
     The hard-contact solvers apply each contact impulse at once, so the contact order changes
     the round-off; in a chaotic multi-contact flow such differences can grow. The
     characterisation tests report whether their restart was bitwise and assert only
     finiteness and a loose bound (1e-6 in the test's units). Making restarts bitwise in
     general would need pe's contact order and plane geometry to be independent of history, a
     change of pe that was deliberately not made.
- **What the caller's setup must reproduce.** Everything the checkpoint does not save: planes
  and other infinite bodies, materials, world settings, pe's step counter, solver caches, and
  the order of the bodies inside pe's coarse detector (i.e. the same creation and destruction
  calls at the same points relative to the first step).

## MPI builds

Everything compiles with `PE_USE_MPI=ON`. **On one process the Engine is fully functional**
(`pe-coupling-mpi-single`). On more than one process of pe's communicator (stage 1: reading
and stepping; stage 2, branch `feature/coupling-api-mpi`: a domain-decomposed coupling, announced
by the macro `PE_COUPLING_DOMAIN_DECOMPOSITION` (defined as 1 in `Engine.h`) so that a client can
support pe versions with and without it):

- **Decomposition.** `decomposeSlabs( planes )` (collective, before the first body, also before
  planes) gives process k slab k of a chain of slabs between planes of any orientation, pe's
  `decomposeDomainPlaneSlabs()`; `readSlabPlanes( file )` reads planes in the format of pe's
  `loadSlabPlanes()` / pe_partpy `plane_single`. The two slabs at a plane share exactly its
  points: the negative side is the exact complement of the positive one (`HalfSpace::opposite()`
  negates the stored coefficients; constructing it from the negated normal normalized the normal
  a second time and could change its last bits, so on an inclined plane two processes could both
  see a point as their own). `ownsPoint( x )` tells whether this process owns a point (exactly
  one does; ties go to the lower rank): a body is created by the owner of its centre (a caller
  that asks every process agrees on one, e.g. the lowest claiming rank, before creating).
  `processRank()` / `processCount()` report pe's communicator.
- **Reach rules.** pe keeps shadow copies on, and migrates bodies to, neighbouring slabs only.
  With R the reach of a body for pe's shadow-copy test (radius, or half the diagonal of the
  bounding box, plus the process overlap `contactThreshold` plus the lubrication shadow margin)
  and d = (|v| + a h) h the displacement estimate of one pe step (a the acceleration the solver
  applies: the buoyancy-reduced gravity |1 - rho_f/rho| |g| where it applies buoyancy, else |g|;
  0 for a fixed body, which moves with its prescribed velocity): `createSphere()` refuses a
  sphere with R not smaller than the thinnest interior slab (a process on each side, all
  bounding planes parallel; the gap to a closing plane is no interior slab, two processes have
  none); `advance()` on three or more processes refuses, collectively and before anything moves,
  every pe step in which a local finite body (fixed ones included, global ones not) breaks
  rule i (its ball of radius R touches a slab that is not the holder's or a neighbour's: a
  contact there would be missed, the next migration would need a distant process: "Registering
  distant processes is not yet implemented"), rule ii (so does its ball of radius R + d: the
  step could carry it beyond the neighbours, and pe deletes a body that no neighbour takes as
  an outflow), rule iii (destination: it can reach a neighbouring slab j within d, and its
  ball of radius R + d touches a slab that is not a neighbour of j; for inclined planes) or
  rule iv (with a closing plane, n planes for n processes: its ball of radius R + d crosses the
  closing plane; the region beyond belongs to no process, every other point belongs to a slab,
  and pe silently discards a contact whose point lies in no process's region; `createSphere()`
  refuses such a sphere as well; this rule also runs on two processes with a closing plane).
  A body that migrated into a process during a pe step or during the synchronization before
  it has shadow copies only on its previous holder's neighbours; `advance()` synchronizes once
  more before the next contact search (`pe-coupling-mpi-dd-thirdshadow-3`). pe's migration does
  not carry a body's sleep state (awake flag and motion average): a migrated body is awake on
  its new holder. With sleep mode (`PE_SLEEP_THRESHOLD` > 0) a domain-decomposed run therefore
  differs from one process; a native caller must account for it, the FEAT exchange refuses
  such a build. d is an
  estimate for a free body: contact impulses and split-impulse corrections are not predicted, so
  a caller that must not lose bodies checks the body count after the step (the FEAT exchange
  does, as a fatal error in the same coupling step). The decomposition and the rules are
  process-wide state, like pe's domain, so a replacement Engine handle keeps them. Tested by
  `pe-coupling-mpi-dd-incline-2/-4` (inclined planes: unique ownership on a plane, unique
  creation, rule i next to the common axis of wedges for a movable and a fixed sphere),
  `pe-coupling-mpi-dd-parallel-4` (the creation rule; rule ii refused with one substep, also with
  a replacement handle, allowed with 100; a restored position beyond the closing plane refused),
  `-closing-2` (a short terminal slab is no interior slab), `-destination-4` (planes x = 0,
  x = 0.04 + 0.01 y, x = 10: a sphere at x = 0.039 moving 0.002 refused by rule iii) and
  `-buoyant-4` (a light sphere rising 2.025 in one step refused by rule ii; |g| would allow it).
- **Reading stays available**: enumeration (`Selection::shadowCopies`, `BodyState::shadow`
  report shadow copies), states, point classification (shadow copies are classified like local
  bodies, as in the extern "C" queries). `sphereContainsPoints()` evaluates pe's sphere predicate
  (`|x - X|^2 <= r^2`, the expression of `Sphere::containsPoint()`) for a sphere the process does
  not hold (for a coupling whose processes see all bodies).
- **`advance()` works and is collective.** Before every pe step it asks pe (collectively)
  whether a synchronization is required and synchronizes first. Creating bodies sets pe's
  sync-required flag, and `HardContactAndFluid` resolves contacts before it synchronizes, so
  without this the first step would run without a neighbouring rank's body (and abort on pe's
  assertion in a debug build). A state override on several processes also triggers it, and so
  does the first step of a newly created Engine (a replaced handle may have recorded an
  override that pe does not know about). Inside a pe exclusive section `advance()` throws
  `std::logic_error` locally, before its first collective (only one rank runs the section; a
  collective there would hang).
- **Loads.** `addLoad()` / `applyLoads()` work locally: each process adds and applies the loads
  of the bodies it holds. **The coupling history does not migrate**: pe's marshalling of a
  migrating body (`pe/core/Marshalling.h`) carries position, orientation, velocities and surface
  velocity, not the body-level fluid-force history (`RigidBody::hasPrevFluidForce()` and the
  stored force/torque), and the Engine's previous raw loads live per process. Both decide the
  result bit for bit (the blend of `applyLoads()` and, through `applyFluidForces( dt, 1 )`, the
  sign of a zero). `LoadHistory`, `loadHistory()` and `setLoadHistory()` expose both parts: the
  caller reads the history of every body after `applyLoads()` and restores it on the body's
  current owner before its next `applyLoads()`. Then the trajectory is bit for bit that of one
  process (`pe-coupling-mpi-dd-2/-4` against the single-process reference, including slab
  crossings and a restore; `pe-coupling-mpi-dd-broken-history`, which skips the restore, fails).
  **Shadow copies after `applyLoads()`.** The impulse changes the holder's velocity; the shadow
  copies on other processes keep the old one until the next synchronization, and
  `HardContactAndFluid` constructs contacts (`detector_.findContacts()`) before it synchronizes
  velocities in the solve: `Contact::Contact()` reads both bodies' velocities and selects the
  restitution (normal relative velocity) and static or dynamic friction (tangential relative
  velocity). So `applyLoads()` marks the world, and the next `advance()` synchronizes before its
  first pe step. A free body is unaffected (the synchronization only sends states).
  `pe-coupling-mpi-dd-friction-2`: two touching spheres on both sides of a slab plane, static
  friction 0.9, dynamic 0.05, the contact constructed by the process holding the shadow copy;
  the velocities agree with one process to 1e-6 (pe relaxes contacts between processes, so not
  bitwise); without the synchronization the static coefficient is chosen and the result differs
  by far more.
- **`setKinematicState()`** works on local bodies, also on bodies with shadow copies (the
  shadows follow at the next `advance()`), to a position in the local or a connected neighbouring
  subdomain: pe's synchronization migrates bodies to neighbours only and deletes a body no
  neighbour takes (an outflow). Refused ("not implemented yet"): a global body (planes
  included), a shadow copy, a position whose owner (pe's tie rule: a point on the far face of a
  neighbour slab belongs to the slab beyond it) is not this process or a neighbour.
- **Checkpoints.** `prepareCheckpoint()` (collective) checks and formats the records of every
  process (all processes throw the message of the lowest-ranked process that found an error, or
  none does) and gathers them on the root (`MPISettings::root()`), which writes them with
  `writeCheckpoint()`: format version 3, records sorted by system id. The prepared text is a
  snapshot: its validity ends with the next call that changes the world or the coupling state
  on any process. The root discards it on its own changes (creation, `addLoad()`,
  `applyLoads()`, `advance()`, `setKinematicState()`, `setLoadHistory()`, `readCheckpoint()`);
  a change on another process is not detected (no collective validation), so write directly
  after preparing. `readCheckpoint()` is collective: every process reads the same text, each
  body must be held by exactly one process, and each record is restored on the process that
  owns its saved position (`Domain::ownsPoint()`, the process a running simulation holds it on;
  exactly one must). A world rebuilt by the creation calls holds a body that migrated after its
  creation elsewhere, possibly several slabs away: such a sphere is moved to the owner with its
  system id, state and both histories: the staying bodies get their saved poses first (so that
  a pending `setKinematicState()` override cannot migrate them), all shadow copies are dropped,
  the holder destroys the moving sphere, one synchronization delivers the removals, and the
  owner creates the sphere as a LOCAL body (instantiated, the remote flag cleared, added to the
  world, which makes it the owner, as a migrated body arrives) and writes its state through the
  new pointer; its shadow copies follow at the synchronization of the next `advance()`. An
  exception during this part of the commit is fatal for the run.
  Tested by `pe-coupling-mpi-dd-4` (a restore three slabs away, continued bit for bit; positions
  exactly on a plane go to the lower rank; an unknown id is refused), `pe-coupling-mpi-dd-restart-4`
  (a fresh process set: the sphere created in slab 0, its step-80 checkpoint two slabs away
  restored on process 2 as a local, non-remote body of that process, the history read back bit
  for bit, steps 81-120 bit for bit against the uninterrupted 4-process run, including the
  contact with a global wall, which pe resolves only for a local body) and
  `pe-coupling-mpi-dd-mixed-4` (one sphere moved back over two slabs, another with a pending
  override into a neighbour: both restored as local bodies of process 0 at their saved poses).
  All domain-decomposed tests also require that pe's logs hold no `[ERROR` line, and they are
  run once more with pe's internal assertions enabled (`PE_NDEBUG=OFF`). A global finite body is refused on several processes. On one process
  both functions are unchanged.

The names avoid assuming that every process holds every body (`Selection::movable` means
*local* movable bodies).

## Changes to pe itself

The coupling API needed a few small changes in pe; all existing tests pass with them.

- **Sphere-inner cylinder contacts (`MaxContacts::collideSphereInnerCylinder()`).** The contact
  points lacked the cylinder's position (correct only for a cylinder centred at the origin) and
  the end-cap contact points sat at the cylinder's mid-plane (local x = dist/2 instead of the
  cap), which put the friction of a cap contact at the wrong lever arm. Both are fixed; the
  lateral contact of a cylinder centred at the origin is computed with the same expressions as
  before (bit for bit), a sphere on the axis no longer gets a lateral contact with a zero
  normal. Native setups with an inner cylinder that is not centred at the origin (e.g. the EL
  terminal-velocity cylinder wall) get the corrected contact points.
- **Lubrication parameters (`pe/core/lubrication/Params.h`).** `ParameterSet`,
  `currentParameters()`, `checkParameters()`, `applyParameters()`: the native setup and
  `Engine::configureLubrication()` validate and install through them.

- **System ids of global bodies without MPI (`pe/core/UniqueID.h`).** pe drew local and global
  ids from two counters that both start at 0; with MPI the global ones carry a different prefix,
  but without MPI (no prefix bits) the first global body (created in `pe_GLOBAL_SECTION`) and
  the first local body both got id 0, and `BodyStorage` asserted (debug) or overwrote its id
  lookup (release). `createGlobal()` now draws from the local counter when there are no prefix
  bits. MPI builds are unchanged (they always have prefix bits, also on one process). Nothing
  in pe decodes ids; pe's own checkpoint stores both counters and the ids, so it stays
  consistent. Tested by `pe-coupling-world` (mixed creation, lookup, removal).
- **Id counters on reading an older binary checkpoint (`src/core/BodyBinaryReader.cpp`).** A
  file written before the change above carries two independent counters (e.g. one global
  sphere: id 0, local counter 0, global counter 1); after restoring them, the next body would
  get id 0 again. Without prefix bits the reader now continues the shared counter after the
  larger of the two (every restored id is below the counter it was drawn from). Tested by
  `pe-coupling-world` with a freshly written file patched into the old counter layout. The
  repair covers the same-layout case only: a reader without prefix bits reading a file written
  without prefix bits. Reading pe binary checkpoints across builds (e.g. an old serial file
  read by a one-process MPI build, whose ids carry prefix bits) is outside the scope of this
  stage. (A file from an old build that held local and global bodies already carried
  duplicate ids; that cannot be repaired on reading.)
- **Ellipsoid bounding box after a change of orientation (`src/core/rigidbody/Ellipsoid.cpp`).**
  `setOrientation()` (both overloads) and the in-place `rotate()` overloads updated the
  quaternion and rotation matrix but not the bounding box (the code was copied from the
  sphere, whose box does not depend on the orientation), so a rotated ellipsoid reported, and
  was filed in the hash grid with, the box of its old orientation until the next step. They now
  recompute the box and signal the rotation as Box does. Box, capsule, cylinder, inner
  cylinder, union and plane already did. Triangle meshes and inner meshes call the recompute
  too, but it could still use stale vertices; see the next item. Tested by `pe-coupling-world`.
- **Accessors for the body-level fluid-force history (`pe/core/rigidbody/RigidBody.h`).**
  `hasPrevFluidForce()`, `getPrevFluidForce()`, `getPrevFluidTorque()` and
  `setPrevFluidForce( has, force, torque )` expose the state `applyFluidForces()` relaxes
  against, so the coupling checkpoint can save and restore it (see "Checkpoint"). Nothing else
  changed in `RigidBody`.
- **Quaternion equality and the triangle-mesh vertex cache (`pe/math/Quaternion.h`,
  `src/core/rigidbody/TriangleMeshBase.cpp`, `src/core/rigidbody/InnerMeshBase.cpp`).**
  `operator==` for quaternions compared component 2 twice and never component 3, so two
  quaternions differing only in `k` compared equal (e.g. +45 and -45 degrees about z). The
  world-space vertex cache of triangle meshes and inner meshes used that operator, and pe's
  tolerant vector equality, to decide whether it was current. A mesh turned about z at a fixed
  centre therefore kept its old vertices and its old bounding box, and both query methods
  classified it wrongly (the containment test rejects points outside the box first). The
  operator now compares all four components (still with pe's tolerance); the cache is current
  only if position and orientation are the same values, zeros with the same sign, as those it
  was filled with (a tolerant test also keeps it stale for changes below the tolerance; one
  helper, `src/core/rigidbody/VertexCachePose.h`, compares values and signs, not storage, so
  the padding of a `long double` plays no role). The two caches were the only users of
  quaternion `==`/`!=` in the library and the tests (found by compiling the serial and the MPI
  tree with the operators marked deprecated; a text search finds none in the examples either).
  Tested by `pe-coupling-world`.
- `appliesGravity` / `appliesBuoyancy` declarations in the three hard-contact collision
  systems; `setPredictionDiagnostics()` in `HardContactAndFluid` (default on).
- `povray::Writer::setTexture( ConstInnerMeshID, ... )` was declared and called but never
  defined, so no executable could link against pe's shared library; it is now defined.

## Relation to the extern "C" interface

| | extern "C" interface (`pe/interface/*.h`) | `pe::coupling` |
|---|---|---|
| Client | FeatFloWer (Fortran) | C++ CFD codes (FEAT3) |
| Body identity | indices into pe's storage, 64-bit ids as 8 `short`s | `std::uint64_t` system id |
| State | process-wide globals | the Engine object |
| Case setup | one `setupXxx`/`setupXxxSerial` per case | the CFD code builds the world through the API (or calls a setup, the Engine works on any world) |
| Relaxation, substeps | from `SimulationConfig` / hard-coded in the step functions | arguments of `applyLoads()` / `advance()` |
| Console output | per call in places | none |
| Point classification | `pointInsideParticles*()`, `pointOwners*()` | `owner()`, `owners()`, `classify()`, `contains()`, `containsPoints()` — same code (`src/interface/PointOwnership.h`) |

The extern "C" interface is unchanged. Both can be linked into one program; they share pe's
world, so mixing them on the same world is possible but the Engine's previous loads know only
about loads applied through `applyLoads()`.

## Deliberately not there (yet)

- Parallel coupling: load synchronization across processes, loads on shadow copies, migration
  of the load history, checkpoints of a decomposed world.
- Unresolved Euler-Lagrange coupling (hydro state, drag closures).
- Creation of shapes other than spheres and planes, body destruction, joints (use native pe).
- Case setup functions, configuration files, output writers (VTK, POV-Ray), logging.
- Lubrication on several processes; a local mesh width (one scalar per world only); lubrication
  at the end caps of cylinder walls.
- Cylinder walls and wall loads on several processes.
- Sleep-mode checkpoints.

## Tests

All in `tests/interface/`, each scenario in its own process, label `coupling`
(see [tests/interface/README.md](../../tests/interface/README.md)):

| CTest | What |
|---|---|
| `pe-coupling-header-standalone-*` | each header compiled alone by the bare compiler, and after `<mpi.h>` |
| `pe-coupling-header`, `pe-coupling-header-mpi-h` | a TU with only the header (and `<mpi.h>`) links, queries the build info and (serial) drives an Engine |
| `pe-coupling-shared-smoke` | the same program linked against `libpe.so` (configured with `PE_LIBRARY_TYPE=BOTH`) |
| `pe-coupling-detection` | the dispatch templates with stand-in types lacking every member; `unknown` vs declared false |
| `pe-coupling-build-info`, `-fluid`, `-plain` | build info and setting support under the three solvers, throwing setters, range checks, the effect of each contact parameter, one Engine per process |
| `pe-coupling-world` | creation, enumeration of native and API bodies of every shape, state, volume (and its cache), override, pe's quaternion tolerance, lookup after add/destroy, creation-time validation, distinct ids for global and local bodies, a native binary checkpoint in the old counter layout |
| `pe-coupling-classification` | analytic owners, spatial index vs exhaustive with an active grid, ownership rule, `containsPoints`, invalid points, after motion with and without refresh, legacy queries and flags agree |
| `pe-coupling-loads` | accumulation (overflow refused, earlier sum intact), relaxation arithmetic bit for bit, first-load rule for a body loaded late, untouched bodies, history of a temporarily fixed body (with and without another body, across a checkpoint), no-op and double application, no checkpoint between `applyLoads()` and `advance()` (also across a handle replacement; after a native reload until `acknowledgeWorldReload()`), native force/torque slots block checkpoints, clear, guards |
| `pe-coupling-fluid` | `HardContactAndFluid`: buoyant first step, settling on a plane, substeps, no stdout output while a trigger sees the caller's CFD rank |
| `pe-coupling-feat-equivalence` | bit-for-bit equality with the replicated FEAT3 wrapper |
| `pe-coupling-checkpoint-write`/`-restart`, `-pile-write`/`-pile-restart` | restart in a second process bit for bit (three spheres and a moving fixed sphere; a 64-sphere pile) |
| `pe-coupling-checkpoint-shake-write`/`-shake-restart` | characterisation: cell exchanges before multi-contact, restart only up to round-off |
| `pe-coupling-checkpoint-history-write`/`-history-restart` | characterisation: bodies created and destroyed after stepping began, grid inactive, restart only up to round-off |
| `pe-coupling-plane-geometry` | characterisation: the stored normal of a tilted plane at rest changes in its first step |
| `pe-coupling-checkpoint-errors` | error paths against a differing live state with a pending load (nothing may change), worlds out of scope (union, planes moving or rotating at 0.01 and at a sub-tolerance 1e-9), stream settings (hex, noskipws, pending width, fill, comma locale), build without checkpoint support |
| `pe-coupling-lubrication-api`/`-off`/`-native` | lubrication through the API and through pe's native setup (a JSON deck with the blend fraction, read by `loadFromFile()`): the same trajectory bit for bit; slower approaches of a sphere pair and of a sphere to a plane than off |
| `pe-coupling-lubrication-refuse`, `-nostage` | the refusals (invalid values, clamp without mesh width, after the first body; nothing changes), the getter; a solver without the stage refuses an enabled model |
| `pe-coupling-lubrication-plane-legacy-write`/`-read`, `-full-*` | a sphere above a plane created before it, the gap in the outer band of the plane's box: the first step sees the pair, a restart in a fresh process continues bit for bit (legacy and kroupa2016) |
| `pe-coupling-lubrication-models` | `full` and `legacy` read back through `lubrication()` and give trajectories different from `deficit`'s |
| `pe-coupling-walls-api`, `-contact` | cylinder walls: the orientation to 4 eps for axes close to +x and -x, along the axes and inclined, the rotation axis, the wall flag, the registry after a world clear, refusals; a sphere pressed against the bob, the inner cylinder's lateral surface and its end cap, at rest and rotating with +-Omega (dragged along the surface velocity, spin from the contact point) |
| `pe-coupling-walls-shortcap` | a sphere in an inner cylinder of length 0.015020 (radius 0.0075, both end caps within the contact band), gravity +x and -x: it stays inside |
| `pe-coupling-walls-positivegap` | a sphere moving towards the lateral surface from a gap of 1e-3 (between contactThreshold and wallThreshold): the contact acts in that step, the same bit for bit with lubrication off and kroupaDeficit |
| `pe-coupling-walls-lubrication` | the wall contact cases with the wall rotating, 60 steps: bit for bit the same with lubrication off and with `kroupaDeficit` |
| `pe-coupling-walls-cpwrite`/`-cpread` | a restart with a rotating bob and an inner cylinder bit for bit |
| `pe-coupling-wall-load-weight`, `-plainweight` | `wallLoad()`: zero before the first step, the refusals; a sphere settled on a plane: the wall force equals the weight (substeps 1 and 4; `HardContactAndFluid` and `HardContactSemiImplicitTimesteppingSolvers`), the torque about the plane's anchor |
| `pe-coupling-wall-load-angmom` | a sphere pressed by a radial load against a rotating bob, no fluid: axial torque impulse plus angular momentum change zero to round-off, per step and summed |
| `pe-coupling-wall-load-lubplane` | a sphere approaching a plane with lubrication: the wall's lubrication force and torque are minus the sphere's (substeps 1 and 4), no contact part |
| `pe-coupling-wall-load-cylformula` | `cylinderWallTerms`: the one-step force of a sphere approaching the bob (R/a = 10, 20) and the outer wall against 6 pi mu V a^2 g / h0 within the log terms, and against the full wall coefficient with g within the exponential update; none without the switch; R/a = 1000 within 2 a/R of a plane; 2 a > R excluded; the wall load holds the reaction; the explicit-capped scheme, the legacy model and the pair coefficient (wall terms off) carry the factor; the deficit vanishes at the cutoff; no pair beyond the end of the cylinder or for a sphere on the axis; the bob's box padded only with the switch; the model functions directly |
| `pe-coupling-wall-load-cyltangential` | a sphere at rest next to a rotating bob: dragged along the surface velocity with the switch, at rest without; the bob's lubrication torque balances the sphere's angular momentum change |
| `pe-coupling-wall-load-cylband` | both edges of the blend band of a sphere-cylinder pair (bob and outer wall, f = 0.2 and 0.5, the wall created first): just inside the end of the ramp lubricated, just beyond it bit for bit as off; below the start bit for bit as a sharp band, above it different |
| `pe-coupling-wall-load-cylsliding` | a rotating bob (R/a = 10, 1000) and a rotating outer wall drag a sphere at rest as a plane past which the sphere moves: the force and the torque about the sphere's centre (equal magnitude, the outer wall's opposite) against independent values of the deck (kroupa2016 and kroupaDeficit, both schemes, to 1e-6); none for a sphere moving with the surface |
| `pe-coupling-wall-load-symmetry`, `-symkeep` | symmetry walls: no lubrication pair, frictionless hard contact, normal wall load only; ordinary walls in the same world unchanged; the attribute kept across a handle replacement, the record of a destroyed wall dropped when the attribute is set |
| `pe-coupling-wall-load-opnormal`, `-plainopnormal` | both orthogonal-projection relaxation models, `HardContactAndFluid` and `HardContactSemiImplicitTimesteppingSolvers` (compiled into these two targets only): a purely normal impact on a symmetry plane (friction 0.5): finite, the normal velocity stopped to the relaxation's convergence (below 1e-3 of the impact speed), no tangential velocity, bit for bit the impact on an ordinary plane; a sphere touching the plane and leaving it (purely normal; sliding and spinning) on a symmetry plane and on a plane of friction 0: velocity and spin kept exactly, no wall load (no tensile impulse) |
| `pe-coupling-wall-load-nativefirst`, `-movable`, `-refuse` | the first native world step with the bob created first (pair found at the end of the band); a movable cylinder forms no pair; `wallLoad()` and `setSymmetryWall()` refused by `HardContactEulerLagrange` |
| `pe-coupling-wall-load-planefirst-native`, `-planefirst-engine` | each in a fresh process: a plane z = 0 created before the first sphere, f = 0.5, the pair just inside the end of the band: the first native world step misses it (bit for bit as off), the second finds it; the first `advance()` finds it; the plane's box stays bounded (1e-8 at creation, padded after the first step), so the pair is found through the padding |
| `pe-coupling-wall-load-cpwrite`/`-cpread` | a plane, a rotating bob and a sphere with the cylinder terms: the restart continues the states and both wall loads bit for bit; no wall load after `readCheckpoint()` until `advance()` |
| `pe-coupling-wall-load-api`/`-native` | the cylinder terms through the API and through a JSON deck with `lubricationCylinderWallTerms_`: the same trajectory and bob torque bit for bit |
| `pe-coupling-mpi`, `pe-coupling-mpi-single` | two ranks: synchronization before the first step (creation only, and after a handle replacement), relaxation across the cut, API planes with equal ids, shadow copies reported and classified, refusals, exclusive section; one rank: fully functional, a sphere resting on an API plane |

## Related notes

- [pe-interface-serial-mode.md](pe-interface-serial-mode.md): the extern "C" interface, serial
  mode and force synchronization by the CFD side.
- [euler-lagrange-solver-conventions.md](euler-lagrange-solver-conventions.md): the body-force
  semantics of the two fluid-coupled solvers.
- [hash-grids-algorithm.md](hash-grids-algorithm.md): the coarse detector behind
  `QueryMethod::spatialIndex`.
- [plane-conventions.md](plane-conventions.md), [rigid-body-documentation.md](rigid-body-documentation.md).
