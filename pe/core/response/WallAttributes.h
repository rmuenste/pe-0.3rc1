//=================================================================================================
/*!
 *  \file pe/core/response/WallAttributes.h
 *  \brief Per-wall attributes of the contact model (symmetry walls)
 *
 *  A symmetry wall stands for a symmetry plane of the surrounding fluid problem: a sphere at it meets
 *  its own mirror image, so the wall has (i) no lubrication pair with any sphere (the detection
 *  creates no lubrication contact with it, whatever the model), and (ii) frictionless hard contacts
 *  (the solvers with a lubrication stage use a zero friction coefficient for every contact with it,
 *  whatever the materials say). Everything else of the wall stays: its hard contacts, its wall load.
 *
 *  Part (ii) is implemented by the solvers that declare honoursSymmetryWalls
 *  (HardContactAndFluid, HardContactSemiImplicitTimesteppingSolvers); the coupling API refuses to
 *  mark a wall with any other solver.
 *
 *  The attribute is set through the coupling API (pe::coupling::Engine::setSymmetryWall()); it is
 *  process-global state keyed by the wall's system id, not part of any checkpoint. The hot paths
 *  test anySymmetry() inline before the lookup isSymmetry().
 */
//=================================================================================================

#ifndef _PE_CORE_RESPONSE_WALLATTRIBUTES_H_
#define _PE_CORE_RESPONSE_WALLATTRIBUTES_H_

#include <pe/util/Types.h>

#include <vector>

namespace pe {

namespace wallattr {

namespace detail {
extern bool anySymmetryFlag;  //!< True while at least one body carries the attribute
}  // namespace detail

//! True if any body is a symmetry wall (read in the hot paths before the lookup).
inline bool anySymmetry() { return detail::anySymmetryFlag; }

//! Marks (or unmarks) the body with the given system id as a symmetry wall.
void setSymmetry( id_t body, bool on );

//! True if the body with the given system id is a symmetry wall.
bool isSymmetry( id_t body );

//! The system ids of all bodies that carry the attribute (ascending).
std::vector<id_t> symmetryWalls();

//! Removes every attribute.
void clear();

}  // namespace wallattr

}  // namespace pe

#endif
