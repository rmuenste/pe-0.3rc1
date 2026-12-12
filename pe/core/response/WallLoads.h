//=================================================================================================
/*!
 *  \file pe/core/response/WallLoads.h
 *  \brief Accumulation of the impulses that fixed bodies (walls) receive from the other bodies
 *
 *  The hard-contact solvers with a lubrication stage (HardContactAndFluid and
 *  HardContactSemiImplicitTimesteppingSolvers) report here, per pe step, the final impulse of
 *  every hard contact with a fixed body and the lubrication stage every lubrication impulse with
 *  a fixed body: the impulse the FIXED body receives (minus the one on its partner) and its
 *  angular impulse about the fixed body's position (the lever arm crossed with the impulse, plus
 *  the pure lubrication torque on that side). A fixed body has zero inverse mass and inertia, so
 *  pe does not move it; the impulses it receives exist only here.
 *
 *  Opt-in (disabled by default): with the accumulation off nothing is recorded, and the
 *  accumulation never changes a result (it only reads the solvers' impulses). The coupling
 *  Engine enables it, clears it at the start of advance() and reads it at the end (the sum over
 *  the substeps divided by the advanced time is the time-averaged wall load).
 *
 *  CONCURRENCY CONTRACT: process-global state, written from the (single-threaded) solver step.
 */
//=================================================================================================

#ifndef _PE_CORE_RESPONSE_WALLLOADS_H_
#define _PE_CORE_RESPONSE_WALLLOADS_H_

#include <pe/math/Vector3.h>
#include <pe/system/Precision.h>
#include <pe/util/Types.h>

#include <map>

namespace pe {

namespace wallloads {

//*************************************************************************************************
/*!\brief The impulses one fixed body received, split by origin.
 *
 * The angular impulses are about the fixed body's position (its centre of mass: a cylinder's
 * centre on its axis, a plane's reference point) at the time of the impulse.
 */
struct Record {
   Vec3 contactLinear;       //!< Sum of the hard-contact impulses received.
   Vec3 contactAngular;      //!< Sum of their angular impulses about the body's position.
   Vec3 lubricationLinear;   //!< Sum of the lubrication impulses received.
   Vec3 lubricationAngular;  //!< Sum of their angular impulses (lever arm and pure torque).
};
//*************************************************************************************************

namespace detail {
extern bool enabledFlag;  //!< Mirror of the switch; write via setEnabled()
}  // namespace detail

//! True while the accumulation is on (read in the solver's hot path).
inline bool isEnabled() { return detail::enabledFlag; }

//! Switches the accumulation on or off (off: nothing is recorded; the records stay).
void setEnabled( bool on );

//! Removes every record.
void clear();

//! Adds a hard-contact impulse received by the fixed body \a body (system id).
void addContact( id_t body, const Vec3& impulse, const Vec3& angularImpulse );

//! Adds a lubrication impulse received by the fixed body \a body (system id).
void addLubrication( id_t body, const Vec3& impulse, const Vec3& angularImpulse );

//! The records, by system id (a fixed body without any impulse has no record).
const std::map<id_t, Record>& records();

}  // namespace wallloads

}  // namespace pe

#endif
