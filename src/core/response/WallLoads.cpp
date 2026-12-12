//=================================================================================================
/*!
 *  \file src/core/response/WallLoads.cpp
 *  \brief Accumulation of the impulses that fixed bodies (walls) receive from the other bodies
 */
//=================================================================================================

#include <pe/core/response/WallLoads.h>

namespace pe {

namespace wallloads {

namespace detail {
bool enabledFlag = false;   // opt-in: the coupling Engine switches it on
}  // namespace detail

namespace {
std::map<id_t, Record>& store()
{
   static std::map<id_t, Record> records;
   return records;
}
}  // namespace

void setEnabled( bool on )
{
   detail::enabledFlag = on;
}

void clear()
{
   store().clear();
}

void addContact( id_t body, const Vec3& impulse, const Vec3& angularImpulse )
{
   Record& r( store()[body] );
   r.contactLinear  += impulse;
   r.contactAngular += angularImpulse;
}

void addLubrication( id_t body, const Vec3& impulse, const Vec3& angularImpulse )
{
   Record& r( store()[body] );
   r.lubricationLinear  += impulse;
   r.lubricationAngular += angularImpulse;
}

const std::map<id_t, Record>& records()
{
   return store();
}

}  // namespace wallloads

}  // namespace pe
