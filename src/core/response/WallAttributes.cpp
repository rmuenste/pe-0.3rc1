//=================================================================================================
/*!
 *  \file src/core/response/WallAttributes.cpp
 *  \brief Per-wall attributes of the contact model (symmetry walls)
 */
//=================================================================================================

#include <pe/core/response/WallAttributes.h>

#include <set>

namespace pe {

namespace wallattr {

namespace detail {
bool anySymmetryFlag = false;
}  // namespace detail

namespace {
std::set<id_t>& symmetryWalls()
{
   static std::set<id_t> walls;
   return walls;
}
}  // namespace

void setSymmetry( id_t body, bool on )
{
   if( on ) symmetryWalls().insert( body );
   else     symmetryWalls().erase( body );
   detail::anySymmetryFlag = !symmetryWalls().empty();
}

bool isSymmetry( id_t body )
{
   return detail::anySymmetryFlag && symmetryWalls().count( body ) != 0;
}

void clear()
{
   symmetryWalls().clear();
   detail::anySymmetryFlag = false;
}

}  // namespace wallattr

}  // namespace pe
