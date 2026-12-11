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
std::set<id_t>& symmetryWallSet()
{
   static std::set<id_t> walls;
   return walls;
}
}  // namespace

void setSymmetry( id_t body, bool on )
{
   if( on ) symmetryWallSet().insert( body );
   else     symmetryWallSet().erase( body );
   detail::anySymmetryFlag = !symmetryWallSet().empty();
}

bool isSymmetry( id_t body )
{
   return detail::anySymmetryFlag && symmetryWallSet().count( body ) != 0;
}

std::vector<id_t> symmetryWalls()
{
   return std::vector<id_t>( symmetryWallSet().begin(), symmetryWallSet().end() );
}

void clear()
{
   symmetryWallSet().clear();
   detail::anySymmetryFlag = false;
}

}  // namespace wallattr

}  // namespace pe
