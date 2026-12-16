#ifndef GEOLIB_SHAPES_HPP_
#define GEOLIB_SHAPES_HPP_

#include "geolib/datatypes.hpp"

#include <vector>

namespace geo
{

void createCylinder(geo::Shape& shape, double radius, double height, unsigned int num_corners = 20);

// The points should be in clock-wise order, e.g., [ (-1, 1), (1, 1), (1, -1), (-1, -1) ]
void createConvexPolygon(geo::Shape& shape, const std::vector<geo::Vec2>& points, double height);

} // end namespace geo

#endif
