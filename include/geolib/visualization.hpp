#ifndef GEOLIB_SERIALIZATION_HPP_
#define GEOLIB_SERIALIZATION_HPP_

#include "datatypes.hpp"

#include <iostream>

namespace geo
{

class visualization
{

public:
    static void showKinect(const ShapeConstPtr& shape, double canvas_width, double canvas_height);
};

} // namespace geo

#endif
