#ifndef GEOLIB_IO_IMPORT_HPP_
#define GEOLIB_IO_IMPORT_HPP_

#include "geolib/datatypes.hpp"

namespace geo
{

namespace io
{

ShapePtr readMeshFile(const std::string& filename, const geo::Vec3& scale);

ShapePtr readMeshFile(const std::string& filename, double scale = 1.0)
{
    return readMeshFile(filename, geo::Vec3(scale));
}

} // namespace io

} // namespace geo

#endif
