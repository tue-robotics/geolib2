#ifndef GEOLIB_IO_EXPORT_HPP_
#define GEOLIB_IO_EXPORT_HPP_

#include "geolib/datatypes.hpp"

#include <string>

namespace geo
{

namespace io { bool writeMeshFile(const std::string& filename, const Shape& shape, std::string format = ""); }

} // namespace geo

#endif
