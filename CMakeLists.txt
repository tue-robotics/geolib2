cmake_minimum_required(VERSION 3.5)
project(geolib2)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Werror=all)
  add_compile_options(-Wextra -Werror=extra)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(image_geometry REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(tf2 REQUIRED)

set(CMAKE_POLICY_DEFAULT_CMP0012 NEW)  # Fixed in Assimp 5.1.0, but is not released on Ubuntu Focal
find_package(assimp REQUIRED)

# Work around broken Assimp CMake packages on Ubuntu Focal (20.04), which may
# export an unusable imported target with invalid include dirs and no library
# location. Resolve the actual library and include directory directly instead.
find_path(GEOLIB_ASSIMP_INCLUDE_DIR
  NAMES
    assimp/Exporter.hpp
    assimp/Importer.hpp
    assimp/aiScene.h
    assimp/scene.h
  HINTS
    ${assimp_INCLUDE_DIRS}
    ${ASSIMP_INCLUDE_DIRS}
)
find_library(GEOLIB_ASSIMP_LIBRARY
  NAMES assimp
  HINTS
    ${assimp_LIBRARY_DIRS}
    ${ASSIMP_LIBRARY_DIRS}
)

if(NOT GEOLIB_ASSIMP_INCLUDE_DIR)
  message(FATAL_ERROR "Could not find the Assimp include directory")
endif()
if(NOT GEOLIB_ASSIMP_LIBRARY)
  message(FATAL_ERROR "Could not find the Assimp library")
endif()
find_package(console_bridge REQUIRED)
find_package(OpenCV REQUIRED)

# to show header files in Qt Creator
file(GLOB_RECURSE HEADER_FILES include/*.hpp)

## Declare a cpp library
add_library(geolib SHARED
  ${HEADER_FILES}

  src/Box.cpp
  src/CompositeShape.cpp
  src/HeightMap.cpp
  src/HeightMapNode.cpp
  src/Mesh.cpp
  src/Octree.cpp
  src/OctreeNode.cpp
  src/Ray.cpp
  src/Shape.cpp
  src/Triangle.cpp
  src/io/export.cpp
  src/io/import.cpp
  src/ros/msg_conversions.cpp
  src/sensors/DepthCamera.cpp
  src/sensors/LaserRangeFinder.cpp
  src/serialization.cpp
  src/shapes.cpp
  src/visualization.cpp
)

target_include_directories(geolib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_include_directories(geolib SYSTEM PUBLIC
  ${geometry_msgs_INCLUDE_DIRS}
  ${image_geometry_INCLUDE_DIRS}
  ${sensor_msgs_INCLUDE_DIRS}
  ${shape_msgs_INCLUDE_DIRS}
  ${tf2_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)
target_include_directories(geolib SYSTEM PRIVATE
  ${GEOLIB_ASSIMP_INCLUDE_DIR}
  ${console_bridge_INCLUDE_DIRS}
)

target_link_libraries(geolib
  ${GEOLIB_ASSIMP_LIBRARY}
  geometry_msgs::geometry_msgs__rosidl_generator_cpp
  image_geometry::image_geometry
  sensor_msgs::sensor_msgs__rosidl_generator_cpp
  shape_msgs::shape_msgs__rosidl_generator_cpp
  tf2::tf2
  ${console_bridge_LIBRARIES}
  ${OpenCV_LIBRARIES}
)

# ------------------------------------------------------------------------------------------------
#                                                TOOLS
# ------------------------------------------------------------------------------------------------

add_executable(height-map-to-file tools/height_image_to_file.cpp)
target_link_libraries(height-map-to-file geolib)

add_executable(height-map-to-shape tools/height_image_to_shape.cpp)
target_link_libraries(height-map-to-shape geolib)

add_executable(show tools/show.cpp)
target_link_libraries(show geolib)

# ------------------------------------------------------------------------------------------------
#                                                TESTS
# ------------------------------------------------------------------------------------------------

find_package(code_profiler REQUIRED)

add_executable(test_geolib test/test_geolib.cpp)
target_link_libraries(test_geolib geolib code_profiler::code_profiler)

add_executable(test_geolib_lrf test/test_geolib_lrf.cpp)
target_link_libraries(test_geolib_lrf geolib)

add_executable(test_matrix test/test_matrix.cpp)
target_link_libraries(test_matrix geolib)

# ------------------------------------------------------------------------------------------------
#                                               INSTALL
# ------------------------------------------------------------------------------------------------

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  TARGETS geolib
  EXPORT export_geolib
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  TARGETS
    height-map-to-file
    height-map-to-shape
    show
    test_geolib
    test_geolib_lrf
    test_matrix
  DESTINATION lib/${PROJECT_NAME}
)

# ------------------------------------------------------------------------------------------------
#                                               EXPORT
# ------------------------------------------------------------------------------------------------

ament_export_targets(export_geolib HAS_LIBRARY_TARGET)
ament_export_dependencies(assimp console_bridge geometry_msgs image_geometry sensor_msgs shape_msgs tf2 OpenCV)

# ------------------------------------------------------------------------------------------------
#                                               UNIT TESTS
# ------------------------------------------------------------------------------------------------

if(BUILD_TESTING)
  find_package(tue_lint_config REQUIRED)
  find_package(ament_cmake_clang_format REQUIRED)
  find_package(ament_cmake_clang_tidy REQUIRED)
  find_package(ament_cmake_lint_cmake REQUIRED)
  find_package(ament_cmake_xmllint REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)

  ament_clang_format(
    CONFIG_FILE ${tue_lint_config_DIR}/../config/.clang-format
    --clang-format-version=21
  )
  ament_clang_tidy(
    CONFIG_FILE ${tue_lint_config_DIR}/../config/.clang-tidy
    --clang-tidy-version=21
    ${CMAKE_CURRENT_SOURCE_DIR} ${CMAKE_BINARY_DIR}/compile_commands.json)
  ament_lint_cmake(MAX_LINE_LENGTH 120 "--filter=
    +convention/filename,
    +linelength,
    +package/consistency,
    +package/stdargs,
    +readability/logic,
    +readability/mixedcase,
    +readability/wonkycase,
    +syntax,+whitespace/eol,
    +whitespace/extra,
    +whitespace/indent,
    +whitespace/mismatch,
    +whitespace/newline,
    +whitespace/tabs"
  )
  ament_xmllint(MAX_LINE_LENGTH 120)

  ament_add_gtest(test_box test/test_box.cpp)
  target_link_libraries(test_box geolib)

  ament_add_gtest(test_collision test/test_collision.cpp)
  target_link_libraries(test_collision geolib)

  ament_add_gtest(test_composite_shape test/test_composite_shape.cpp)
  target_link_libraries(test_composite_shape geolib)

  ament_add_gtest(test_shape test/test_shape.cpp)
  target_link_libraries(test_shape geolib)

  ament_add_gtest(test_heightmap_octree test/test_heightmap_octree.cpp)
  target_link_libraries(test_heightmap_octree geolib)

  ament_add_gtest(test_lrf test/test_lrf.cpp)
  target_link_libraries(test_lrf geolib)

  ament_add_gtest(test_math_types test/test_math_types.cpp)
  target_link_libraries(test_math_types geolib)

  ament_add_gtest(test_sensors test/test_sensors.cpp)
  target_link_libraries(test_sensors geolib)
endif()

ament_package()
