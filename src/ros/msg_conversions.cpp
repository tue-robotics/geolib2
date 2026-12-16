#include "geolib/ros/msg_conversions.hpp"
#include "geolib/datatypes.hpp"
#include "geolib/Mesh.hpp"
#include "geolib/sensors/DepthCamera.hpp"
#include <geometry_msgs/msg/point.hpp> // NOLINT(misc-include-cleaner)
#include <sensor_msgs/msg/camera_info.hpp> // NOLINT(misc-include-cleaner)
#include <shape_msgs/msg/mesh.hpp> // NOLINT(misc-include-cleaner)
#include <shape_msgs/msg/mesh_triangle.hpp> // NOLINT(misc-include-cleaner)

#include <vector>

namespace geo
{

void convert(const geo::Mesh& m, shape_msgs::msg::Mesh& msg) // NOLINT(misc-include-cleaner)
{
    const std::vector<Vector3>& points = m.getPoints();
    const std::vector<TriangleI>& triangles = m.getTriangleIs();

    for (const auto& it : points)
    {
        geometry_msgs::msg::Point point; // NOLINT(misc-include-cleaner)
        convert(it, point);
        msg.vertices.push_back(point);
    }

    for (auto triangle : triangles)
    {
        shape_msgs::msg::MeshTriangle meshtriangle; // NOLINT(misc-include-cleaner)
        convert(triangle, meshtriangle);
        msg.triangles.push_back(meshtriangle);
    }
}

void convert(const geo::DepthCamera& cam_model, sensor_msgs::msg::CameraInfo& msg) // NOLINT(misc-include-cleaner)
{
    // Distortion model and parameters
    msg.distortion_model = "plumb_bob";
    msg.d.resize(5, 0);

    // Intrinsic camera matrix for the raw (distorted) images.
    //     [fx  0 cx]
    // K = [ 0 fy cy]
    //     [ 0  0  1]
    msg.k[0] = cam_model.getFocalLengthX();
    msg.k[1] = 0;
    msg.k[2] = cam_model.getOpticalCenterX();
    msg.k[3] = 0;
    msg.k[4] = cam_model.getFocalLengthY();
    msg.k[5] = cam_model.getOpticalCenterY();
    msg.k[6] = 0;
    msg.k[7] = 0;
    msg.k[8] = 1;

    // Rectification matrix (stereo cameras only)
    msg.r[0] = 1;
    msg.r[1] = 0;
    msg.r[2] = 0;
    msg.r[3] = 0;
    msg.r[4] = 1;
    msg.r[5] = 0;
    msg.r[6] = 0;
    msg.r[7] = 0;
    msg.r[8] = 1;

    // Projection/camera matrix
    //     [fx'  0  cx' Tx]
    // P = [ 0  fy' cy' Ty]
    //     [ 0   0   1   0]
    msg.p[0] = cam_model.getFocalLengthX();
    msg.p[1] = 0;
    msg.p[2] = cam_model.getOpticalCenterX();
    msg.p[3] = cam_model.getOpticalTranslationX();
    msg.p[4] = 0;
    msg.p[5] = cam_model.getFocalLengthY();
    msg.p[6] = cam_model.getOpticalCenterY();
    msg.p[7] = cam_model.getOpticalTranslationY();
    msg.p[8] = 0;
    msg.p[9] = 0;
    msg.p[10] = 1;
    msg.p[11] = 0;

    // TODO: add width and height field to DepthCamera
    msg.width = cam_model.width();
    msg.height = cam_model.height();

    msg.binning_x = 1;
    msg.binning_y = 1;
}

} // namespace geo
