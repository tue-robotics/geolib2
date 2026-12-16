#ifndef GEOLIB_ROS_MSG_CONVERSIONS_HPP_
#define GEOLIB_ROS_MSG_CONVERSIONS_HPP_

#include "geolib/datatypes.hpp"
#include "geolib/Mesh.hpp"
#include "geolib/sensors/DepthCamera.hpp"
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/point32.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <geometry_msgs/msg/transform.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <shape_msgs/msg/mesh.hpp>

namespace geo
{

// ------------------------------ TO ROS ------------------------------

/**
 * @brief converting geo::Vector3 to geometry_msgs::msg::Point message
 * @param v geo::Vector3 as input
 * @param msg filled geometery_msgs::msg::Point message as output
 */
inline void convert(const geo::Vector3& v, geometry_msgs::msg::Point& msg)
{
    msg.x = v.x;
    msg.y = v.y;
    msg.z = v.z;
}

/**
 * @brief converting geo::Vector3 to geometry_msgs::msg::Point32 message
 * @param v geo::Vector3 as input
 * @param msg filled geometery_msgs::msg::Point32 message as output
 */
inline void convert(const geo::Vector3& v, geometry_msgs::msg::Point32& msg)
{
    msg.x = v.x;
    msg.y = v.y;
    msg.z = v.z;
}

/**
 * @brief converting geo::Vector3 to geometry_msgs::msg::Vector3 message
 * @param v geo::Vector3 as input
 * @param msg filled geometery_msgs::msg::Vector3 message as output
 */
inline void convert(const geo::Vector3& v, geometry_msgs::msg::Vector3& msg)
{
    msg.x = v.x;
    msg.y = v.y;
    msg.z = v.z;
}

/**
 * @brief converting geo::Quaternion to geometry_msgs::msg::Quaternion
 * @param q geo::Quaternion as input
 * @param msg filled geometery_msgs::msg::Quaternion message as output
 */
inline void convert(const geo::Quaternion& q, geometry_msgs::msg::Quaternion& msg)
{
    msg.x = q.x;
    msg.y = q.y;
    msg.z = q.z;
    msg.w = q.w;
}

/**
 * @brief converting geo::Matrix3 to geometry_msgs::msg::Quaternion
 * @param r geo::Matrix3 as input
 * @param msg filled geometry_msgs::msg::Quaternion message as output
 */
inline void convert(const geo::Matrix3& r, geometry_msgs::msg::Quaternion& msg)
{
    Quaternion q;
    r.getRotation(q);
    convert(q, msg);
}

/**
 * @brief converting geo::Transform to geometry_msgs::msg::Pose
 * @param t geo::Transform as input
 * @param msg filled geometry_msgs::msg::Pose as output
 */
inline void convert(const geo::Transform& t, geometry_msgs::msg::Pose& msg)
{
    convert(t.getOrigin(), msg.position);
    convert(t.getBasis(), msg.orientation);
}

/**
 * @brief converting geo::Transform to geometry_msgs::msg::Transform
 * @param t geo::Transform as input
 * @param msg filled geometry_msgs::msg::Transform as output
 */
inline void convert(const geo::Transform& t, geometry_msgs::msg::Transform& msg)
{
    convert(t.getOrigin(), msg.translation);
    convert(t.getBasis(), msg.rotation);
}

/**
 * @brief converting geo::TraingleI (Indices of a triangle in a vector of points) to shape_msgs::msg::MeshTriangle
 * @param t geo::TriangleI as input
 * @param msg filled shape_msgs::msg::MeshTriangle message as output
 */
inline void convert(const geo::TriangleI& t, shape_msgs::msg::MeshTriangle& msg)
{
    msg.vertex_indices[0] = t.i1_;
    msg.vertex_indices[1] = t.i2_;
    msg.vertex_indices[2] = t.i3_;
}

/**
 * @brief converts a geo::Mesh to shape_msgs::msg::Mesh
 * Both use a very similar structure based on points and triangles.
 * @param m geo::Mesh as input
 * @param msg filled shape_msgs::msg::Mesh message as output
 */
void convert(const geo::Mesh& m, shape_msgs::msg::Mesh& msg);

/**
 * @brief Convert DepthCamera to CameraInfo message
 * @param cam_model Depthcamera
 * @param msg CameraInfo message to fill
 */
void convert(const geo::DepthCamera& cam_model, sensor_msgs::msg::CameraInfo& msg);

// ------------------------------ FROM ROS ------------------------------

/**
 * @brief converting geometry_msgs::msg::Point to geo::Vector3
 * @param msg geometry_msgs::msg::Point as input
 * @param v geo::Vector3 as output
 */
inline void convert(const geometry_msgs::msg::Point& msg, geo::Vector3& v)
{
    v.x = msg.x;
    v.y = msg.y;
    v.z = msg.z;
}

/**
 * @brief converting geometry_msgs::msg::Point32 to geo::Vector3
 * @param msg geometry_msgs::msg::Point as input
 * @param v geo::Vector3 as output
 */
inline void convert(const geometry_msgs::msg::Point32& msg, geo::Vector3& v)
{
    v.x = msg.x;
    v.y = msg.y;
    v.z = msg.z;
}

/**
 * @brief converting geometry_msgs::msg::Vector3 to geo::Vector3
 * @param msg geometry_msgs::msg::Vector3 as input
 * @param v geo::Vector3 as output
 */
inline void convert(const geometry_msgs::msg::Vector3& msg, geo::Vector3& v)
{
    v.x = msg.x;
    v.y = msg.y;
    v.z = msg.z;
}

/**
 * @brief converting geometry_msgs::msg::Quaternion to geo::Quaternion
 * @param msg geometry_msgs::msg::Quaternion as input
 * @param q geo::Quaternion as output
 */
inline void convert(const geometry_msgs::msg::Quaternion& msg, geo::Quaternion& q)
{
    q.x = msg.x;
    q.y = msg.y;
    q.z = msg.z;
    q.w = msg.w;
}

/**
 * @brief converting geometry_msgs::msg::Quaternion to geo::Matrix3
 * @param msg geometry_msgs::msg::Quaternion as input
 * @param r geo::Matrix3 as output
 */
inline void convert(const geometry_msgs::msg::Quaternion& msg, geo::Matrix3& r)
{
    Quaternion q;
    convert(msg, q);
    r.setRotation(q);
}

/**
 * @brief converting geometry_msgs::msg::Pose to geo::Transform
 * @param msg geometry_msgs::msg::Pose as input
 * @param t geo::Transform as output
 */
inline void convert(const geometry_msgs::msg::Pose& msg, geo::Transform& t)
{
    convert(msg.orientation, t.R);
    convert(msg.position, t.t);
}

/**
 * @brief converting geometry_msgs::msg::Transform to geo::Transform
 * @param msg geometry_msgs::msg::Transform as input
 * @param t geo::Transform as output
 */
inline void convert(const geometry_msgs::msg::Transform& msg, geo::Transform& t)
{
    convert(msg.rotation, t.R);
    convert(msg.translation, t.t);
}

} // namespace geo

#endif
