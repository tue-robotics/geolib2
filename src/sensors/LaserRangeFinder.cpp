#include "geolib/sensors/LaserRangeFinder.hpp"
#include "geolib/datatypes.hpp"
#include "geolib/math_types.hpp"
#include "geolib/Mesh.hpp"
#include "geolib/Shape.hpp"

#include <algorithm>
#include <cmath>
#include <sys/types.h>
#include <vector>

namespace geo
{

namespace
{

const double TWO_PI = 2 * std::acos(-1.0);

/**
 * @brief Wrap an angle to [0, 2 pi). Without fmod in the common case of angles less than one turn out of range, for
 * speed, but with fmod otherwise, to take constant time for any angle.
 */
double wrapTwoPi(double a)
{
    if (a < 0)
        a += TWO_PI;
    else if (a >= TWO_PI)
        a -= TWO_PI;

    if (a < 0 || a >= TWO_PI)
    {
        a = std::fmod(a, TWO_PI);
        if (a < 0)
            a += TWO_PI;
        if (a >= TWO_PI) // Due to rounding of a + 2 pi for tiny negative a
            a = 0;
    }
    return a;
}

} // namespace

LaserRangeFinder::LaserRangeFinder() : a_min_(0), a_max_(0), range_min_(0), range_max_(0), num_beams_(0), angle_incr_(0)
{
}

LaserRangeFinder::~LaserRangeFinder() = default;

// * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * *
//
//                                        RENDERING
//
// * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * *

// ----------------------------------------------------------------------------------------------------

void LaserRangeFinder::RenderResult::renderLine(const Vec2& p1, const Vec2& p2)
{
    Vec2 const diff = p2 - p1;
    double const line_length_sq = diff.length2();

    // Get rid of null cases
    if ((p1.x == 0 && p1.y == 0) || (p2.x == 0 && p2.y == 0) || line_length_sq == 0)
        return;

    if (lrf_->range_max_ > 0)
    {
        // Calculate distance to the line

        double const t = p1.dot(diff) / -line_length_sq;

        double distance_sq = NAN;

        if (t < 0)
            distance_sq = p1.length2();
        else if (t > 1)
            distance_sq = p2.length2();
        else
            distance_sq = (p1 + t * diff).length2();

        // If too far, skip
        if (distance_sq > lrf_->range_max_ * lrf_->range_max_)
            return;
    }

    // Without beams, there is nothing to render (and the angle increment is zero)
    if (lrf_->num_beams_ == 0 || lrf_->angle_incr_ <= 0)
        return;

    // Back-face culling: only render lines which go counterclockwise, as seen from the sensor. Determined from the end
    // points themselves, as their (quantized) beam indices are not accurate enough.
    if (p1.cross(p2) <= 0)
        return;

    // Get the angles of the end points relative to the minimum angle, normalized to [0, 2 pi), such that the
    // discontinuity lies at the start of the sensor range, instead of at +/- pi. This way, sensors with angles beyond
    // +/- pi are supported as well.
    auto const relative_angle = [this](const Vec2& p) { return wrapTwoPi(std::atan2(p.y, p.x) - lrf_->a_min_); };
    double const a1 = relative_angle(p1);
    double const a2 = relative_angle(p2);

    // Index of the first beam with a larger angle. The angle is non-negative, so truncation is equal to floor.
    auto const i_p1 = static_cast<uint>(a1 / lrf_->angle_incr_) + 1;
    auto const i_p2 = static_cast<uint>(a2 / lrf_->angle_incr_) + 1;

    // The line goes counterclockwise from p1 to p2, covering less than half a circle. We need to differentiate between
    // two cases, based on the angles (the indices are not accurate enough):
    // - it does not pass the start of the sensor range (a1 <= a2): render the beams from p1 to p2
    // - it passes the start of the sensor range (a1 > a2), so possibly through the blind spot of the sensor: render the
    //   beams from p1 to the end of the range, and from the start of the range to p2

    uint i_min1 = 0;
    uint i_max1 = 0;
    uint i_min2 = 0;
    uint i_max2 = 0;
    if (a1 <= a2)
    {
        // Both points in the blind spot (i's are both larger number of beams), so don't render a line
        if (i_p1 >= lrf_->num_beams_)
            return;

        // The line is fully in view, so only need to render one part
        i_min1 = i_p1;
        i_max1 = std::min<uint>(lrf_->num_beams_, i_p2);

        min_i = std::min<uint>(min_i, i_min1);
        max_i = std::max<uint>(max_i, i_max1);
    }
    else
    {
        // We may need to draw two parts, because the line can be 'occluded' by the blind spot of the sensor
        i_min1 = i_p1;
        i_max1 = lrf_->num_beams_;

        i_min2 = 0;
        i_max2 = std::min<uint>(lrf_->num_beams_, i_p2);

        min_i = 0;
        max_i = lrf_->num_beams_;
    }

    // d = (q1 - ray_start) x s / (r x s)
    //   = (q1 x s) / (r x s)
    Vec2 const& s = diff;

    // For all beam regions found above (1 or 2 regions), calculate the intersection
    // of each beam with the line

    // Draw part 1
    for (uint i = i_min1; i < i_max1; ++i)
    {
        const geo::Vec2& r = lrf_->ray_dirs_[i].projectTo2d();
        double const d = p1.cross(s) / r.cross(s);
        if (d > 0)
            renderPoint(i, static_cast<float>(d));
    }

    // Draw part 2
    for (uint i = i_min2; i < i_max2; ++i)
    {
        const geo::Vec2& r = lrf_->ray_dirs_[i].projectTo2d();
        double const d = p1.cross(s) / r.cross(s);
        if (d > 0)
            renderPoint(i, static_cast<float>(d));
    }
}

// ----------------------------------------------------------------------------------------------------

void LaserRangeFinder::RenderResult::renderPoint(uint i, float d)
{
    if (ranges[i] == 0 || d < ranges[i])
    {
        ranges[i] = d;
    }
}

// ----------------------------------------------------------------------------------------------------

void LaserRangeFinder::render(const LaserRangeFinder::RenderOptions& opt, LaserRangeFinder::RenderResult& res) const
{
    res.min_i = 0;
    res.max_i = ray_dirs_.size();

    if (res.ranges.size() != ray_dirs_.size())
    {
        res.ranges.resize(ray_dirs_.size(), 0);
    }

    res.lrf_ = this;

    const geo::Pose3D& pose = opt.getPose();

    double const max_radius = opt.getMesh().getMaxRadius();
    if (max_radius > 0)
    {
        // If object is too far above or below the laser plane, do not render
        if (std::abs(pose.getOrigin().getZ()) > max_radius)
            return;

        // If nearest object point is certainly further away than max_range, do not render. A max range of zero means
        // that the range is not limited.
        if (range_max_ > 0 && pose.getOrigin().length() - max_radius > range_max_)
            return;

        // If the object is completely outside of the angle range of the sensor, do not render. In the laser plane, the
        // bounding sphere is a disc, which covers the angles [a - half_width, a + half_width]. One angle increment is
        // used as margin.
        double const range_width = a_max_ - a_min_;
        if (angle_incr_ > 0 && range_width + (2 * angle_incr_) < TWO_PI)
        {
            const Vector3& c = pose.getOrigin();
            double const disc_radius2 = (max_radius * max_radius) - (c.z * c.z);
            double const d2 = (c.x * c.x) + (c.y * c.y);
            // Compare squared distances first, so the square roots and asin are only calculated when needed
            if (d2 > disc_radius2)
            {
                double const half_width = std::asin(std::sqrt(disc_radius2 / d2));
                // Angle of the center, relative to a_min, normalized to [0, 2 pi)
                double const a = wrapTwoPi(std::atan2(c.y, c.x) - a_min_);
                if (a - half_width > range_width + angle_incr_ && a + half_width < TWO_PI - angle_incr_)
                    return;
            }
        }
    }

    const std::vector<TriangleI>& triangles = opt.getMesh().getTriangleIs();
    const std::vector<Vector3>& points = opt.getMesh().getPoints();

    // transform Z-coordinates of all vertices
    std::vector<double> zs_t(points.size());
    Vector3 const rz = pose.getBasis().getRow(2);
    double const z_offset = pose.getOrigin().getZ();
    for (uint i = 0; i < points.size(); ++i)
        zs_t[i] = rz.dot(points[i]) + z_offset;

    Vector3 const rx = pose.getBasis().getRow(0);
    Vector3 const ry = pose.getBasis().getRow(1);

    // Iterate over all triangles
    for (auto triangle : triangles)
    {
        double const z1 = zs_t[triangle.i1_];
        double const z2 = zs_t[triangle.i2_];
        double const z3 = zs_t[triangle.i3_];

        bool const p1_under_plane = z1 < 0;
        bool const p2_under_plane = z2 < 0;
        bool const p3_under_plane = z3 < 0;

        // Check if not all points of the triangle are on the same side of the plane
        if (p1_under_plane != p2_under_plane || p2_under_plane != p3_under_plane)
        {
            // Transform the vertices to the sensor frame
            Vec2 const p1_3d(rx.dot(points[triangle.i1_]) + pose.t.x, ry.dot(points[triangle.i1_]) + pose.t.y);
            Vec2 const p2_3d(rx.dot(points[triangle.i2_]) + pose.t.x, ry.dot(points[triangle.i2_]) + pose.t.y);
            Vec2 const p3_3d(rx.dot(points[triangle.i3_]) + pose.t.x, ry.dot(points[triangle.i3_]) + pose.t.y);

            // Calculate the distances of the vertices to the plane
            double const z1_abs = std::abs(z1);
            double const z2_abs = std::abs(z2);
            double const z3_abs = std::abs(z3);

            // Calculate the intersections of the triangle edges with the plane,
            // respecting the orientation of the triangle (normal is towards or away from sensor)
            // such that later on we can do back-face culling.

            Vec2 q1;
            Vec2 q2;
            if (p2_under_plane == p3_under_plane)
            {
                if (p2_under_plane)
                {
                    q2 = (p1_3d * z2_abs + p2_3d * z1_abs) / (z1_abs + z2_abs);
                    q1 = (p1_3d * z3_abs + p3_3d * z1_abs) / (z1_abs + z3_abs);
                }
                else
                {
                    q1 = (p1_3d * z2_abs + p2_3d * z1_abs) / (z1_abs + z2_abs);
                    q2 = (p1_3d * z3_abs + p3_3d * z1_abs) / (z1_abs + z3_abs);
                }
            }
            else if (p1_under_plane == p3_under_plane)
            {
                if (p1_under_plane)
                {
                    q1 = (p2_3d * z1_abs + p1_3d * z2_abs) / (z2_abs + z1_abs);
                    q2 = (p2_3d * z3_abs + p3_3d * z2_abs) / (z2_abs + z3_abs);
                }
                else
                {
                    q1 = (p2_3d * z3_abs + p3_3d * z2_abs) / (z2_abs + z3_abs);
                    q2 = (p2_3d * z1_abs + p1_3d * z2_abs) / (z2_abs + z1_abs);
                }
            }

            if (p1_under_plane == p2_under_plane)
            {
                if (p1_under_plane)
                {
                    q1 = (p3_3d * z2_abs + p2_3d * z3_abs) / (z3_abs + z2_abs);
                    q2 = (p3_3d * z1_abs + p1_3d * z3_abs) / (z3_abs + z1_abs);
                }
                else
                {
                    q1 = (p3_3d * z1_abs + p1_3d * z3_abs) / (z3_abs + z1_abs);
                    q2 = (p3_3d * z2_abs + p2_3d * z3_abs) / (z3_abs + z2_abs);
                }
            }

            // Render the line
            res.renderLine(geo::Vec2(q1.x, q1.y), geo::Vec2(q2.x, q2.y));
        }
    }
}

// ----------------------------------------------------------------------------------------------------

LaserRangeFinder::RenderResult LaserRangeFinder::render(const Shape& shape,
                                                        const Pose3D& cam_pose,
                                                        const Pose3D& obj_pose,
                                                        std::vector<double>& ranges) const
{

    LaserRangeFinder::RenderOptions options;
    options.setMesh(shape.getMesh(), cam_pose.inverse() * obj_pose);

    LaserRangeFinder::RenderResult res(ranges);
    render(options, res);

    return res;
}

// ----------------------------------------------------------------------------------------------------

void LaserRangeFinder::renderLine(const geo::Vec2& p1, const geo::Vec2& p2, std::vector<double>& ranges) const
{
    LaserRangeFinder::RenderResult res(ranges);
    res.lrf_ = this;
    res.renderLine(p1, p2);
}

// * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * *
//
//                                        PARAMETERS
//
// * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * *

void LaserRangeFinder::setAngleLimits(double min, double max)
{
    a_min_ = min;
    a_max_ = max;
    if (num_beams_ > 0 && a_max_ - a_min_ > 0)
    {
        calculateRays();
    }
}

void LaserRangeFinder::setNumBeams(uint num_beams)
{
    num_beams_ = num_beams;
    if (num_beams > 0 && a_max_ - a_min_ > 0)
    {
        calculateRays();
    }
}

void LaserRangeFinder::calculateRays()
{
    ray_dirs_.clear();
    angles_.clear();
    angle_incr_ = (a_max_ - a_min_) / std::max<uint>(num_beams_ - 1, 1);

    ray_dirs_.resize(num_beams_);
    angles_.resize(num_beams_);

    // Pre-calculate the unit direction vectors of all the rays
    double a = a_min_;
    for (uint i = 0; i < num_beams_; ++i)
    {
        ray_dirs_[i] = polarTo2D(a, 1);
        angles_[i] = a;
        a += angle_incr_;
    }
}

double LaserRangeFinder::getAngleIncrement() const
{
    return angle_incr_;
}

uint LaserRangeFinder::getAngleUpperIndex(double angle) const
{
    return std::min<uint>(num_beams_, std::max<int>(0, getAngleUpperIndexRaw(angle)));
}

uint LaserRangeFinder::getAngleUpperIndex(double x, double y) const
{
    return std::min<uint>(num_beams_, std::max<int>(0, getAngleUpperIndexRaw(x, y)));
}

int LaserRangeFinder::getAngleUpperIndexRaw(double angle) const
{
    // floor instead of truncation towards zero, to get the correct index for angles below the minimum angle
    return static_cast<int>(std::floor((angle - a_min_) / angle_incr_)) + 1;
}

int LaserRangeFinder::getAngleUpperIndexRaw(double x, double y) const
{
    // Calculate the ray index corresponding to the cartesian point (x, y). The angle is normalized to
    // (center - pi, center + pi], with center the middle of the sensor range. This way, sensors with angles beyond
    // +/- pi are supported, while angles outside the sensor range end up at the nearest end of the range. For
    // sensors which are symmetric around zero, this is equal to the range of atan2.
    double const upper = (0.5 * (a_min_ + a_max_)) + (0.5 * TWO_PI);
    return getAngleUpperIndexRaw(upper - wrapTwoPi(upper - std::atan2(y, x)));
}

// * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * *
//
//                                        CONVERSIONS
//
// * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * *

geo::Vector3 LaserRangeFinder::rangeToPoint(double range, uint i) const
{
    return ray_dirs_[i] * range;
}

geo::Vector3 LaserRangeFinder::getRayDirection(uint i) const
{
    return ray_dirs_[i];
}

bool LaserRangeFinder::rangesToPoints(const std::vector<double>& ranges, std::vector<geo::Vector3>& points) const
{
    if (ranges.size() != ray_dirs_.size())
    {
        return false;
    }
    points.resize(ray_dirs_.size());
    for (uint i = 0; i < ray_dirs_.size(); ++i)
    {
        points[i] = ray_dirs_[i] * ranges[i];
    }
    return true;
}

geo::Vector3 LaserRangeFinder::polarTo2D(double angle, double range)
{
    return geo::Vector3(cos(angle), sin(angle), 0) * range;
}

geo::Vector3 LaserRangeFinder::polarTo3D(const geo::Pose3D& laser_pose, double angle, double range)
{
    return laser_pose.getBasis() * polarTo2D(angle, range);
}

} // namespace geo
