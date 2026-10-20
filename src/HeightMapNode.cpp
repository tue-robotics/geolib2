#include <array>
#include <cmath>
#include <limits>
#include <utility>

#include "geolib/Box.hpp"
#include "geolib/datatypes.hpp"
#include "geolib/HeightMapNode.hpp"
#include "geolib/Ray.hpp"

namespace geo
{

namespace
{

/**
 * @brief Smallest float which is not smaller than @b d. Used to pass a distance as (float) maximum distance, without
 * discarding hits up to that distance due to rounding down.
 */
float roundUpToFloat(double d)
{
    auto const f = static_cast<float>(d);
    return f < d ? std::nextafter(f, std::numeric_limits<float>::infinity()) : f;
}

} // namespace

HeightMapNode::HeightMapNode(Box box) : box_(std::move(box)), occupied_(false)
{
    for (auto& i : children_)
    {
        i = nullptr;
    }
}

// NOLINTNEXTLINE(misc-no-recursion)
HeightMapNode::HeightMapNode(const HeightMapNode& orig) : box_(orig.box_), occupied_(orig.occupied_)
{
    for (unsigned int i = 0; i < 4; ++i)
    {
        if (orig.children_[i])
        {
            children_[i] = orig.children_[i]->clone();
        }
        else
        {
            children_[i] = nullptr;
        }
    }
}

HeightMapNode::HeightMapNode(HeightMapNode&& orig) noexcept : box_(std::move(orig.box_)), occupied_(orig.occupied_)
{
    for (unsigned int i = 0; i < 4; ++i)
    {
        if (orig.children_[i])
        {
            children_[i] = orig.children_[i];
            orig.children_[i] = nullptr;
        }
        else
        {
            children_[i] = nullptr;
        }
    }
}

// NOLINTNEXTLINE(misc-no-recursion)
HeightMapNode& HeightMapNode::operator=(const HeightMapNode& rhs)
{
    if (this != &rhs)
    {
        // Copy the box first, as it might throw as well. In that case, this node is unchanged.
        box_ = rhs.box_;

        // Copy all children before deleting any, so the tree stays valid in case copying throws
        std::array<HeightMapNode*, 4> children{};
        try
        {
            for (unsigned int i = 0; i < 4; ++i)
                children[i] = rhs.children_[i] ? rhs.children_[i]->clone() : nullptr;
        }
        catch (...)
        {
            for (const HeightMapNode* child : children)
                delete child;
            throw;
        }

        occupied_ = rhs.occupied_;
        for (unsigned int i = 0; i < 4; ++i)
        {
            delete children_[i];
            children_[i] = children[i];
        }
    }
    return *this;
}

// NOLINTNEXTLINE(misc-no-recursion)
HeightMapNode::~HeightMapNode()
{
    for (const HeightMapNode* child : children_)
    {
        delete child;
    }
}

// NOLINTNEXTLINE(misc-no-recursion)
HeightMapNode* HeightMapNode::clone() const
{
    return new HeightMapNode(*this);
}

// NOLINTNEXTLINE(misc-no-recursion)
bool HeightMapNode::intersect(const Ray& r, float t0, float t1, double& distance) const
{
    if (!box_.intersect(r, t0, t1, distance))
    {
        return false;
    }

    if (occupied_)
    {
        return true;
    }

    // Find the nearest hit of all children. Children which are further away than the nearest hit so far, are culled by
    // their bounding box.
    bool hit = false;
    for (const HeightMapNode* child : children_)
    {
        double d = 0;
        if (child && child->intersect(r, t0, hit ? roundUpToFloat(distance) : t1, d) && (!hit || d < distance))
        {
            distance = d;
            hit = true;
        }
    }

    return hit;
}

// NOLINTNEXTLINE(misc-no-recursion)
bool HeightMapNode::intersect(const Vector3& p, double radius) const
{
    if (!box_.intersect(p, radius))
    {
        return false;
    }

    if (occupied_)
    {
        return true;
    }

    // NOLINTNEXTLINE(readability-use-anyofallof) - std::any_of with a lambda triggers misc-no-recursion
    for (const HeightMapNode* child : children_)
    {
        if (child && child->intersect(p, radius))
        {
            return true;
        }
    }

    return false;
}

// NOLINTNEXTLINE(misc-no-recursion)
bool HeightMapNode::contains(const Vector3& p) const
{
    if (!box_.contains(p))
    {
        return false;
    }

    if (occupied_)
    {
        return true;
    }

    // NOLINTNEXTLINE(readability-use-anyofallof) - std::any_of with a lambda triggers misc-no-recursion
    for (const HeightMapNode* child : children_)
    {
        if (child && child->contains(p))
        {
            return true;
        }
    }

    return false;
}

} // namespace geo
