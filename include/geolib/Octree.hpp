#ifndef GEOLIB_OCTREE_HPP_
#define GEOLIB_OCTREE_HPP_

#include "datatypes.hpp"
#include "OctreeNode.hpp"
#include "Shape.hpp"

#include <vector>

namespace geo
{

class Octree : public Shape
{

    friend class OctreeNode;

public:
    Octree(double size, double resolution = 0.1);

    Octree(const Octree& orig);

    Octree& operator=(const Octree& rhs);

    virtual Octree* clone() const;

    virtual ~Octree();

    void clear();

    void add(const Vector3& p);

    void getCubes(std::vector<Box>& cubes) const;

    double setResolution(double resolution);

    double getResolution() const;

    using Shape::intersect;

    bool intersect(const Ray& r, float t0, float t1, double& distance) const;

    double getMaxRadius() const;

    void raytrace(const Ray& r, float t0, float t1);

    bool contains(const Vector3& p) const;

    bool intersect(const Box& b) const;

    /**
     * @brief Determines whether a sphere intersects the occupied space of the octree, using the tree structure
     * @param p center of the sphere
     * @param radius radius of the sphere
     * @return True means the sphere intersects
     */
    bool intersect(const Vector3& p, const double radius) const;

    /**
     * @brief Smallest axis aligned box which includes all occupied cubes. Calculated from the tree, so it is always
     * up to date.
     * @return bounding box
     */
    Box getBoundingBox() const;

    const Mesh& getMesh() const;

protected:
    double resolution_{};

    Vector3 offset_;

    Vector3 max_;

    double size_;

    OctreeNode* root_;

    mutable Mesh mesh_;

    mutable bool bounding_box_cache_valid_{false}; // Invalidated together with mesh_, on any change of the tree
    mutable Vector3 bounding_box_min_cache_;
    mutable Vector3 bounding_box_max_cache_;

    /**
     * @brief Clear all cached results, as they have become invalid. Should be called on any change of the tree.
     */
    void invalidateCache()
    {
        mesh_.clear();
        bounding_box_cache_valid_ = false;
    }
};

} // namespace geo

#endif
