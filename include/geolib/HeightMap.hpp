#ifndef GEOLIB_HEIGHT_MAP_HPP_
#define GEOLIB_HEIGHT_MAP_HPP_

#include "Box.hpp"
#include "HeightMapNode.hpp"
#include "Shape.hpp"

#include <vector>

namespace geo
{

/**
 * @brief A geometric description of a Heightmap using a quad tree
 */
class HeightMap : public Shape
{

public:
    HeightMap();

    HeightMap(const HeightMap& orig);

    virtual ~HeightMap();

    HeightMap& operator=(const HeightMap& rhs);

    HeightMap* clone() const;

    using Shape::intersect;

    bool intersect(const Ray&, float t0, float t1, double& distance) const;

    /**
     * @brief Determines whether a sphere intersects the height map, using the quad tree
     * @param p center of the sphere
     * @param radius radius of the sphere
     * @return True means the sphere intersects the height map
     */
    bool intersect(const Vector3& p, const double radius) const;

    /**
     * @brief Determines whether a point lies within the height map, using the quad tree
     * @param p point to test
     * @return True means point p lies inside the height map
     */
    bool contains(const Vector3& p) const;

    /**
     * @brief fromGrid: instantiate a Heightmap from a grid
     * @param grid: Heightmap in the form of a grid
     * @param resolution: resolution of the grid in meters per index
     * @return Heightmap
     */
    static HeightMap fromGrid(const std::vector<std::vector<double>>& grid, double resolution);

protected:
    // double resolution_;

    HeightMapNode* root_;

    /**
     * @brief createQuadTree: divide a grid over a quad tree
     * @param map: heightmap in the form of a grid. Must be square.
     * @param mx_min: indices describing a square region in the map from which to create the node
     * @param my_min: index to describe the region in the map
     * @param mx_max: index to describe the region in the map
     * @param my_max: index to describe the region in the map
     * @param resolution: resolution of the map in meters per index.
     * @return pointer to the root node of the quadtree.
     */
    static HeightMapNode* createQuadTree(const std::vector<std::vector<double>>& map,
                                         unsigned int mx_min,
                                         unsigned int my_min,
                                         unsigned int mx_max,
                                         unsigned int my_max,
                                         double resolution);
};

} // namespace geo

#endif
