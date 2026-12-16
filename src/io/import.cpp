#include "geolib/io/import.hpp"
#include "geolib/datatypes.hpp"
#include "geolib/math_types.hpp"
#include "geolib/Mesh.hpp"
#include <assimp/matrix4x4.h>
#include <assimp/mesh.h>
#include <assimp/vector3.h>
#include <ostream>
#include <vector>

#if __has_include(<assimp/Importer.hpp>)
#include <assimp/Importer.hpp>
#include <assimp/scene.h>
#else
#include <assimp/aiScene.h>
#include <assimp/assimp.hpp>
#endif

#include <console_bridge/console.h>

#include <geolib/Shape.hpp>

#include <map>
#include <set>
#include <sstream>
#include <string>

namespace
{

// ----------------------------------------------------------------------------------------------------

// NOLINTNEXTLINE(misc-no-recursion)
void constructMesh(const aiScene* scene,
                   aiNode* node,
                   const geo::Pose3D& parent_pose,
                   double scale_x,
                   double scale_y,
                   double scale_z,
                   bool transform,
                   geo::Mesh* mesh)
{
    const aiMatrix4x4& t = node->mTransformation;
    geo::Pose3D p;
    p.t = geo::Vector3(t.a4, t.b4, t.c4);
    p.R = geo::Matrix3(t.a1, t.a2, t.a3, t.b1, t.b2, t.b3, t.c1, t.c2, t.c3);

    geo::Pose3D const pose = parent_pose * p;

    for (unsigned int i = 0; i < node->mNumChildren; ++i)
    {
        constructMesh(scene, node->mChildren[i], pose, scale_x, scale_y, scale_z, transform, mesh);
    }

    for (unsigned int i = 0; i < node->mNumMeshes; ++i)
    {
        aiMesh const* m = scene->mMeshes[node->mMeshes[i]];

        std::map<int, std::map<int, std::map<int, int>>> xyz_map;
        std::vector<int> i_map(m->mNumVertices);

        for (unsigned int j = 0; j < m->mNumVertices; ++j)
        {
            const aiVector3D& v = m->mVertices[j];

            int const ix = static_cast<int>(1000 * scale_x * v.x);
            int const iy = static_cast<int>(1000 * scale_y * v.y);
            int const iz = static_cast<int>(1000 * scale_z * v.z);

            bool match = false;
            auto const it1 = xyz_map.find(ix);
            if (it1 != xyz_map.end())
            {
                auto const it2 = it1->second.find(iy);
                if (it2 != it1->second.end())
                {
                    auto const it3 = it2->second.find(iz);
                    if (it3 != it2->second.end())
                    {
                        i_map[j] = it3->second;
                        match = true;
                    }
                }
            }

            if (!match)
            {
                geo::Vector3 p(v.x, v.y, v.z);
                if (transform)
                    p = pose * p;

                int const ip = static_cast<int>(mesh->addPoint(scale_x * p.x, scale_y * p.y, scale_z * p.z));
                xyz_map[ix][iy][iz] = ip;
                i_map[j] = ip;
            }
        }

        std::map<int, std::map<int, std::set<int>>> triangle_map;

        for (unsigned int j = 0; j < m->mNumFaces; ++j)
        {
            const aiFace& f = m->mFaces[j];
            if (f.mNumIndices == 3)
            {
                int const ix = i_map[f.mIndices[0]];
                int const iy = i_map[f.mIndices[1]];
                int const iz = i_map[f.mIndices[2]];

                bool match = false;
                auto const it1 = triangle_map.find(ix);
                if (it1 != triangle_map.end())
                {
                    auto const it2 = it1->second.find(iy);
                    if (it2 != it1->second.end())
                    {
                        if (it2->second.find(iz) != it2->second.end()) // NOLINT(readability-container-contains)
                        {
                            match = true;
                        }
                    }
                }

                if (!match)
                {
                    mesh->addTriangle(ix, iy, iz);
                    triangle_map[ix][iy].insert(iz);
                }
            }
        }
    }
}

} // namespace

namespace geo::io
{

// ----------------------------------------------------------------------------------------------------

ShapePtr readMeshFile(const std::string& filename, const geo::Vec3& scale)
{
    Assimp::Importer i;
    const aiScene* scene = i.ReadFile(filename, 0);

    if (!scene)
    {
        std::stringstream ss;
        ss << "Assimp failed to load file: " << filename << '\n';
        const std::string& str = ss.str();
        CONSOLE_BRIDGE_logError(str.c_str());
        return {};
    }

    // TODO: get rid of this hack!!!
    bool transform = true;
    if (filename.substr(filename.size() - 3) == "3ds")
    {
        transform = false;
    }

    ShapePtr shape(new Shape());

    Mesh mesh;

    if (filename.substr(filename.size() - 3) == "dae")
    {
        // compensate for rotation caused by "UP_AXIS". This is already applied by assimp, so don't need to do it again
        // in constructMesh, therefore we need the compensation here. Rotation matrix of assimp also containts the
        // scaling from "UNIT". We don't want to compensate for that, so we normalize the rotation matrix.
        const aiMatrix4x4& t = scene->mRootNode->mTransformation;
        geo::Pose3D p;
        p.t = geo::Vector3(t.a4, t.b4, t.c4);
        p.R = geo::Matrix3(t.a1, t.a2, t.a3, t.b1, t.b2, t.b3, t.c1, t.c2, t.c3).normalized();
        constructMesh(scene, scene->mRootNode, p.inverse(), scale.x, scale.y, scale.z, transform, &mesh);
    }
    else
        constructMesh(scene, scene->mRootNode, geo::Pose3D::identity(), scale.x, scale.y, scale.z, transform, &mesh);

    shape->setMesh(mesh);

    return shape;
}

} // namespace geo::io
