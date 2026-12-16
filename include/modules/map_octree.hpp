/*******************************************************************************
*   Copyright (C) 2024-2026 Cardinal Space Mining Club                         *
*                                                                              *
*                                 ;xxxxxxx:                                    *
*                                ;$$$$$$$$$       ...::..                      *
*                                $$$$$$$$$$x   .:::::::::::..                  *
*                             x$$$$$$$$$$$$$$::::::::::::::::.                 *
*                         :$$$$$&X;      .xX:::::::::::::.::...                *
*                 .$$Xx++$$$$+  :::.     :;:   .::::::.  ....  :               *
*                :$$$$$$$$$  ;:      ;xXXXXXXXx  .::.  .::::. .:.              *
*               :$$$$$$$$: ;      ;xXXXXXXXXXXXXx: ..::::::  .::.              *
*              ;$$$$$$$$ ::   :;XXXXXXXXXXXXXXXXXX+ .::::.  .:::               *
*               X$$$$$X : +XXXXXXXXXXXXXXXXXXXXXXXX; .::  .::::.               *
*                .$$$$ :xXXXXXXXXXXXXXXXXXXXXXXXXXXX.   .:::::.                *
*                 X$$X XXXXXXXXXXXXXXXXXXXXXXXXXXXXx:  .::::.                  *
*                 $$$:.XXXXXXXXXXXXXXXXXXXXXXXXXXX  ;; ..:.                    *
*                 $$& :XXXXXXXXXXXXXXXXXXXXXXXX;  +XX; X$$;                    *
*                 $$$: XXXXXXXXXXXXXXXXXXXXXX; :XXXXX; X$$;                    *
*                 X$$X XXXXXXXXXXXXXXXXXXX; .+XXXXXXX; $$$                     *
*                 $$$$ ;XXXXXXXXXXXXXXX+  +XXXXXXXXx+ X$$$+                    *
*               x$$$$$X ;XXXXXXXXXXX+ :xXXXXXXXX+   .;$$$$$$                   *
*              +$$$$$$$$ ;XXXXXXx;;+XXXXXXXXX+    : +$$$$$$$$                  *
*               +$$$$$$$$: xXXXXXXXXXXXXXX+      ; X$$$$$$$$                   *
*                :$$$$$$$$$. +XXXXXXXXX;      ;: x$$$$$$$$$                    *
*                ;x$$$$XX$$$$+ .;+X+      :;: :$$$$$xX$$$X                     *
*               ;;;;;;;;;;X$$$$$$$+      :X$$$$$$&.                            *
*               ;;;;;;;:;;;;;x$$$$$$$$$$$$$$$$x.                               *
*               :;;;;;;;;;;;;.  :$$$$$$$$$$X                                   *
*                .;;;;;;;;:;;    +$$$$$$$$$                                    *
*                  .;;;;;;.       X$$$$$$$:                                    *
*                                                                              *
*   Unless required by applicable law or agreed to in writing, software        *
*   distributed under the License is distributed on an "AS IS" BASIS,          *
*   WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.   *
*   See the License for the specific language governing permissions and        *
*   limitations under the License.                                             *
*                                                                              *
*******************************************************************************/

#pragma once

#include <array>
#include <vector>
#include <cassert>
#include <type_traits>

#include <Eigen/Core>

#include <pcl/pcl_config.h>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/common/point_tests.h>
#include <pcl/octree/octree_base.h>
#include <pcl/octree/octree_search.h>
#include <pcl/octree/octree_pointcloud.h>

#include <point_def.hpp>


namespace csm
{
namespace perception
{

// 1. https://github.com/PointCloudLibrary/pcl/commit/7992dc3598c8f05187d084aa3b1c7c28f2653c00
// 2. https://github.com/PointCloudLibrary/pcl/commit/11ed9cc335f1e3d0c7bf6aef4ddc37fa19372804
#define PATCH_OCTREE_CONTAINER_POINT_INDEX         \
    ((PCL_VERSION < PCL_VERSION_CALC(1, 13, 0)) || \
     (PCL_VERSION > PCL_VERSION_CALC(1, 15, 0)))

#if PATCH_OCTREE_CONTAINER_POINT_INDEX
class OctreeContainerPointIndex_Patched :
    public pcl::octree::OctreeContainerBase
{
public:
    OctreeContainerPointIndex_Patched();

public:
    pcl::uindex_t getSize() const override;
    pcl::index_t getPointIndex() const;
    void getPointIndices(pcl::Indices& data_vector_arg) const;
    std::array<pcl::index_t, 1> getPointIndicesVector() const;

    void addPointIndex(pcl::index_t data_arg);
    void reset() override;

    virtual OctreeContainerPointIndex_Patched* deepCopy() const;
    bool operator==(const OctreeContainerBase& other) const override;

protected:
    pcl::index_t data_;
};

using MapOctreeLeafT = csm::perception::OctreeContainerPointIndex_Patched;
#else
using MapOctreeLeafT = pcl::octree::OctreeContainerPointIndex;
#endif


enum
{
    MAP_OCTREE_DEFAULT = 0,
    MAP_OCTREE_STORE_STAMPS = (1 << 0),
    MAP_OCTREE_STORE_NORMALS = (1 << 1)
};

class MapOctreeBase
{
private:
    class Empty1
    {
    };
    class Empty2
    {
    };

private:
    class StampStorageBase
    {
    public:
        using StampT = uint64_t;

    public:
        const std::vector<StampT>& pointStamps() const;
        StampT& pointStamp(pcl::index_t pt_idx);

    protected:
        std::vector<StampT> pt_stamps;
    };

private:
    class NormalStorageBase
    {
    public:
        using Vec5f = Eigen::Vector<float, 5>;

    public:
        const std::vector<Vec5f>& pointNormals() const;

    protected:
        std::vector<Vec5f> pt_normals;
    };

private:
    template<typename, int, typename>
    friend class MapOctree;
};


template<
    typename Point_T,
    int ConfigV = MAP_OCTREE_DEFAULT,
    typename Child_T = void>
class MapOctree :
    public pcl::octree::OctreePointCloudSearch<Point_T, MapOctreeLeafT>,
    public std::conditional<
        (ConfigV & MAP_OCTREE_STORE_STAMPS) != 0,
        MapOctreeBase::StampStorageBase,
        MapOctreeBase::Empty1>::type,
    public std::conditional<
        (ConfigV & MAP_OCTREE_STORE_NORMALS) != 0,
        MapOctreeBase::NormalStorageBase,
        MapOctreeBase::Empty2>::type
{
    static_assert(pcl::traits::has_xyz<Point_T>::value);

    using PointT = Point_T;
    using ChildT = Child_T;

    using SuperT = pcl::octree::OctreePointCloudSearch<PointT, MapOctreeLeafT>;
    using LeafContainerT = typename SuperT::OctreeT::Base::LeafContainer;
    using DerivedT = typename std::conditional<
        std::is_same<ChildT, void>::value,
        MapOctree<PointT, ConfigV, void>,
        ChildT>::type;

    using PointCloudT = typename SuperT::PointCloud;

    using typename SuperT::IndicesPtr;
    using typename SuperT::IndicesConstPtr;
    using typename SuperT::PointCloudPtr;
    using typename SuperT::PointCloudConstPtr;

    using Vec3f = Eigen::Vector3f;
    using Vec4f = Eigen::Vector4f;

    constexpr static float POINT_MERGE_LPF_FACTOR = 0.95f;

public:
    constexpr static bool HAS_POINT_STAMPS =
        (ConfigV & MAP_OCTREE_STORE_STAMPS);
    constexpr static bool HAS_POINT_NORMALS =
        (ConfigV & MAP_OCTREE_STORE_NORMALS);

public:
    MapOctree(double voxel_res);
    MapOctree(const MapOctree&) = delete;
    ~MapOctree() = default;

public:
    void setInputCloud(const PointCloudConstPtr&, const IndicesConstPtr&)
    {
        assert(
            !"This method should not be used with MapOctree! "
             "Use addPoint(...) or addPoints(...) instead to initialize a pointcloud!");
    }
    // TODO: invalidate other pcl::octree::OctreePointCloud point insertion methods

    void clear();
    /* Note that this also clears the map */
    void reconfigure(double voxel_res);

    const PointCloudT& points() const;
    PointT& pointAt(pcl::index_t i);

    size_t octreeSize() const;

    size_t addPoint(
        const PointT& pt,
        uint64_t stamp = 0,
        bool compute_normal = true);
    void addPoints(
        const PointCloudT& pts,
        const pcl::Indices* indices = nullptr);
    void deletePoint(const pcl::index_t pt_idx, bool trim_nodes = false);
    void deletePoints(const pcl::Indices& indices, bool trim_nodes = false);

    void crop(const Vec3f& min, const Vec3f& max, bool trim_nodes = true);
    void optimizeStorage();

protected:
    /* Returns true if the point should be deleted (default always false) */
    static bool mergePointFields(PointT& map_point, const PointT& new_point);

    void computePointNormal(size_t idx);

    LeafContainerT* getOctreePoint(
        const PointT& pt,
        pcl::octree::OctreeKey& key);
    LeafContainerT* getOrCreateOctreePoint(
        const PointT& pt,
        pcl::octree::OctreeKey& key);

    PointCloudPtr cloud_buff;
    std::vector<size_t> hole_indices;
};

};  // namespace perception
};  // namespace csm





#ifndef MAP_OCTREE_PRECOMPILED

    #include "impl/map_octree_impl.hpp"

// clang-format off
#define MAP_OCTREE_INSTANTIATE_CLASS_TEMPLATE(POINT_TYPE, ...)          \
    template class csm::perception::MapOctree<POINT_TYPE __VA_OPT__(, ) \
                                                    __VA_ARGS__>;

#define MAP_OCTREE_INSTANTIATE_PCL_DEPENDENCIES(POINT_TYPE) \
    template class pcl::octree::OctreePointCloudSearch<     \
        POINT_TYPE,                                         \
        csm::perception::MapOctreeLeafT>;
// clang-format on

#endif
