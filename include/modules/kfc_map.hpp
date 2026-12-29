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

#include <mutex>
#include <limits>
#include <vector>
#include <cstdint>
#include <type_traits>

#include <Eigen/Core>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/type_traits.h>

#include "voxel_map.hpp"
#include "beam_index.hpp"


namespace csm
{
namespace perception
{

/** Map of the surfaces around the robot, kept up to date by every sweep.
 *
 * It started out as "KDTree Frustum Collision": every beam of the LiDAR is a
 * narrow cone, and map points that collide with it, because the beam went
 * through where they are, are removed. That is still what it does, but map
 * points now look up the beams near them, and not the other way around, and all
 * beams of a sweep that meet a point are weighed against each other.
 *
 * What a sweep says about a map point:
 *  1. A beam through it that ends further away: it is gone. "Through" means
 *     through the surface that the points around it form, so that beams which
 *     graze flat ground leave it alone.
 *  2. A beam that ends a little in front of it: there is a new surface, and the
 *     old one goes, so that surfaces stay thin. Further behind it is only out of
 *     sight, and stays, unless it was hardly ever hit: reflections show up
 *     below the ground, where no beam could ever go through them.
 *  3. A beam that passes straight below and carries on: the point is in the air,
 *     with nothing that it could stand on. This clears what someone who walked
 *     by leaves in the gaps between the sensor's rings, which hardly any beam
 *     goes through. Ground, and anything that stands on it, stays. This is less
 *     certain, so it takes as many such beams as the point was hit before, up to
 *     a few. The same goes for beams that only just miss a point with little
 *     around it.
 *  4. Nothing, for a while, and it was hit once or twice with hardly anything
 *     around it: it was never there. The LiDAR reports such points when a beam
 *     meets two surfaces at once, and in dust.
 * A beam that ends on the point settles the matter in its favor. */
template<typename Point_T>
class KFCMap
{
    static_assert(pcl::traits::has_xyz<Point_T>::value);

public:
    using PointT = Point_T;
    using PointCloudT = pcl::PointCloud<PointT>;
    using VoxelMapT = VoxelMap<PointT>;

    using Vec2i = Eigen::Vector2i;
    using Vec3f = Eigen::Vector3f;

    struct Params
    {
        /* How far from a beam (rad) points still collide with it. Half the
         * angle between two beams of a ring is a good value. */
        float frustum_search_radius{0.01f};
        /* The same as a distance (m). The lesser of the two applies. */
        float radial_dist_thresh{0.01f};
        /* How thick a surface is (m), noise and odometry errors included:
         * a beam that ends within half of it is on the surface. */
        float surface_width{0.02f};
        /* How far behind a new surface the old one is removed (m). */
        float replace_depth{0.05f};
        /* Largest angle between two rings of the LiDAR (rad), for points in the
         * air (3. above). Values <= 0 turn that off. */
        float ring_spacing{0.09f};
        /* Ranges up to which points are removed and added (m). */
        float delete_max_range{3.f};
        float add_max_range{5.f};
    };

    struct UpdateResult
    {
        uint32_t points_searched{0};
        uint32_t points_deleted{0};
    };

    /* What is seen of a column of voxels from above. */
    struct SurfaceColumn
    {
        // covers key * voxel_size to (key + 1) * voxel_size
        Vec2i key;
        // NaN if there is nothing
        float height{std::numeric_limits<float>::quiet_NaN()};
        uint32_t num_points{0};
    };

public:
    explicit KFCMap(float voxel_size = 0.1f) : voxel_map{voxel_size} {}
    ~KFCMap() = default;

public:
    /* @param voxel_size Clears the map if it is new. Values <= 0 keep it. */
    void applyParams(const Params& params, float voxel_size = -1.f);

    /* Removes everything outside of these bounds, and keeps it out. */
    void setBounds(const Vec3f& min, const Vec3f& max);

    /* Updates the map with a sweep.
     * @param origin Where the LiDAR is, in the points' frame. */
    UpdateResult updateMap(const Vec3f& origin, const PointCloudT& points);
    /* The same, with the directions of beams that hit nothing. */
    template<typename RayDir_T>
    UpdateResult updateMap(
        const Vec3f& origin,
        const PointCloudT& points,
        const std::vector<RayDir_T>& null_rays);

    /* Overwrites the output with the points inside of a box. */
    void extractPoints(const Vec3f& min, const Vec3f& max, PointCloudT& output)
        const;
    /* Overwrites the output with all points and their normals, which face where
     * the LiDAR was, and are zero where there is no telling. Brings the normals
     * up to date for that. */
    void extractAll(pcl::PointCloud<pcl::PointNormal>& output);

    /* Whether to keep note of the columns that change, for
     * extractChangedSurface(). Off by default. */
    void trackSurface(bool is_tracked);
    /* Overwrites the output with the columns that sweeps have touched since the
     * last call, those that nothing is left of included. Columns that went out
     * of bounds aren't. Only looks between the given heights, and doesn't take
     * what hangs in the air above the ground for its surface. */
    void extractChangedSurface(
        float min_z,
        float max_z,
        std::vector<SurfaceColumn>& output);
    /* The same with all columns that there are. */
    void extractSurface(
        float min_z,
        float max_z,
        std::vector<SurfaceColumn>& output);

    inline float voxelSize() const { return this->voxel_map.getResolution(); }
    inline size_t numPoints() const { return this->voxel_map.size(); }
    inline size_t numBlocks() const { return this->voxel_map.numBlocks(); }

protected:
    using Voxel = typename VoxelMapT::Voxel;
    using Beam = BeamIndex::Beam;

    /* What the beams of one sweep say about a point */
    struct Evidence
    {
        bool is_hit{false};
        bool is_passed_through{false};
        bool is_just_missed{false};
        bool is_replaced{false};
        bool is_hidden{false};
    };

    // points of up to so many hits don't stay out of sight
    static constexpr int MAX_STRAY_POINTS = 5;
    // nor do those of up to so many hits with fewer neighbors than this stay
    static constexpr int MAX_LONE_POINTS = 2;
    static constexpr int MIN_LONE_NEIGHBORS = 4;
    // times that either is found so before it is removed
    static constexpr int MAX_MISSES = 12;
    // doubts (3.) that a point can withstand at most
    static constexpr int MAX_DOUBTS = 10;
    // just missed is up to so many times radial_dist_thresh, and counts for
    // points with fewer neighbors than this
    static constexpr float NEAR_MISS_RATIO = 2.f;
    static constexpr int MIN_SAFE_NEIGHBORS = 8;
    // beams beneath and lone points are checked for one in so many points per
    // sweep
    static constexpr uint32_t CHECK_INTERVAL = 3;
    // how much further than its distance to the point a beam below has to go
    static constexpr float MIN_BEYOND_RATIO = 3.f;
    // the sensor doesn't see surfaces flatter than this (sine): what looks like
    // one is a streak of points along the beams, which somebody left who walked
    // through them, or an edge that they grazed
    static constexpr float MIN_INCIDENCE = 0.05f;
    // what is this far (m) above everything below it isn't a part of it: rings
    // are that far apart on a steep face 1 m away
    static constexpr float MAX_SURFACE_GAP = 0.1f;

protected:
    void addBeams(const Vec3f& origin, const PointCloudT& points);
    UpdateResult finishUpdate(const Vec3f& origin, const PointCloudT& points);

    void collide(const Vec3f& origin, UpdateResult& result);
    bool isGone(
        Voxel& voxel,
        const Vec3f& position,
        float range,
        bool is_its_turn) const;
    void judge(
        const Beam& beam,
        const Vec3f& position,
        float range,
        Voxel& voxel,
        Evidence& evidence) const;
    bool isJustMissed(
        const Beam& beam,
        const Vec3f& position,
        float along,
        float aside,
        Voxel& voxel) const;
    bool isLone(Voxel& voxel) const;
    bool isPassedBeneath(
        const Vec3f& position,
        const BeamIndex::Heading& heading) const;

    void addPoints(const Vec3f& origin, const PointCloudT& points);

    void summarizeColumns(
        std::vector<Vec2i>& columns,
        float min_z,
        float max_z,
        std::vector<SurfaceColumn>& output) const;

protected:
    Params params;

    VoxelMapT voxel_map;
    BeamIndex beam_index;
    std::vector<int32_t> gone_indices;
    uint32_t update_count{0};

    bool is_surface_tracked{false};
    std::vector<Vec2i> touched_columns;  // with duplicates

    Vec3f bounds_min = Vec3f::Constant(-std::numeric_limits<float>::infinity());
    Vec3f bounds_max = Vec3f::Constant(std::numeric_limits<float>::infinity());

    mutable std::mutex mtx;
};

};  // namespace perception
};  // namespace csm





#ifndef KFC_MAP_PRECOMPILED

    #include "impl/kfc_map_impl.hpp"

// clang-format off
#define KFC_MAP_INSTANTIATE_CLASS_TEMPLATE(POINT_TYPE)  \
    template class csm::perception::KFCMap<POINT_TYPE>;

#define KFC_MAP_INSTANTIATE_UPDATE_FUNC_TEMPLATE(POINT_TYPE, RAY_TYPE)  \
    template csm::perception::KFCMap<POINT_TYPE>::UpdateResult          \
        csm::perception::KFCMap<POINT_TYPE>::updateMap<RAY_TYPE>(       \
            const Eigen::Vector3f&,                                     \
            const pcl::PointCloud<POINT_TYPE>&,                         \
            const std::vector<RAY_TYPE>&);
// clang-format on

#endif
