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
 *     graze flat ground leave it alone. Where these are too rough or too few
 *     for a flat surface, a beam that may graze one has to go on for longer.
 *  2. A beam that ends a little in front of it: there is a new surface, and the
 *     old one goes, so that surfaces stay thin. Further behind it is only out of
 *     sight, and stays, unless it was hardly ever hit and has little around it:
 *     reflections show up below the ground, where no beam could ever go through
 *     them.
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
    /* Overwrites the output with all points, their normals, which face where the
     * LiDAR was, and the curvature, see VoxelMap::Surface. Both are to be looked
     * at only: they can be a few calls behind the points. */
    void extractAll(pcl::PointCloud<pcl::PointNormal>& output);

    inline size_t numPoints() const { return this->voxel_map.size(); }
    inline size_t numBlocks() const { return this->voxel_map.numBlocks(); }

protected:
    using Voxel = typename VoxelMapT::Voxel;
    using Surface = typename VoxelMapT::Surface;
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

protected:
    void addBeams(const Vec3f& origin, const PointCloudT& points);
    UpdateResult finishUpdate(const Vec3f& origin, const PointCloudT& points);

    void collide(const Vec3f& origin, UpdateResult& result);
    static bool isTurnOf(const Voxel& voxel, uint32_t round, uint32_t interval);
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
    static float grazingRatio(const Beam& beam, const Surface& surface);
    bool isJustMissed(
        const Beam& beam,
        const Vec3f& position,
        float along,
        float aside,
        Voxel& voxel) const;
    static bool isStray(const Voxel& voxel);
    static bool isLone(const Voxel& voxel);
    bool isPassedBeneath(
        const Vec3f& position,
        const BeamIndex::Heading& heading) const;

    void addPoints(const Vec3f& origin, const PointCloudT& points);

protected:
    Params params;

    VoxelMapT voxel_map;
    BeamIndex beam_index;
    uint32_t update_count{0};
    uint32_t extract_count{0};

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
