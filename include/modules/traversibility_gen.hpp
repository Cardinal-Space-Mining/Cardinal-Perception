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
#include <utility>
#include <type_traits>

#include <Eigen/Core>

#include <pcl/pcl_config.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/search/kdtree.h>

#include <csm_utils/meta_grid.hpp>

#include <traversibility_def.hpp>
#include <util/cloud_ops.hpp>


namespace csm
{
namespace perception
{

template<
    typename MapPoint_T = pcl::PointXYZ,
    typename TravPoint_T = pcl::PointXYZI>
class TraversibilityGenerator
{
    static_assert(pcl::traits::has_xyz<MapPoint_T>::value);
    static_assert(
        pcl::traits::has_xyz<TravPoint_T>::value &&
        util::traits::supports_traversibility<TravPoint_T>::value);

private:
    using Vec2f = Eigen::Vector2f;
    using Vec2i = Eigen::Vector2i;
    using Vec3f = Eigen::Vector3f;
    using Vec4f = Eigen::Vector4f;

    using IndicesPair = std::pair<uint32_t, pcl::index_t>;

public:
    using MapPointT = MapPoint_T;
    using TravPointT = TravPoint_T;

    using MapPointCloud = pcl::PointCloud<MapPointT>;
    using TravPointCloud = pcl::PointCloud<TravPointT>;

public:
    TraversibilityGenerator() = default;
    ~TraversibilityGenerator() = default;

public:
    void configure(
        float normal_estimation_radius,
        float output_res,
        float grad_search_radius,
        float min_grad_diff,
        float non_traversible_grad_angle,
        float avoidance_radius,
        float trav_score_curvature_weight,
        float trav_score_grad_weight,
        int min_vox_cell_points,
        int interp_sample_count);

    /* Optional changes to how unseen ground and obstacle clearance are
     * handled. The defaults keep the original behaviour.
     * - interp_max_dist (m, <= 0: unlimited): an empty cell is only filled
     *   from neighbours if an observed point lies within this 2D distance.
     * - unknown_weight (< 0: leave out): weight given to the cells that are
     *   too far from observations to fill; left out, they don't exist for
     *   the planner, which then can't cross them.
     * - inflation_hard_radius, inflation_soft_radius (m, <= 0: off): when
     *   set, obstacle clearance is measured in 2D. Cells closer than the hard
     *   radius (the robot's inscribed radius) get EXTENDED_MAX_WEIGHT, which
     *   no planner weight cap admits; the weight ramps down to the nominal
     *   maximum at the soft radius (the circumscribed radius). This replaces
     *   the 3D avoidance_radius spread. */
    void configureExtensions(
        float interp_max_dist,
        float unknown_weight,
        float inflation_hard_radius,
        float inflation_soft_radius);

    /* Optional footprint check that replaces the gradient obstacle test
     * (radius <= 0: off). Each output cell is judged by the surface patch
     * the robot would stand on: the cell centroids within `radius` (2D).
     * The lowest centroid of each of 8 sectors around the cell is taken as
     * ground and a plane is fitted through them. The cell is an obstacle if
     * the patch rises more than max_step_up above that plane (rocks,
     * walls), drops more than max_step_down below it (craters, trench
     * walls), or the plane is steeper than max_slope_deg. Centroids more
     * than max_height above the plane are ignored (overhangs above the
     * robot). A step needs at least min_step_points centroids beyond the
     * limit, so a single stray point does not block a cell. Cells with
     * fewer than min_sectors occupied sectors are not judged (traversable,
     * as with the gradient test). Below the limits, the weight grows with
     * the largest of step / limit and slope / limit. */
    void configureFootprintCheck(
        float radius,
        float max_step_up,
        float max_step_down,
        float max_slope_deg,
        float max_height,
        int min_sectors,
        int min_step_points);

    /* Optional: ground the robot has occupied is traversable (radius <= 0:
     * off). Each processed chunk's source position is remembered (spaced at
     * least min_spacing apart; positions can also be added directly), and
     * obstacle cells within `radius` (2D) of any remembered position are
     * reclassified as traversable before obstacle inflation. The robot has
     * driven there, so a detection there is a false positive or the robot's
     * own excavation. Radius should stay below the robot's inscribed radius.
     * With max_height >= 0, only cells no higher than max_height above a
     * remembered position are carved (positions are base_link, about 0.1 m
     * above the ground), so a rock beside the track stays an obstacle; on
     * ksc-r1/r2 this didn't keep more of the rocks' surroundings blocked
     * and re-blocked the robot's excavation, so it is off by default. */
    void configureTraversedCarving(
        float radius,
        float min_spacing,
        float max_height = -1.f);
    void addTraversedPosition(const Vec3f& position);

    void processMapPoints(
        const MapPointCloud& map_points,
        const Vec3f& map_min_bound,
        const Vec3f& map_max_bound,
        const Vec3f& map_grav_vec,
        const Vec3f& source_pos);

public:
    TravPointCloud& copyPoints(TravPointCloud& copy_cloud) const;

    /* WARNING : This can only be done once per iteration to extract the
     * processed result! */
    TravPointCloud& swapPoints(TravPointCloud& swap_cloud);

    void extractTravPoints(TravPointCloud& trav_points) const;
    void extractExtTravPoints(TravPointCloud& ext_trav_points) const;
    void extractNonTravPoints(TravPointCloud& non_trav_points) const;

    /* WARNING : This can only be done once per iteration to extract the
     * processed result! */
    pcl::Indices& swapTravIndices(pcl::Indices& swap_indices);
    /* WARNING : This can only be done once per iteration to extract the
     * processed result! */
    pcl::Indices& swapExtTravIndices(pcl::Indices& swap_indices);
    /* WARNING : This can only be done once per iteration to extract the
     * processed result! */
    pcl::Indices& swapNonTravIndices(pcl::Indices& swap_indices);

protected:
    void inflateObstacles2d();
    void classifyByFootprint(const Vec3f& map_grav_vec);
    void classifyByGradient(const Vec3f& map_grav_vec);
    void carveTraversed(const Vec3f& map_min_bound, const Vec3f& map_max_bound);
    void process(
        const MapPointCloud& map_points,
        const Vec3f& map_min_bound,
        const Vec3f& map_max_bound,
        const Vec3f& map_grav_vec,
        const Vec3f& source_pos);

protected:
    pcl::search::KdTree<TravPointT> interp_search_tree;
    pcl::search::KdTree<TravPointT> trav_search_tree;
    util::GridMeta<float> vox_grid;
    std::vector<IndicesPair> cell_pt_indices;
    std::vector<int32_t> interp_index_map;

    TravPointCloud points;
    typename TravPointCloud::Ptr points_ptr;

    pcl::Indices
        trav_selection,  // set of points that are traversible (excluding spread)
        ext_trav_selection,  // extended set of points that may be traversible
        avoid_selection;     // set of points that are not traversible ever

    mutable std::mutex mtx;

    float normal_estimation_radius{0.2};
    float output_res{0.1};
    float grad_search_radius{0.25};
    float min_grad_diff{0.15};
    float non_trav_grad_thresh{0.70710678118f};  // default is sin(45*)
    float avoidance_radius{0.5f};
    float avoid_radius_sqrd{0.25f};
    float trav_score_curvature_weight{5.f};
    float trav_score_grad_weight{1.f};
    int min_vox_cell_points{3};
    int interp_sample_count{7};

    // --- Extensions (configureExtensions) ---
    float interp_max_dist{-1.f};
    float unknown_weight{-1.f};
    float inflation_hard_radius{-1.f};
    float inflation_soft_radius{-1.f};

    // --- Footprint check (configureFootprintCheck) ---
    float footprint_radius{-1.f};
    float footprint_max_step_up{0.12f};
    float footprint_max_step_down{0.12f};
    float footprint_max_slope_tan{0.364f};  // tan(20 deg)
    float footprint_max_height{0.7f};
    int footprint_min_sectors{5};
    int footprint_min_step_points{2};
    std::vector<float> footprint_scores;

    // --- Traversed carving (configureTraversedCarving) ---
    float carve_radius{-1.f};
    float carve_min_spacing{0.05f};
    float carve_max_height{-1.f};
    std::vector<Vec3f> traversed_positions;
    //
};

};  // namespace perception
};  // namespace csm




#ifndef TRAVERSIBILITY_GEN_PRECOMPILED

    #include "impl/traversibility_gen_impl.hpp"

// clang-format off
#define TRAVERSIBILITY_GEN_INSTANTIATE_CLASS_TEMPLATE(MAP_POINT_TYPE, TRAV_POINT_TYPE) \
    template class csm::perception::                                \
        TraversibilityGenerator<MAP_POINT_TYPE, TRAV_POINT_TYPE>;

#define TRAVERSIBILITY_GEN_INSTANTIATE_PCL_DEPENDENCIES(MAP_POINT_TYPE, TRAV_POINT_TYPE) \
    template class pcl::search::KdTree<TRAV_POINT_TYPE>;
// clang-format on

#endif
