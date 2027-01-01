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

#include "../traversibility_gen.hpp"

#include <cmath>
#include <numbers>
#include <algorithm>

#include <pcl/features/normal_3d.h>

#include <csm_utils/std_utils.hpp>

#include <util/cloud_ops.hpp>


namespace csm
{
namespace perception
{


template<typename M, typename T>
void TraversibilityGenerator<M, T>::configure(
    float normal_estimation_radius,
    float output_res,
    float grad_search_radius,
    float min_grad_diff,
    float non_traversible_grad_angle,
    float avoidance_radius,
    float trav_score_curvature_weight,
    float trav_score_grad_weight,
    int min_vox_cell_points,
    int interp_sample_count)
{
    this->normal_estimation_radius = normal_estimation_radius;
    this->output_res = output_res;
    this->grad_search_radius = grad_search_radius;
    this->min_grad_diff = min_grad_diff;
    // compared against the gradient direction dotted with the gravity vector,
    // which is the sine of the gradient's angle from horizontal
    this->non_trav_grad_thresh =
        std::sin(non_traversible_grad_angle * (std::numbers::pi / 180.));
    this->avoidance_radius = avoidance_radius;
    this->avoid_radius_sqrd = avoidance_radius * avoidance_radius;
    this->trav_score_curvature_weight = trav_score_curvature_weight;
    this->trav_score_grad_weight = trav_score_grad_weight;
    this->min_vox_cell_points = min_vox_cell_points;
    this->interp_sample_count = interp_sample_count;
}

template<typename M, typename T>
void TraversibilityGenerator<M, T>::processMapPoints(
    const MapPointCloud& map_points,
    const Vec3f& map_min_bound,
    const Vec3f& map_max_bound,
    const Vec3f& map_grav_vec,
    const Vec3f& source_pos)
{
    std::lock_guard lock_{this->mtx};
    this->process(
        map_points,
        map_min_bound,
        map_max_bound,
        map_grav_vec,
        source_pos);
}


template<typename M, typename T>
typename TraversibilityGenerator<M, T>::TravPointCloud&
    TraversibilityGenerator<M, T>::copyPoints(TravPointCloud& copy_cloud) const
{
    this->mtx.lock();
    copy_cloud = this->points;
    this->mtx.unlock();

    return copy_cloud;
}

template<typename M, typename T>
typename TraversibilityGenerator<M, T>::TravPointCloud&
    TraversibilityGenerator<M, T>::swapPoints(TravPointCloud& swap_cloud)
{
    this->mtx.lock();
    std::swap(this->points.points, swap_cloud.points);
    std::swap(this->points.height, swap_cloud.height);
    std::swap(this->points.width, swap_cloud.width);
    std::swap(this->points.is_dense, swap_cloud.is_dense);
    this->mtx.unlock();

    return swap_cloud;
}

template<typename M, typename T>
void TraversibilityGenerator<M, T>::extractTravPoints(
    TravPointCloud& trav_points) const
{
    trav_points.clear();

    this->mtx.lock();
    util::copySelection(this->points, this->trav_selection, trav_points);
    this->mtx.unlock();
}

template<typename M, typename T>
void TraversibilityGenerator<M, T>::extractExtTravPoints(
    TravPointCloud& ext_trav_points) const
{
    ext_trav_points.clear();

    this->mtx.lock();
    util::copySelection(
        this->points,
        this->ext_trav_selection,
        ext_trav_points);
    this->mtx.unlock();
}

template<typename M, typename T>
void TraversibilityGenerator<M, T>::extractNonTravPoints(
    TravPointCloud& non_trav_points) const
{
    non_trav_points.clear();

    this->mtx.lock();
    util::copySelection(this->points, this->avoid_selection, non_trav_points);
    this->mtx.unlock();
}

template<typename M, typename T>
pcl::Indices& TraversibilityGenerator<M, T>::swapTravIndices(
    pcl::Indices& swap_indices)
{
    this->mtx.lock();
    std::swap(this->trav_selection, swap_indices);
    this->mtx.unlock();

    return swap_indices;
}
template<typename M, typename T>
pcl::Indices& TraversibilityGenerator<M, T>::swapExtTravIndices(
    pcl::Indices& swap_indices)
{
    this->mtx.lock();
    std::swap(this->ext_trav_selection, swap_indices);
    this->mtx.unlock();

    return swap_indices;
}
template<typename M, typename T>
pcl::Indices& TraversibilityGenerator<M, T>::swapNonTravIndices(
    pcl::Indices& swap_indices)
{
    this->mtx.lock();
    std::swap(this->avoid_selection, swap_indices);
    this->mtx.unlock();

    return swap_indices;
}



template<typename M, typename T>
void TraversibilityGenerator<M, T>::process(
    const MapPointCloud& map_points,
    const Vec3f& map_min_bound,
    const Vec3f& map_max_bound,
    const Vec3f& map_grav_vec,
    const Vec3f& source_pos)
{
    this->points.clear();
    this->trav_selection.clear();
    this->ext_trav_selection.clear();
    this->avoid_selection.clear();

    this->vox_grid.reconfigure(map_min_bound, map_max_bound, this->output_res);

    this->addVoxelPoints(map_points);
    this->column_index.build(this->vox_grid, this->points);
    this->selectAvoidPoints(map_grav_vec);
    this->fillEmptyColumns(source_pos.z());

    this->column_index.build(
        this->vox_grid,
        this->points,
        this->trav_selection);
    this->spreadAvoidPoints();
    this->weighTravPoints(map_grav_vec);
}

/* Adds the mean of the map's points in every voxel that has enough of them. */
template<typename M, typename T>
void TraversibilityGenerator<M, T>::addVoxelPoints(
    const MapPointCloud& map_points)
{
    using namespace csm::perception::traversibility;

    this->voxel_sums.assign(this->vox_grid.size3(), VoxelSum{});
    for (const auto& map_point : map_points.points)
    {
        const Vec3f position = map_point.getVector3fMap();
        // the bounds may round up to whole voxels
        if (this->vox_grid.isInBoundingBox(position))
        {
            const auto index = static_cast<size_t>(
                this->vox_grid.template getBoundingCellIdx<3>(position));
            if (index < this->voxel_sums.size())
            {
                VoxelSum& sum = this->voxel_sums[index];
                sum.position += position;
                sum.num_points++;
            }
        }
    }

    for (const VoxelSum& sum : this->voxel_sums)
    {
        if (sum.num_points >= std::max(this->min_vox_cell_points, 1))
        {
            auto& point = this->points.points.emplace_back();
            point.getVector3fMap() = sum.position / sum.num_points;
            weight(point) = NOMINAL_MIN_WEIGHT<TravPointT>;
        }
    }
    this->points.width = this->points.points.size();
    this->points.height = 1;
}

/* Sorts out the points with too steep a difference in height around them. */
template<typename M, typename T>
void TraversibilityGenerator<M, T>::selectAvoidPoints(const Vec3f& map_grav_vec)
{
    using namespace csm::perception::traversibility;

    for (size_t i = 0; i < this->points.size(); i++)
    {
        auto& point = this->points.points[i];

        Vec3f lowest = point.getVector3fMap();
        Vec3f highest = lowest;
        this->column_index.forEachWithin(
            point.getVector3fMap(),
            this->grad_search_radius,
            [&](pcl::index_t index, float)
            {
                const auto& neighbor = this->points.points[index];
                if (neighbor.z < lowest.z())
                {
                    lowest = neighbor.getVector3fMap();
                }
                if (neighbor.z > highest.z())
                {
                    highest = neighbor.getVector3fMap();
                }
            });

        if (highest.z() - lowest.z() >= this->min_grad_diff &&
            std::abs((highest - lowest).normalized().dot(map_grav_vec)) >
                this->non_trav_grad_thresh)
        {
            weight(point) = OBSTACLE_MARKER_VAL<TravPointT>;
            this->avoid_selection.push_back(static_cast<pcl::index_t>(i));
        }
        else
        {
            this->trav_selection.push_back(static_cast<pcl::index_t>(i));
        }
    }
}

/* Adds a point to every column of the grid that has none, as high as the nearest
 * points are on average.
 * @param source_height Where to look for them from. */
template<typename M, typename T>
void TraversibilityGenerator<M, T>::fillEmptyColumns(float source_height)
{
    using namespace csm::perception::traversibility;

    this->column_is_used.assign(this->vox_grid.size2(), false);
    for (const auto& point : this->points)
    {
        const auto index =
            static_cast<size_t>(this->vox_grid.template getBoundingCellIdx<2>(
                Vec2f{point.getVector3fMap().template head<2>()}));
        if (index < this->column_is_used.size())
        {
            this->column_is_used[index] = true;
        }
    }

    std::vector<typename ColumnIndexT::Nearest> nearest;
    for (size_t i = 0; i < this->column_is_used.size(); i++)
    {
        if (this->column_is_used[i])
        {
            continue;
        }

        Vec3f center;
        center << this->vox_grid.getCellCenter2(
            this->vox_grid.expandIdx3(static_cast<int32_t>(i))
                .template head<2>()),
            source_height;
        this->column_index.findNearest(
            center,
            static_cast<size_t>(std::max(this->interp_sample_count, 0)),
            nearest);

        float sum_z = 0.f;
        size_t num_samples = 0;
        for (const auto& each : nearest)
        {
            if (!isObstacle(this->points.points[each.index]))
            {
                sum_z += this->points.points[each.index].z;
                num_samples++;
            }
        }
        if (num_samples > 0)
        {
            this->trav_selection.push_back(
                static_cast<pcl::index_t>(this->points.points.size()));
            auto& point = this->points.points.emplace_back();
            point.x = center.x();
            point.y = center.y();
            point.z = sum_z / num_samples;
            weight(point) = NOMINAL_MIN_WEIGHT<TravPointT>;
        }
    }
    this->points.width = this->points.points.size();
    this->points.height = 1;
}

/* Marks the traversible points near those to avoid, the more the nearer. */
template<typename M, typename T>
void TraversibilityGenerator<M, T>::spreadAvoidPoints()
{
    using namespace csm::perception::traversibility;

    for (const pcl::index_t avoid_index : this->avoid_selection)
    {
        this->column_index.forEachWithin(
            this->points.points[avoid_index].getVector3fMap(),
            this->avoidance_radius,
            [&](pcl::index_t index, float square_distance)
            {
                const auto spread_weight = extendedWeight<TravPointT>(
                    1.f - (square_distance / this->avoid_radius_sqrd));
                if (spread_weight > weight(this->points.points[index]))
                {
                    weight(this->points.points[index]) = spread_weight;
                }
            });
    }
}

/* Moves the points marked by spreadAvoidPoints() out of the selection, and gives
 * the others a weight by how rough and how steep it is around them. */
template<typename M, typename T>
void TraversibilityGenerator<M, T>::weighTravPoints(const Vec3f& map_grav_vec)
{
    using namespace csm::perception::traversibility;

    pcl::Indices neighbors;
    for (size_t i = 0; i < this->trav_selection.size(); i++)
    {
        const pcl::index_t index = this->trav_selection[i];
        auto& point = this->points.points[index];

        if (isExtended(point))
        {
            this->ext_trav_selection.push_back(index);
            this->trav_selection[i] = this->trav_selection.back();
            this->trav_selection.pop_back();
            i--;
            continue;
        }

        neighbors.clear();
        this->column_index.forEachWithin(
            point.getVector3fMap(),
            this->normal_estimation_radius,
            [&](pcl::index_t neighbor, float)
            { neighbors.push_back(neighbor); });

        Vec4f plane;
        float curvature;
        pcl::computePointNormal(this->points, neighbors, plane, curvature);

        // normals are not oriented, so use the absolute alignment
        const float grav_align =
            std::abs(map_grav_vec.dot(plane.template head<3>()));
        const float w = (curvature * this->trav_score_curvature_weight) +
                        (1.f - grav_align) * this->trav_score_grad_weight;

        weight(point) = nominalWeight<TravPointT>(std::min(1.f, w));
    }
}

};  // namespace perception
};  // namespace csm
