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

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <numbers>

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
void TraversibilityGenerator<M, T>::configureExtensions(
    float interp_max_dist,
    float unknown_weight,
    float inflation_hard_radius,
    float inflation_soft_radius)
{
    this->interp_max_dist = interp_max_dist;
    this->unknown_weight = unknown_weight;
    this->inflation_hard_radius = inflation_hard_radius;
    this->inflation_soft_radius =
        std::max(inflation_soft_radius, inflation_hard_radius);
}

template<typename M, typename T>
void TraversibilityGenerator<M, T>::configureFootprintCheck(
    float radius,
    float max_step_up,
    float max_step_down,
    float max_slope_deg,
    float max_height,
    int min_sectors,
    int min_step_points)
{
    this->footprint_radius = radius;
    this->footprint_max_step_up = max_step_up;
    this->footprint_max_step_down = max_step_down;
    this->footprint_max_slope_tan =
        std::tan(max_slope_deg * (std::numbers::pi / 180.));
    this->footprint_max_height = max_height;
    this->footprint_min_sectors = std::clamp(min_sectors, 3, 8);
    this->footprint_min_step_points = std::max(min_step_points, 1);
}

template<typename M, typename T>
void TraversibilityGenerator<M, T>::configureTraversedCarving(
    float radius,
    float min_spacing,
    float max_height)
{
    this->carve_radius = radius;
    this->carve_min_spacing = std::max(min_spacing, 0.f);
    this->carve_max_height = max_height;
}

template<typename M, typename T>
void TraversibilityGenerator<M, T>::addTraversedPosition(const Vec3f& position)
{
    if (this->carve_radius <= 0.f)
    {
        return;
    }
    if (!this->traversed_positions.empty() &&
        (this->traversed_positions.back() - position)
                .template head<2>()
                .norm() < this->carve_min_spacing)
    {
        return;
    }
    this->traversed_positions.push_back(position);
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
void TraversibilityGenerator<M, T>::inflateObstacles2d()
{
    using namespace csm::perception::traversibility;

    // flatten the traversable points so clearance is horizontal distance
    TravPointCloud flat;
    flat.points.reserve(this->trav_selection.size());
    for (const pcl::index_t i : this->trav_selection)
    {
        auto& point = flat.points.emplace_back(this->points.points[i]);
        point.z = 0.f;
    }
    flat.width = flat.points.size();
    flat.height = 1;
    if (flat.empty())
    {
        return;
    }

    pcl::search::KdTree<TravPointT> flat_tree;
    flat_tree.setInputCloud(util::wrapUnmanaged(flat));

    pcl::Indices neighbours;
    std::vector<float> dists_sqrd;
    const float soft_range = std::max(
        this->inflation_soft_radius - this->inflation_hard_radius,
        1e-3f);
    for (const pcl::index_t avoid_i : this->avoid_selection)
    {
        TravPointT query = this->points.points[avoid_i];
        query.z = 0.f;
        flat_tree.radiusSearch(
            query,
            this->inflation_soft_radius,
            neighbours,
            dists_sqrd);

        for (size_t k = 0; k < neighbours.size(); k++)
        {
            auto& point =
                this->points.points[this->trav_selection[neighbours[k]]];
            const float distance = std::sqrt(dists_sqrd[k]);
            const float w =
                distance <= this->inflation_hard_radius
                    ? EXTENDED_MAX_WEIGHT<TravPointT>
                    : extendedWeight<TravPointT>(
                          0.7f * (this->inflation_soft_radius - distance) /
                          soft_range);
            if (w > weight(point))
            {
                weight(point) = w;
            }
        }
    }
}

template<typename M, typename T>
void TraversibilityGenerator<M, T>::classifyByGradient(
    const Vec3f& map_grav_vec)
{
    using namespace csm::perception::traversibility;

    pcl::Indices nearest_indices_buff;
    std::vector<float> dists_sqrd_buff;

    for (size_t i = 0; i < this->points.size(); i++)
    {
        auto& pt = this->points.points[i];

        this->interp_search_tree.radiusSearch(
            pt,
            this->grad_search_radius,
            nearest_indices_buff,
            dists_sqrd_buff);

        Vec3f min, max;
        min = max = pt.getVector3fMap();
        for (pcl::index_t idx : nearest_indices_buff)
        {
            const auto& pt_ = this->points[idx];
            if (pt_.z < min.z())
            {
                min = pt_.getVector3fMap();
            }
            if (pt_.z > max.z())
            {
                max = pt_.getVector3fMap();
            }
        }

        if (max.z() - min.z() >= this->min_grad_diff &&
            std::abs((max - min).normalized().dot(map_grav_vec)) >
                this->non_trav_grad_thresh)
        {
            weight(pt) = OBSTACLE_MARKER_VAL<TravPointT>;
            this->avoid_selection.push_back(i);
        }
        else
        {
            this->trav_selection.push_back(i);
        }
    }
}

template<typename M, typename T>
void TraversibilityGenerator<M, T>::classifyByFootprint(
    const Vec3f& map_grav_vec)
{
    using namespace csm::perception::traversibility;

    constexpr int NUM_SECTORS = 8;
    constexpr float SECTOR_SCALE =
        NUM_SECTORS / (2.f * std::numbers::pi_v<float>);

    // heights along "up", positions in the plane normal to it
    Vec3f up = -map_grav_vec.normalized();
    if (up.z() < 0.f)
    {
        up = -up;
    }
    const Vec3f axis_u =
        (std::abs(up.x()) < 0.9f ? Vec3f::UnitX() : Vec3f::UnitY())
            .cross(up)
            .normalized();
    const Vec3f axis_v = up.cross(axis_u);

    const size_t num_points = this->points.size();
    TravPointCloud flat;
    flat.points.resize(num_points);
    flat.width = num_points;
    flat.height = 1;
    std::vector<float> heights(num_points);
    for (size_t i = 0; i < num_points; i++)
    {
        const Vec3f position = this->points.points[i].getVector3fMap();
        flat.points[i].x = position.dot(axis_u);
        flat.points[i].y = position.dot(axis_v);
        flat.points[i].z = 0.f;
        heights[i] = position.dot(up);
    }
    this->footprint_scores.assign(num_points, 0.f);
    if (flat.empty())
    {
        return;
    }

    pcl::search::KdTree<TravPointT> flat_tree;
    flat_tree.setInputCloud(util::wrapUnmanaged(flat));

    pcl::Indices neighbours;
    std::vector<float> dists_sqrd;
    std::vector<float> residuals;
    for (size_t i = 0; i < num_points; i++)
    {
        const auto& center = flat.points[i];
        flat_tree.radiusSearch(
            center,
            this->footprint_radius,
            neighbours,
            dists_sqrd);

        // ground samples: the lowest centroid in each sector
        std::array<pcl::index_t, NUM_SECTORS> lowest;
        lowest.fill(-1);
        for (const pcl::index_t n : neighbours)
        {
            const float du = flat.points[n].x - center.x;
            const float dv = flat.points[n].y - center.y;
            const int sector = static_cast<int>(
                                   (std::atan2(dv, du) +
                                    std::numbers::pi_v<float>)*SECTOR_SCALE) %
                               NUM_SECTORS;
            if (lowest[sector] < 0 || heights[n] < heights[lowest[sector]])
            {
                lowest[sector] = n;
            }
        }

        // plane h = a * du + b * dv + c through the ground samples
        Eigen::Matrix3f normal_matrix = Eigen::Matrix3f::Zero();
        Vec3f normal_rhs = Vec3f::Zero();
        int num_sectors = 0;
        for (const pcl::index_t n : lowest)
        {
            if (n < 0)
            {
                continue;
            }
            const Vec3f row{
                flat.points[n].x - center.x,
                flat.points[n].y - center.y,
                1.f};
            normal_matrix += row * row.transpose();
            normal_rhs += row * heights[n];
            num_sectors++;
        }
        if (num_sectors < this->footprint_min_sectors)
        {
            this->trav_selection.push_back(i);
            continue;
        }
        const Vec3f plane = normal_matrix.ldlt().solve(normal_rhs);

        residuals.clear();
        for (const pcl::index_t n : neighbours)
        {
            const float residual =
                heights[n] -
                (plane[0] * (flat.points[n].x - center.x) +
                 plane[1] * (flat.points[n].y - center.y) + plane[2]);
            if (residual <= this->footprint_max_height)
            {
                residuals.push_back(residual);
            }
        }

        // k-th largest rise and drop, so single stray points don't count
        const size_t k =
            std::min<size_t>(this->footprint_min_step_points, residuals.size());
        std::nth_element(
            residuals.begin(),
            residuals.begin() + (k - 1),
            residuals.end(),
            std::greater<float>{});
        const float rise = residuals[k - 1];
        std::nth_element(
            residuals.begin(),
            residuals.begin() + (k - 1),
            residuals.end());
        const float drop = -residuals[k - 1];
        const float slope_tan = std::hypot(plane[0], plane[1]);

        auto& point = this->points.points[i];
        if (rise > this->footprint_max_step_up ||
            drop > this->footprint_max_step_down ||
            slope_tan > this->footprint_max_slope_tan)
        {
            weight(point) = OBSTACLE_MARKER_VAL<TravPointT>;
            this->avoid_selection.push_back(i);
        }
        else
        {
            this->footprint_scores[i] = std::max(
                {rise / this->footprint_max_step_up,
                 drop / this->footprint_max_step_down,
                 slope_tan / this->footprint_max_slope_tan,
                 0.f});
            this->trav_selection.push_back(i);
        }
    }
}

template<typename M, typename T>
void TraversibilityGenerator<M, T>::carveTraversed(
    const Vec3f& map_min_bound,
    const Vec3f& map_max_bound)
{
    using namespace csm::perception::traversibility;

    // remembered positions that can reach this chunk, flattened (their
    // heights kept alongside)
    TravPointCloud nearby;
    std::vector<float> nearby_heights;
    for (const Vec3f& position : this->traversed_positions)
    {
        if ((position.template head<2>().array() >=
             map_min_bound.template head<2>().array() - this->carve_radius)
                .all() &&
            (position.template head<2>().array() <=
             map_max_bound.template head<2>().array() + this->carve_radius)
                .all())
        {
            auto& point = nearby.points.emplace_back();
            point.x = position.x();
            point.y = position.y();
            point.z = 0.f;
            nearby_heights.push_back(position.z());
        }
    }
    nearby.width = nearby.points.size();
    nearby.height = 1;
    if (nearby.empty() || this->avoid_selection.empty())
    {
        return;
    }

    pcl::search::KdTree<TravPointT> nearby_tree;
    nearby_tree.setInputCloud(util::wrapUnmanaged(nearby));

    pcl::Indices neighbours;
    std::vector<float> dists_sqrd;
    for (size_t k = 0; k < this->avoid_selection.size(); k++)
    {
        const pcl::index_t i = this->avoid_selection[k];
        TravPointT query = this->points.points[i];
        const float height = query.z;
        query.z = 0.f;
        nearby_tree
            .radiusSearch(query, this->carve_radius, neighbours, dists_sqrd);
        const bool driven_over =
            this->carve_max_height < 0.f
                ? !neighbours.empty()
                : std::any_of(
                      neighbours.begin(),
                      neighbours.end(),
                      [&](pcl::index_t n)
                      {
                          return height <=
                                 nearby_heights[n] + this->carve_max_height;
                      });
        if (driven_over)
        {
            weight(this->points.points[i]) = NOMINAL_MIN_WEIGHT<TravPointT>;
            this->trav_selection.push_back(i);
            this->avoid_selection[k] = this->avoid_selection.back();
            this->avoid_selection.pop_back();
            k--;
        }
    }
}

template<typename M, typename T>
void TraversibilityGenerator<M, T>::process(
    const MapPointCloud& map_points,
    const Vec3f& map_min_bound,
    const Vec3f& map_max_bound,
    const Vec3f& map_grav_vec,
    const Vec3f& source_pos)
{
    using namespace csm::perception::traversibility;

    pcl::Indices cell_indices_buff, nearest_indices_buff;
    std::vector<float> dists_sqrd_buff;

    this->points.clear();
    this->trav_selection.clear();
    this->ext_trav_selection.clear();
    this->avoid_selection.clear();

    // 1. REGISTER GRID INDICES FOR EACH INPUT POINT
    this->vox_grid.reconfigure(map_min_bound, map_max_bound, this->output_res);
    this->cell_pt_indices.clear();
    this->cell_pt_indices.reserve(map_points.size());
    for (size_t i = 0; i < map_points.size(); i++)
    {
        const auto& pt3 = map_points.points[i];
        const auto idx =
            this->vox_grid.getBoundingCellIdx<3>(pt3.getVector3fMap());
        if (idx >= 0)
        {
            cell_pt_indices.emplace_back(
                static_cast<uint32_t>(idx),
                static_cast<pcl::index_t>(i));
        }
    }

    // 2. SORT INDICES BY VOXEL INDEX
    std::sort(
        this->cell_pt_indices.begin(),
        this->cell_pt_indices.end(),
        [](const IndicesPair& a, const IndicesPair& b)
        { return a.first < b.first; });

    // 3. COMPUTE CENTROID FOR EACH VOXEL AND EXPORT
    for (size_t i = 0; i < this->cell_pt_indices.size(); i++)
    {
        cell_indices_buff.clear();
        uint32_t curr_cell_idx = this->cell_pt_indices[i].first;

        for (; i < this->cell_pt_indices.size(); i++)
        {
            const auto& pair = this->cell_pt_indices[i];
            if (pair.first == curr_cell_idx)
            {
                cell_indices_buff.push_back(pair.second);
            }
            else
            {
                i--;
                break;
            }
        }

        Vec4f centroid;
        if (cell_indices_buff.size() >=
                static_cast<size_t>(this->min_vox_cell_points) &&
            pcl::compute3DCentroid(map_points, cell_indices_buff, centroid))
        {
            this->points.points.emplace_back().getVector3fMap() =
                centroid.template head<3>();
            weight(this->points.points.back()) = NOMINAL_MIN_WEIGHT<TravPointT>;
        }
    }

    this->points.width = this->points.points.size();
    this->points.height = 1;

    // 4. REBUILD KDTREE
    this->points_ptr = util::wrapUnmanaged(this->points);
    this->interp_search_tree.setInputCloud(this->points_ptr);

    // 5. FILTER NON-TRAV POINTS
    if (this->footprint_radius > 0.f)
    {
        this->classifyByFootprint(map_grav_vec);
    }
    else
    {
        this->footprint_scores.clear();
        this->classifyByGradient(map_grav_vec);
    }
    if (this->carve_radius > 0.f)
    {
        this->addTraversedPosition(source_pos);
        this->carveTraversed(map_min_bound, map_max_bound);
    }

    // 6. TRAVERSE 2D GRID AND FIND EMPTY CELLS
    this->interp_index_map.clear();
    this->vox_grid.initBuffer2(this->interp_index_map, 0);

    size_t n_interp_cells = this->vox_grid.size2();
    for (const auto& pt3 : this->points)
    {
        auto& v = this->vox_grid.getCell(
            this->interp_index_map,
            Vec2f{pt3.getVector3fMap().template head<2>()});

        if (!v)
        {
            n_interp_cells--;
            v--;
        }
    }

    // 7. ITERATE EMPTY CELLS AND FILL VIA INTERPOLATION
    // (iterate flattened cell indices directly so that positions always match
    // the buffer layout -- accumulating float steps can desync the two)
    TravPointT center_pt{0.f, 0.f, source_pos.z()};
    for (size_t cell_i = 0; cell_i < this->interp_index_map.size(); cell_i++)
    {
        if (this->interp_index_map[cell_i])
        {
            continue;
        }

        const Vec2f cell_center = this->vox_grid.getCellCenter2(
            this->vox_grid.expandIdx3(static_cast<int32_t>(cell_i))
                .template head<2>());
        center_pt.x = cell_center.x();
        center_pt.y = cell_center.y();

        if (this->interp_search_tree.nearestKSearch(
                center_pt,
                this->interp_sample_count,
                nearest_indices_buff,
                dists_sqrd_buff))
        {
            float sum_z = 0.f;
            size_t samples = 0;
            float nearest_dist_2d = std::numeric_limits<float>::infinity();
            for (pcl::index_t idx : nearest_indices_buff)
            {
                const auto& sample = this->points.points[idx];
                if (isObstacle(sample))
                {
                    continue;
                }

                sum_z += sample.z;
                samples++;
                nearest_dist_2d = std::min(
                    nearest_dist_2d,
                    std::hypot(sample.x - center_pt.x, sample.y - center_pt.y));
            }

            // too far from anything observed: unknown, not flat ground
            const bool is_unknown = this->interp_max_dist > 0.f &&
                                    nearest_dist_2d > this->interp_max_dist;
            if (samples && (!is_unknown || this->unknown_weight >= 0.f))
            {
                this->trav_selection.push_back(this->points.points.size());
                auto& interp_pt = this->points.points.emplace_back();

                interp_pt.x = center_pt.x;
                interp_pt.y = center_pt.y;
                interp_pt.z = sum_z / samples;
                weight(interp_pt) = NOMINAL_MIN_WEIGHT<TravPointT>;
                if (is_unknown)
                {
                    // kept out of normal scoring in step 10 (extended range)
                    weight(interp_pt) = extendedWeight<TravPointT>(
                        std::clamp(this->unknown_weight, 0.f, 1.f));
                }
            }
        }
    }

    this->points.width = this->points.points.size();
    this->points.height = 1;

    // 8. REBUILD TRAV KDTREE
    this->trav_search_tree.setInputCloud(
        this->points_ptr,
        util::wrapUnmanaged(this->trav_selection));

    // 9. LOOP AVOID POINTS, APPLY SPREAD RADIUS
    if (this->inflation_hard_radius > 0.f)
    {
        this->inflateObstacles2d();
    }
    for (pcl::index_t avoid_i :
         (this->inflation_hard_radius > 0.f ? pcl::Indices{}
                                            : this->avoid_selection))
    {
        this->trav_search_tree.radiusSearch(
            this->points.points[avoid_i],
            this->avoidance_radius,
            nearest_indices_buff,
            dists_sqrd_buff);

        for (size_t i = 0; i < nearest_indices_buff.size(); i++)
        {
            const auto idx = nearest_indices_buff[i];
            const auto w = extendedWeight<TravPointT>(
                1.f - (dists_sqrd_buff[i] / this->avoid_radius_sqrd));
            if (w > weight(this->points.points[idx]))
            {
                weight(this->points.points[idx]) = w;
            }
        }
    }

    // 10. REINDEX TRAV SELECTION AND COMPUTE NORMALS
    for (size_t i = 0; i < this->trav_selection.size(); i++)
    {
        const auto& pt_idx = this->trav_selection[i];
        auto& pt = this->points.points[pt_idx];

        if (isExtended(pt))
        {
            this->ext_trav_selection.push_back(pt_idx);
            this->trav_selection[i] = this->trav_selection.back();
            this->trav_selection.pop_back();
            i--;
        }
        else
        {
            this->trav_search_tree.radiusSearch(
                pt,
                this->normal_estimation_radius,
                nearest_indices_buff,
                dists_sqrd_buff);

            Vec4f plane;
            float curvature;
            pcl::computePointNormal(
                this->points,
                nearest_indices_buff,
                plane,
                curvature);

            // normals are not oriented, so use the absolute alignment
            const float grav_align =
                std::abs(map_grav_vec.dot(plane.template head<3>()));
            float w = (curvature * this->trav_score_curvature_weight) +
                      (1.f - grav_align) * this->trav_score_grad_weight;
            if (static_cast<size_t>(pt_idx) < this->footprint_scores.size())
            {
                w = std::max(w, this->footprint_scores[pt_idx]);
            }

            weight(pt) = nominalWeight<TravPointT>(std::min(1.f, w));
        }
    }
}

};  // namespace perception
};  // namespace csm
