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

#include <cmath>
#include <algorithm>

#include "../kfc_map.hpp"


namespace csm
{
namespace perception
{

template<typename PointT>
void KFCMap<PointT>::applyParams(const Params& params, float voxel_size)
{
    std::unique_lock<std::mutex> lock{this->mtx};

    this->params = params;
    if (voxel_size > 0.f && voxel_size != this->voxel_map.getResolution())
    {
        this->voxel_map.reconfigure(voxel_size);
    }
}

template<typename PointT>
void KFCMap<PointT>::setBounds(const Vec3f& min, const Vec3f& max)
{
    std::unique_lock<std::mutex> lock{this->mtx};

    this->bounds_min = min;
    this->bounds_max = max;
    this->voxel_map.crop(min, max);
}


// --- Update ------------------------------------------------------------------

template<typename PointT>
typename KFCMap<PointT>::UpdateResult KFCMap<PointT>::updateMap(
    const Vec3f& origin,
    const PointCloudT& points)
{
    std::unique_lock<std::mutex> lock{this->mtx};

    this->addBeams(origin, points);
    return this->finishUpdate(origin, points);
}

template<typename PointT>
template<typename RayDirT>
typename KFCMap<PointT>::UpdateResult KFCMap<PointT>::updateMap(
    const Vec3f& origin,
    const PointCloudT& points,
    const std::vector<RayDirT>& null_rays)
{
    static_assert(pcl::traits::has_normal<RayDirT>::value);

    std::unique_lock<std::mutex> lock{this->mtx};

    this->addBeams(origin, points);
    for (const RayDirT& ray : null_rays)
    {
        this->beam_index.addBeam(
            ray.getNormalVector3fMap(),
            std::numeric_limits<float>::infinity());
    }
    return this->finishUpdate(origin, points);
}

template<typename PointT>
void KFCMap<PointT>::addBeams(const Vec3f& origin, const PointCloudT& points)
{
    this->beam_index.clear();
    for (const PointT& point : points.points)
    {
        const Vec3f beam = point.getVector3fMap() - origin;
        const float length = beam.norm();
        if (std::isfinite(length) && length > 0.f)
        {
            this->beam_index.addBeam(beam / length, length);
        }
    }
}

template<typename PointT>
typename KFCMap<PointT>::UpdateResult KFCMap<PointT>::finishUpdate(
    const Vec3f& origin,
    const PointCloudT& points)
{
    UpdateResult result;
    if (this->voxel_map.size() > 0)
    {
        this->beam_index.build(this->params.frustum_search_radius);
        this->collide(origin, result);
    }
    this->addPoints(origin, points);
    this->voxel_map.compact();
    this->update_count++;

    return result;
}

template<typename PointT>
void KFCMap<PointT>::addPoints(const Vec3f& origin, const PointCloudT& points)
{
    for (const PointT& point : points.points)
    {
        const auto position = point.getArray3fMap();
        // comparisons with NaN are false
        if ((point.getVector3fMap() - origin).norm() <=
                this->params.add_max_range &&
            (position > this->bounds_min.array()).all() &&
            (position < this->bounds_max.array()).all())
        {
            this->voxel_map.addPoint(point);
        }
    }
}


// --- Collisions --------------------------------------------------------------

template<typename PointT>
void KFCMap<PointT>::collide(const Vec3f& origin, UpdateResult& result)
{
    const uint32_t beneath_turn = this->update_count % BENEATH_INTERVAL;

    this->gone_indices.clear();
    this->voxel_map.forEachInRange(
        origin,
        this->params.delete_max_range,
        [&](int32_t index)
        {
            const bool check_beneath =
                this->params.ring_spacing > 0.f &&
                static_cast<uint32_t>(index) % BENEATH_INTERVAL == beneath_turn;
            if (this->isGone(this->voxel_map.at(index), origin, check_beneath))
            {
                this->gone_indices.push_back(index);
            }
            result.points_searched++;
        });

    for (const int32_t index : this->gone_indices)
    {
        this->voxel_map.remove(index);
    }
    result.points_deleted = static_cast<uint32_t>(this->gone_indices.size());
}

template<typename PointT>
bool KFCMap<PointT>::isGone(
    Voxel& voxel,
    const Vec3f& origin,
    bool check_beneath)
{
    const Vec3f position = voxel.point.getVector3fMap() - origin;
    const float range = position.norm();
    if (range > this->params.delete_max_range || range <= 0.f)
    {
        return false;
    }

    const auto heading = BeamIndex::headingOf(position / range);
    Evidence evidence;
    this->beam_index.forEachNear(
        heading,
        [&](const Beam& beam)
        { this->judge(beam, position, range, voxel, evidence); });

    if (evidence.is_hit)
    {
        voxel.num_sweeps_hidden = 0;
        voxel.num_beams_beneath = 0;
        return false;
    }
    if (evidence.is_passed_through || evidence.is_replaced)
    {
        return true;
    }
    if (evidence.is_hidden)
    {
        if (voxel.num_points > MAX_STRAY_POINTS)
        {
            return false;
        }
        voxel.num_sweeps_hidden++;
        return voxel.num_sweeps_hidden >= MAX_STRAY_SWEEPS;
    }
    if (check_beneath && this->isPassedBeneath(position, heading))
    {
        voxel.num_beams_beneath++;
        return voxel.num_beams_beneath >=
               std::min<int>(voxel.num_points, MAX_BEAMS_BENEATH);
    }
    return false;
}

/* Adds what a beam says about a point at the given position from the LiDAR. */
template<typename PointT>
void KFCMap<PointT>::judge(
    const Beam& beam,
    const Vec3f& position,
    float range,
    Voxel& voxel,
    Evidence& evidence) const
{
    // --- Does it touch the point? --------------------------------------------
    const float along = position.dot(beam.direction);
    const float aside = (position - along * beam.direction).norm();
    if (aside > this->params.radial_dist_thresh ||
        aside > this->params.frustum_search_radius * range)
    {
        return;
    }

    // --- Where does it meet the surface? -------------------------------------
    // without a surface, the point faces the beam
    float crossing = along;
    float incidence = 1.f;
    this->voxel_map.updateNormal(voxel);
    if (voxel.is_flat)
    {
        const float slope = beam.direction.dot(voxel.normal);
        incidence = std::abs(slope);
        if (incidence < MIN_INCIDENCE)
        {
            return;
        }
        crossing = position.dot(voxel.normal) / slope;
        if (std::abs(crossing - along) > 2.f * this->voxel_map.getResolution())
        {
            // it goes past the point, and meets the surface elsewhere
            return;
        }
    }

    // --- Where does it end? --------------------------------------------------
    const float beyond = beam.length - crossing;
    const float distance = std::abs(beyond) * incidence;
    if (std::abs(beyond) <= this->voxel_map.getResolution() ||
        distance <= this->params.surface_width * 0.5f)
    {
        evidence.is_hit = true;
    }
    else if (beyond > 0.f)
    {
        evidence.is_passed_through = true;
    }
    else if (distance < this->params.replace_depth)
    {
        evidence.is_replaced = true;
    }
    else
    {
        evidence.is_hidden = true;
    }
}

template<typename PointT>
bool KFCMap<PointT>::isPassedBeneath(
    const Vec3f& position,
    const BeamIndex::Heading& heading) const
{
    const Beam* beam =
        this->beam_index.findBeneath(heading, this->params.ring_spacing);
    if (!beam)
    {
        return false;
    }

    // ground that falls away behind an edge is near below the point, and a beam
    // that only just clears the edge doesn't go far beyond it
    const float along = position.dot(beam->direction);
    const float aside = (position - along * beam->direction).norm();
    return beam->length - along >
           this->voxel_map.getResolution() + MIN_BEYOND_RATIO * aside;
}


// --- Output ------------------------------------------------------------------

template<typename PointT>
void KFCMap<PointT>::extractPoints(
    const Vec3f& min,
    const Vec3f& max,
    PointCloudT& output) const
{
    std::unique_lock<std::mutex> lock{this->mtx};

    output.points.clear();
    const auto& voxels = this->voxel_map.getVoxels();
    this->voxel_map.forEachInBox(
        min,
        max,
        [&](int32_t index) { output.points.push_back(voxels[index].point); });
    output.width = output.points.size();
    output.height = 1;
    output.is_dense = true;
}

template<typename PointT>
void KFCMap<PointT>::extractAll(pcl::PointCloud<pcl::PointNormal>& output) const
{
    std::unique_lock<std::mutex> lock{this->mtx};

    output.points.clear();
    output.points.reserve(this->voxel_map.size());
    for (const Voxel& voxel : this->voxel_map.getVoxels())
    {
        auto& point = output.points.emplace_back();
        point.getVector3fMap() = voxel.point.getVector3fMap();
        point.getNormalVector3fMap() = voxel.normal;
        point.curvature = 0.f;
    }
    output.width = output.points.size();
    output.height = 1;
    output.is_dense = true;
}

};  // namespace perception
};  // namespace csm
