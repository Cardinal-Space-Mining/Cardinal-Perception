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
        this->touched_columns.clear();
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
            const int32_t index = this->voxel_map.addPoint(point, origin);
            if (this->is_surface_tracked)
            {
                this->touched_columns.push_back(
                    this->voxel_map.at(index).key.template head<2>());
            }
        }
    }
}


// --- Collisions --------------------------------------------------------------

template<typename PointT>
void KFCMap<PointT>::collide(const Vec3f& origin, UpdateResult& result)
{
    const int32_t num_voxels = static_cast<int32_t>(this->voxel_map.size());

    // threads would save about a ms per sweep here, but OpenMP's keep a core
    // busy while they wait for the next one
    this->gone_indices.clear();
    for (int32_t index = 0; index < num_voxels; index++)
    {
        Voxel& voxel = this->voxel_map.at(index);
        const Vec3f position = voxel.point.getVector3fMap() - origin;
        const float range = position.norm();
        if (range > this->params.delete_max_range || range <= 0.f)
        {
            continue;
        }

        const bool is_its_turn =
            (static_cast<uint32_t>(index) + this->update_count) %
                CHECK_INTERVAL ==
            0;
        if (this->isGone(voxel, position, range, is_its_turn))
        {
            this->gone_indices.push_back(index);
        }
        result.points_searched++;
    }

    for (const int32_t index : this->gone_indices)
    {
        if (this->is_surface_tracked)
        {
            this->touched_columns.push_back(
                this->voxel_map.at(index).key.template head<2>());
        }
        this->voxel_map.remove(index);
    }
    result.points_deleted = static_cast<uint32_t>(this->gone_indices.size());
}

/* @param position Where the point is from the LiDAR.
 * @param is_its_turn Whether to check what isn't checked in every sweep. */
template<typename PointT>
bool KFCMap<PointT>::isGone(
    Voxel& voxel,
    const Vec3f& position,
    float range,
    bool is_its_turn) const
{
    const auto heading = BeamIndex::headingOf(position / range);
    Evidence evidence;
    this->beam_index.forEachNear(
        heading,
        [&](const Beam& beam)
        { this->judge(beam, position, range, voxel, evidence); });

    if (evidence.is_hit)
    {
        voxel.num_misses = 0;
        voxel.num_doubts = 0;
        return false;
    }
    if (evidence.is_passed_through || evidence.is_replaced)
    {
        return true;
    }

    if (evidence.is_just_missed || (is_its_turn && !evidence.is_hidden &&
                                    this->isPassedBeneath(position, heading)))
    {
        voxel.num_doubts++;
    }
    if ((evidence.is_hidden && voxel.num_points <= MAX_STRAY_POINTS) ||
        (is_its_turn && this->isLone(voxel)))
    {
        voxel.num_misses++;
    }
    return voxel.num_doubts >= std::min<int>(voxel.num_points, MAX_DOUBTS) ||
           voxel.num_misses >= MAX_MISSES;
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
    const float resolution = this->voxel_map.getResolution();

    // --- Does it touch the point? --------------------------------------------
    const float along = position.dot(beam.direction);
    const float aside = (position - along * beam.direction).norm();
    if (aside > this->params.radial_dist_thresh ||
        aside > this->params.frustum_search_radius * range)
    {
        evidence.is_just_missed |=
            aside <= NEAR_MISS_RATIO * this->params.radial_dist_thresh &&
            this->isJustMissed(beam, position, along, aside, voxel);
        return;
    }

    // --- Where does it meet the surface? -------------------------------------
    // without a surface, the point faces the beam
    float crossing = along;
    float incidence = 1.f;
    this->voxel_map.updateSurface(voxel);
    if (voxel.is_flat)
    {
        const float slope = beam.direction.dot(voxel.normal);
        incidence = std::abs(slope);
        if (incidence < MIN_INCIDENCE)
        {
            evidence.is_passed_through |=
                beam.length - along > 2.f * resolution;
            return;
        }
        crossing = position.dot(voxel.normal) / slope;
        if (std::abs(crossing - along) > 2.f * resolution)
        {
            // it goes past the point, and meets the surface elsewhere
            return;
        }
    }

    // --- Where does it end? --------------------------------------------------
    const float beyond = beam.length - crossing;
    const float distance = std::abs(beyond) * incidence;
    if (std::abs(beyond) <= resolution ||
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

/* Whether a beam that passes a point this close goes on behind it, and not just
 * to the surface that the point is on. */
template<typename PointT>
bool KFCMap<PointT>::isJustMissed(
    const Beam& beam,
    const Vec3f& position,
    float along,
    float aside,
    Voxel& voxel) const
{
    const float resolution = this->voxel_map.getResolution();
    if (beam.length - along <= resolution + MIN_BEYOND_RATIO * aside)
    {
        return false;
    }

    this->voxel_map.updateSurface(voxel);
    if (voxel.num_neighbors >= MIN_SAFE_NEIGHBORS)
    {
        return false;
    }
    // infinitely long beams leave every surface but those along them
    const Vec3f end = beam.direction * std::min(beam.length, 1e3f) - position;
    return !voxel.is_flat ||
           std::abs(end.dot(voxel.normal)) > 1.5f * resolution;
}

template<typename PointT>
bool KFCMap<PointT>::isLone(Voxel& voxel) const
{
    if (voxel.num_points > MAX_LONE_POINTS)
    {
        return false;
    }
    this->voxel_map.updateSurface(voxel);
    return voxel.num_neighbors < MIN_LONE_NEIGHBORS;
}

template<typename PointT>
bool KFCMap<PointT>::isPassedBeneath(
    const Vec3f& position,
    const BeamIndex::Heading& heading) const
{
    if (this->params.ring_spacing <= 0.f)
    {
        return false;
    }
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
    for (const Voxel& voxel : this->voxel_map.getVoxels())
    {
        const auto position = voxel.point.getArray3fMap();
        if ((position >= min.array()).all() && (position <= max.array()).all())
        {
            output.points.push_back(voxel.point);
        }
    }
    output.width = output.points.size();
    output.height = 1;
    output.is_dense = true;
}

template<typename PointT>
void KFCMap<PointT>::extractAll(pcl::PointCloud<pcl::PointNormal>& output)
{
    std::unique_lock<std::mutex> lock{this->mtx};

    output.points.clear();
    output.points.reserve(this->voxel_map.size());
    const int32_t num_voxels = static_cast<int32_t>(this->voxel_map.size());
    for (int32_t index = 0; index < num_voxels; index++)
    {
        Voxel& voxel = this->voxel_map.at(index);
        this->voxel_map.updateShownNormal(voxel);

        auto& point = output.points.emplace_back();
        point.getVector3fMap() = voxel.point.getVector3fMap();
        point.getNormalVector3fMap() = voxel.shown_normal;
        point.curvature = 0.f;
    }
    output.width = output.points.size();
    output.height = 1;
    output.is_dense = true;
}

template<typename PointT>
void KFCMap<PointT>::trackSurface(bool is_tracked)
{
    std::unique_lock<std::mutex> lock{this->mtx};

    this->is_surface_tracked = is_tracked;
    this->touched_columns.clear();
}

template<typename PointT>
void KFCMap<PointT>::extractChangedSurface(
    float min_z,
    float max_z,
    std::vector<SurfaceColumn>& output)
{
    std::unique_lock<std::mutex> lock{this->mtx};

    this->summarizeColumns(this->touched_columns, min_z, max_z, output);
    this->touched_columns.clear();
}

template<typename PointT>
void KFCMap<PointT>::extractSurface(
    float min_z,
    float max_z,
    std::vector<SurfaceColumn>& output)
{
    std::unique_lock<std::mutex> lock{this->mtx};

    std::vector<Vec2i> columns;
    columns.reserve(this->voxel_map.size());
    for (const Voxel& voxel : this->voxel_map.getVoxels())
    {
        columns.push_back(voxel.key.template head<2>());
    }
    this->summarizeColumns(columns, min_z, max_z, output);
    // those that only have something outside of the given heights
    std::erase_if(
        output,
        [](const SurfaceColumn& column) { return std::isnan(column.height); });
}

template<typename PointT>
void KFCMap<PointT>::summarizeColumns(
    std::vector<Vec2i>& columns,
    float min_z,
    float max_z,
    std::vector<SurfaceColumn>& output) const
{
    const std::vector<Voxel>& voxels = this->voxel_map.getVoxels();

    output.clear();
    this->voxel_map.forEachColumn(
        columns,
        min_z,
        max_z,
        [&](const Vec2i& key, const std::vector<int32_t>& indices)
        {
            SurfaceColumn& column = output.emplace_back();
            column.key = key;
            for (const int32_t index : indices)
            {
                const float z = voxels[index].point.z;
                // comparisons with NaN are false
                if (z - column.height > MAX_SURFACE_GAP)
                {
                    break;
                }
                column.height = std::fmax(column.height, z);
                column.num_points += voxels[index].num_points;
            }
        });
}

};  // namespace perception
};  // namespace csm
