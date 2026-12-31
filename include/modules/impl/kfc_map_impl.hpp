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

namespace kfc_map
{

// points of up to so many hits don't stay out of sight, unless they have at
// least MIN_SAFE_NEIGHBORS
inline constexpr int MAX_STRAY_POINTS = 5;
// nor do those of up to so many hits with fewer neighbors than this stay
inline constexpr int MAX_LONE_POINTS = 2;
inline constexpr int MIN_LONE_NEIGHBORS = 4;
// times that either is found so before it is removed
inline constexpr int MAX_MISSES = 12;
// doubts (3.) that a point can withstand at most
inline constexpr int MAX_DOUBTS = 10;
// just missed is up to so many times radial_dist_thresh, and counts for
// points with fewer neighbors than this
inline constexpr float NEAR_MISS_RATIO = 2.f;
inline constexpr int MIN_SAFE_NEIGHBORS = 8;
// beams beneath and lone points are checked for one in so many points per
// sweep
inline constexpr uint32_t CHECK_INTERVAL = 3;
// points whose normals are brought up to date at a time, to be looked at: while
// the LiDAR moves, those of most points change all the time
inline constexpr uint32_t MAX_SHOWN_UPDATES = 20000;
// how much further than its distance to the point a beam below has to go
inline constexpr float MIN_BEYOND_RATIO = 3.f;
// the sensor doesn't see surfaces flatter than this (sine): what looks like
// one is a streak of points along the beams, which somebody left who walked
// through them, or an edge that they grazed
inline constexpr float MIN_INCIDENCE = 0.05f;

};  // namespace kfc_map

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
            this->voxel_map.addPoint(point, origin);
        }
    }
}


// --- Collisions --------------------------------------------------------------

template<typename PointT>
void KFCMap<PointT>::collide(const Vec3f& origin, UpdateResult& result)
{
    // threads would save about a ms per sweep here, but OpenMP's keep a core
    // busy while they wait for the next one
    const Vec3f reach = Vec3f::Constant(this->params.delete_max_range);
    result.points_deleted = static_cast<uint32_t>(this->voxel_map.removeIf(
        origin - reach,
        origin + reach,
        [&](Voxel& voxel)
        {
            const Vec3f position = voxel.point.getVector3fMap() - origin;
            const float range = position.norm();
            if (range > this->params.delete_max_range || range <= 0.f)
            {
                return false;
            }

            result.points_searched++;
            return this->isGone(
                voxel,
                position,
                range,
                isTurnOf(voxel, this->update_count, kfc_map::CHECK_INTERVAL));
        }));
}

/* Whether it is a voxel's turn for something that is done for one in so many at
 * a time. */
template<typename PointT>
bool KFCMap<PointT>::isTurnOf(
    const Voxel& voxel,
    uint32_t round,
    uint32_t interval)
{
    return (static_cast<uint32_t>(voxel.key.sum()) + round) % interval == 0;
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
        {
            if (!evidence.is_hit)
            {
                this->judge(beam, position, range, voxel, evidence);
            }
        });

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
    if ((evidence.is_hidden && isStray(voxel)) ||
        (is_its_turn && isLone(voxel)))
    {
        voxel.num_misses++;
    }
    return voxel.num_doubts >=
               std::min<int>(voxel.num_points, kfc_map::MAX_DOUBTS) ||
           voxel.num_misses >= kfc_map::MAX_MISSES;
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
            aside <=
                kfc_map::NEAR_MISS_RATIO * this->params.radial_dist_thresh &&
            this->isJustMissed(beam, position, along, aside, voxel);
        return;
    }
    // ends there, whatever the surface is
    if (std::abs(beam.length - along) <= resolution)
    {
        evidence.is_hit = true;
        return;
    }

    // --- Where does it meet the surface? -------------------------------------
    // without a surface, the point faces the beam
    float crossing = along;
    float incidence = 1.f;
    this->voxel_map.updateSurface(voxel);
    if (voxel.surface.isFlat())
    {
        const float slope = beam.direction.dot(voxel.surface.normal);
        incidence = std::abs(slope);
        if (incidence < kfc_map::MIN_INCIDENCE)
        {
            evidence.is_passed_through |=
                beam.length - along > 2.f * resolution;
            return;
        }
        crossing = position.dot(voxel.surface.normal) / slope;
        if (std::abs(crossing - along) > 2.f * resolution)
        {
            // it goes past the point, and meets the surface elsewhere
            return;
        }
    }
    else if (
        std::abs(beam.length - along) <=
        resolution + grazingRatio(beam, voxel.surface) * aside)
    {
        return;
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

/* How far before or behind a point a beam can end while both are on the same
 * surface, for every m that it passes beside the point. For surfaces that aren't
 * flat, where only the angle is roughly known. */
template<typename PointT>
float KFCMap<PointT>::grazingRatio(const Beam& beam, const Surface& surface)
{
    if (!std::isfinite(surface.curvature))
    {
        return kfc_map::MIN_BEYOND_RATIO;
    }
    // the rougher the surface, the less certain its normal
    const float incidence = std::abs(beam.direction.dot(surface.normal)) -
                            std::sqrt(surface.curvature);
    return 1.f / std::max(incidence, kfc_map::MIN_INCIDENCE);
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
    if (voxel.num_neighbors >= kfc_map::MIN_SAFE_NEIGHBORS ||
        beam.length - along <= resolution + kfc_map::MIN_BEYOND_RATIO * aside)
    {
        return false;
    }

    this->voxel_map.updateSurface(voxel);
    // infinitely long beams leave every surface but those along them
    const Vec3f end = beam.direction * std::min(beam.length, 1e3f) - position;
    return !voxel.surface.isFlat() ||
           std::abs(end.dot(voxel.surface.normal)) > 1.5f * resolution;
}

template<typename PointT>
bool KFCMap<PointT>::isStray(const Voxel& voxel)
{
    return voxel.num_points <= kfc_map::MAX_STRAY_POINTS &&
           voxel.num_neighbors < kfc_map::MIN_SAFE_NEIGHBORS;
}

template<typename PointT>
bool KFCMap<PointT>::isLone(const Voxel& voxel)
{
    return voxel.num_points <= kfc_map::MAX_LONE_POINTS &&
           voxel.num_neighbors < kfc_map::MIN_LONE_NEIGHBORS;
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
           this->voxel_map.getResolution() + kfc_map::MIN_BEYOND_RATIO * aside;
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
    output.points.reserve(this->voxel_map.countInBox(min, max));
    this->voxel_map.forEachInBox(
        min,
        max,
        [&](const Voxel& voxel)
        {
            const auto position = voxel.point.getArray3fMap();
            if ((position >= min.array()).all() &&
                (position <= max.array()).all())
            {
                output.points.push_back(voxel.point);
            }
        });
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
    const uint32_t interval =
        1 + static_cast<uint32_t>(this->voxel_map.size()) /
                kfc_map::MAX_SHOWN_UPDATES;
    this->voxel_map.forEach(
        [&](Voxel& voxel)
        {
            if (isTurnOf(voxel, this->extract_count, interval))
            {
                this->voxel_map.updateSurface(voxel);
            }

            auto& point = output.points.emplace_back();
            point.getVector3fMap() = voxel.point.getVector3fMap();
            point.getNormalVector3fMap() = this->voxel_map.facingNormal(voxel);
            point.curvature = voxel.surface.curvature;
        });
    this->extract_count++;
    output.width = output.points.size();
    output.height = 1;
    output.is_dense = true;
}

};  // namespace perception
};  // namespace csm
