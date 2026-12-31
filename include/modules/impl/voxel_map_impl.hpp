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

#include <bit>
#include <cmath>
#include <functional>

#include <Eigen/Eigenvalues>

#include "../voxel_map.hpp"


namespace csm
{
namespace perception
{

namespace voxel_map
{

// points this close become one, as a share of the resolution
inline constexpr float MERGE_DISTANCE = 0.7f;
// later points count for at least one part in this many
inline constexpr float MAX_POINT_WEIGHT = 20.f;

// voxels in each direction that a surface is made from
inline constexpr int SURFACE_REACH = 2;
// and how far away they are at most, squared: less than the corners
inline constexpr int MAX_NEIGHBOR_DISTANCE_SQ = 6;
inline constexpr int MIN_SURFACE_POINTS = 5;
// up to this curvature it is flat
inline constexpr float MAX_FLAT_CURVATURE = 0.04f;
// the points of a single ring are on a line: the least there is of their
// variance in one direction of the plane, as a share of that in the other
inline constexpr float MIN_WIDTH_RATIO = 0.05f;

};  // namespace voxel_map


// --- Content -----------------------------------------------------------------

template<typename P>
void VoxelMap<P>::clear()
{
    this->num_voxels = 0;
    this->blocks.clear();
    this->regions.clear();
}

template<typename P>
void VoxelMap<P>::reconfigure(float resolution)
{
    this->clear();
    this->resolution = resolution;
}

template<typename P>
void VoxelMap<P>::addPoint(const PointT& point, const Vec3f& seen_from)
{
    const Vec3i key = this->keyOf(point.getVector3fMap());

    Voxel* voxel = this->findVoxel(key);
    if (!voxel)
    {
        voxel = this->findMergeable(point, key);
    }

    if (voxel)
    {
        mergePoint(*voxel, point);
    }
    else
    {
        voxel = this->createVoxel(point, key);
        // until it is fitted
        voxel->surface.normal =
            (seen_from - point.getVector3fMap()).normalized();
    }
    voxel->seen_from = seen_from;
}

template<typename P>
template<typename Function_T>
size_t VoxelMap<P>::removeIf(
    const Vec3f& min,
    const Vec3f& max,
    Function_T&& is_gone)
{
    this->forEachBlockInBox(
        min,
        max,
        [&](Block& block) { this->findRemoved(block, is_gone); });
    return this->eraseRemoved();
}

template<typename P>
void VoxelMap<P>::crop(const Vec3f& min, const Vec3f& max)
{
    const float block_size = this->resolution * BLOCK_SIDE;
    const auto is_inside = [&](const Vec3i& key, float size)
    {
        const Vec3f corner = key.template cast<float>() * size;
        return (corner.array() >= min.array()).all() &&
               (corner.array() + size <= max.array()).all();
    };
    const auto is_outside = [&](const Voxel& voxel)
    {
        const auto position = voxel.point.getArray3fMap();
        return (position < min.array()).any() || (position > max.array()).any();
    };

    for (const auto& [region_key, region] : this->regions)
    {
        if (is_inside(region_key, block_size * REGION_SIDE))
        {
            continue;
        }
        for (Block* block : region)
        {
            if (!is_inside(block->key, block_size))
            {
                this->findRemoved(*block, is_outside);
            }
        }
    }
    this->eraseRemoved();
}


// --- Points ------------------------------------------------------------------

template<typename P>
typename VoxelMap<P>::Voxel* VoxelMap<P>::findMergeable(
    const PointT& point,
    const Vec3i& key) const
{
    float nearest_distance = voxel_map::MERGE_DISTANCE * this->resolution;
    Voxel* nearest = nullptr;
    this->forEachAround(
        key,
        1,
        [&](Voxel& voxel)
        {
            const float distance =
                (voxel.point.getVector3fMap() - point.getVector3fMap()).norm();
            if (distance < nearest_distance)
            {
                nearest_distance = distance;
                nearest = &voxel;
            }
        });
    return nearest;
}

template<typename P>
typename VoxelMap<P>::Voxel* VoxelMap<P>::createVoxel(
    const PointT& point,
    const Vec3i& key)
{
    const uint8_t num_neighbors = this->updateNeighbors(key, false);

    const Vec3i block_key = blockKeyOf(key);
    Block* block = this->findBlock(block_key);
    if (!block)
    {
        block = this->createBlock(block_key);
    }
    const int index = indexInBlock(key);
    block->used_rows[index >> 3] |= 1 << (index & 7);
    block->indices[index] = static_cast<uint16_t>(block->voxels.size());

    Voxel& voxel = block->voxels.emplace_back();
    voxel.point = point;
    voxel.key = key;
    voxel.num_points = 1;
    voxel.num_neighbors = num_neighbors;
    this->num_voxels++;
    return &voxel;
}

template<typename P>
void VoxelMap<P>::mergePoint(Voxel& voxel, const PointT& point)
{
    if (voxel.num_points < std::numeric_limits<uint16_t>::max())
    {
        voxel.num_points++;
    }
    voxel.num_misses = 0;
    voxel.num_doubts = 0;

    // the mean, until there are enough points: then recent ones count for more
    const float share = 1.f / std::min(
                                  static_cast<float>(voxel.num_points),
                                  voxel_map::MAX_POINT_WEIGHT);
    PointT& mean = voxel.point;

#define MERGE_FIELD(field) mean.field += share * (point.field - mean.field);

    MERGE_FIELD(x)
    MERGE_FIELD(y)
    MERGE_FIELD(z)
    if constexpr (pcl::traits::has_intensity<PointT>::value)
    {
        MERGE_FIELD(intensity)
    }
    if constexpr (util::traits::has_reflective<PointT>::value)
    {
        MERGE_FIELD(reflective)
    }
    if constexpr (pcl::traits::has_label<PointT>::value)
    {
        mean.label = point.label;
    }

#undef MERGE_FIELD
}


// --- Removal -----------------------------------------------------------------

template<typename P>
template<typename Function_T>
void VoxelMap<P>::findRemoved(Block& block, Function_T&& is_gone)
{
    for (size_t index = 0; index < block.voxels.size(); index++)
    {
        if (is_gone(block.voxels[index]))
        {
            this->removed_voxels.push_back(
                Location{&block, static_cast<uint16_t>(index)});
        }
    }
}

template<typename P>
size_t VoxelMap<P>::eraseRemoved()
{
    // from the back, since the last voxel of a block fills the gap
    for (auto it = this->removed_voxels.rbegin();
         it != this->removed_voxels.rend();
         ++it)
    {
        this->eraseVoxel(*it);
    }
    const size_t num_removed = this->removed_voxels.size();
    this->removed_voxels.clear();
    return num_removed;
}

template<typename P>
void VoxelMap<P>::eraseVoxel(const Location& location)
{
    Block& block = *location.block;
    const Vec3i key = block.voxels[location.index].key;
    const int index = indexInBlock(key);
    block.used_rows[index >> 3] &= ~(1 << (index & 7));

    if (location.index + 1u < block.voxels.size())
    {
        block.voxels[location.index] = block.voxels.back();
        block.indices[indexInBlock(block.voxels.back().key)] = location.index;
    }
    block.voxels.pop_back();
    this->num_voxels--;
    if (block.voxels.empty())
    {
        this->eraseBlock(blockKeyOf(key));  // not block.key: that goes with it
    }

    this->updateNeighbors(key, true);
}


// --- Surfaces ----------------------------------------------------------------

template<typename P>
bool VoxelMap<P>::Surface::isFlat() const
{
    // comparisons with NaN are false
    return this->curvature < voxel_map::MAX_FLAT_CURVATURE;
}

template<typename P>
uint8_t VoxelMap<P>::updateNeighbors(const Vec3i& key, bool is_gone)
{
    uint8_t num_neighbors = 0;
    this->forEachAround(
        key,
        voxel_map::SURFACE_REACH,
        [&](Voxel& voxel)
        {
            if ((voxel.key - key).squaredNorm() <=
                voxel_map::MAX_NEIGHBOR_DISTANCE_SQ)
            {
                voxel.num_neighbors += is_gone ? -1 : 1;
                voxel.is_surface_outdated = true;
                num_neighbors++;
            }
        });
    return num_neighbors;
}

template<typename P>
void VoxelMap<P>::updateSurface(Voxel& voxel) const
{
    if (voxel.is_surface_outdated)
    {
        voxel.is_surface_outdated = false;
        voxel.surface = this->fitSurface(voxel);
    }
}

template<typename P>
typename VoxelMap<P>::Vec3f VoxelMap<P>::facingNormal(const Voxel& voxel)
{
    // the fit gives either side, at random
    const Vec3f& normal = voxel.surface.normal;
    const Vec3f to_lidar = voxel.seen_from - voxel.point.getVector3fMap();
    return normal.dot(to_lidar) < 0.f ? Vec3f{-normal} : normal;
}

template<typename P>
typename VoxelMap<P>::Surface VoxelMap<P>::fitSurface(const Voxel& voxel) const
{
    // --- Moments of the points around ----------------------------------------
    const float max_distance =
        (voxel_map::SURFACE_REACH + 0.5f) * this->resolution;
    Eigen::Matrix3f sum_of_squares = Eigen::Matrix3f::Zero();
    Vec3f sum = Vec3f::Zero();
    int num_points = 0;
    this->forEachAround(
        voxel.key,
        voxel_map::SURFACE_REACH,
        [&](const Voxel& other)
        {
            const Vec3f offset =
                other.point.getVector3fMap() - voxel.point.getVector3fMap();
            if (offset.squaredNorm() < max_distance * max_distance)
            {
                sum_of_squares.noalias() += offset * offset.transpose();
                sum += offset;
                num_points++;
            }
        });

    Surface surface;
    if (num_points < voxel_map::MIN_SURFACE_POINTS)
    {
        return surface;
    }

    // --- The plane through them ----------------------------------------------
    const Vec3f mean = sum / num_points;
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> solver;
    solver.computeDirect(sum_of_squares / num_points - mean * mean.transpose());
    // across the plane, and in it the lesser and the greater
    const Vec3f variances = solver.eigenvalues();

    surface.normal = solver.eigenvectors().col(0);
    if (variances[1] > voxel_map::MIN_WIDTH_RATIO * variances[2])
    {
        // rounding may put the least a little below zero
        surface.curvature = std::max(0.f, variances[0]) / variances.sum();
    }
    return surface;
}


// --- Lookup ------------------------------------------------------------------

template<typename P>
size_t VoxelMap<P>::KeyHash::operator()(const Vec3i& key) const
{
    constexpr uint64_t MASK = (1ull << 21) - 1;
    uint64_t hash = (static_cast<uint64_t>(key.x()) & MASK) << 42 |
                    (static_cast<uint64_t>(key.y()) & MASK) << 21 |
                    (static_cast<uint64_t>(key.z()) & MASK);
    hash ^= hash >> 31;
    hash *= 0x9E3779B97F4A7C15ull;
    return static_cast<size_t>(hash ^ (hash >> 29));
}

template<typename P>
typename VoxelMap<P>::Vec3i VoxelMap<P>::keyOf(const Vec3f& position) const
{
    return (position / this->resolution)
        .array()
        .floor()
        .template cast<int>()
        .matrix();
}

template<typename P>
typename VoxelMap<P>::Vec3i VoxelMap<P>::blockKeyOf(const Vec3i& key)
{
    return Vec3i{key.x() >> 3, key.y() >> 3, key.z() >> 3};
}

template<typename P>
typename VoxelMap<P>::Vec3i VoxelMap<P>::regionKeyOf(const Vec3i& block_key)
{
    return blockKeyOf(block_key);
}

template<typename P>
int VoxelMap<P>::indexInBlock(const Vec3i& key)
{
    return (key.x() & 7) << 6 | (key.y() & 7) << 3 | (key.z() & 7);
}

template<typename P>
typename VoxelMap<P>::Block* VoxelMap<P>::findBlock(
    const Vec3i& block_key) const
{
    const auto found = this->blocks.find(block_key);
    return found == this->blocks.end() ? nullptr : found->second.get();
}

template<typename P>
typename VoxelMap<P>::Block* VoxelMap<P>::createBlock(const Vec3i& block_key)
{
    auto& block = this->blocks[block_key];
    block = std::make_unique<Block>();
    block->key = block_key;
    this->regions[regionKeyOf(block_key)].push_back(block.get());
    return block.get();
}

template<typename P>
void VoxelMap<P>::eraseBlock(const Vec3i& block_key)
{
    const auto found = this->regions.find(regionKeyOf(block_key));
    Region& region = found->second;
    std::erase(region, this->findBlock(block_key));
    if (region.empty())
    {
        this->regions.erase(found);
    }
    this->blocks.erase(block_key);
}

template<typename P>
typename VoxelMap<P>::Voxel* VoxelMap<P>::findVoxel(const Vec3i& key) const
{
    Block* block = this->findBlock(blockKeyOf(key));
    const int index = indexInBlock(key);
    return block && block->used_rows[index >> 3] >> (index & 7) & 1
               ? &block->voxels[block->indices[index]]
               : nullptr;
}

template<typename P>
template<typename Function_T>
void VoxelMap<P>::forEachAround(
    const Vec3i& key,
    int reach,
    Function_T&& function) const
{
    const Vec3i min_key = key - Vec3i::Constant(reach);
    const Vec3i max_key = key + Vec3i::Constant(reach);
    const Vec3i min_block = blockKeyOf(min_key);
    const Vec3i max_block = blockKeyOf(max_key);

    Vec3i block_key;
    for (block_key.x() = min_block.x(); block_key.x() <= max_block.x();
         block_key.x()++)
    {
        for (block_key.y() = min_block.y(); block_key.y() <= max_block.y();
             block_key.y()++)
        {
            for (block_key.z() = min_block.z(); block_key.z() <= max_block.z();
                 block_key.z()++)
            {
                Block* block = this->findBlock(block_key);
                if (!block)
                {
                    continue;
                }

                // the part of the block that is within reach
                const Vec3i corner = block_key * BLOCK_SIDE;
                const Vec3i from = (min_key - corner).cwiseMax(0);
                const Vec3i to = (max_key - corner).cwiseMin(BLOCK_SIDE - 1);
                const uint32_t z_bits = (2u << to.z()) - (1u << from.z());
                for (int x = from.x(); x <= to.x(); x++)
                {
                    for (int y = from.y(); y <= to.y(); y++)
                    {
                        const uint16_t* row =
                            block->indices + (x << 6 | y << 3);
                        uint32_t used = block->used_rows[x << 3 | y] & z_bits;
                        for (; used; used &= used - 1)
                        {
                            function(
                                block->voxels[row[std::countr_zero(used)]]);
                        }
                    }
                }
            }
        }
    }
}

template<typename P>
template<typename Function_T>
void VoxelMap<P>::forEachBlockInBox(
    const Vec3f& min,
    const Vec3f& max,
    Function_T&& function) const
{
    // points can be up to a voxel outside of theirs, by merging. As floats,
    // since bounds may be infinite.
    const float block_size = this->resolution * BLOCK_SIDE;
    const Vec3f margin = Vec3f::Constant(this->resolution);
    const Vec3f min_block = ((min - margin) / block_size).array().floor();
    const Vec3f max_block = ((max + margin) / block_size).array().floor();
    const auto visit = [&](const Region& region)
    {
        for (Block* block : region)
        {
            const Vec3f key = block->key.template cast<float>();
            if ((key.array() >= min_block.array()).all() &&
                (key.array() <= max_block.array()).all())
            {
                function(*block);
            }
        }
    };

    const Vec3f min_region = (min_block / REGION_SIDE).array().floor();
    const Vec3f max_region = (max_block / REGION_SIDE).array().floor();
    const float num_in_box =
        (max_region - min_region + Vec3f::Ones()).cwiseMax(0.f).prod();
    if (!(num_in_box < static_cast<float>(this->regions.size())))
    {
        // looking all of them up would take longer
        for (const auto& [key, region] : this->regions)
        {
            visit(region);
        }
        return;
    }

    const Vec3i from = min_region.cast<int>();
    const Vec3i to = max_region.cast<int>();
    Vec3i key;
    for (key.x() = from.x(); key.x() <= to.x(); key.x()++)
    {
        for (key.y() = from.y(); key.y() <= to.y(); key.y()++)
        {
            for (key.z() = from.z(); key.z() <= to.z(); key.z()++)
            {
                const auto found = this->regions.find(key);
                if (found != this->regions.end())
                {
                    visit(found->second);
                }
            }
        }
    }
}

template<typename P>
template<typename Function_T>
void VoxelMap<P>::forEachInBox(
    const Vec3f& min,
    const Vec3f& max,
    Function_T&& function) const
{
    this->forEachBlockInBox(
        min,
        max,
        [&](const Block& block)
        { std::for_each(block.voxels.begin(), block.voxels.end(), function); });
}

template<typename P>
template<typename Function_T>
void VoxelMap<P>::forEach(Function_T&& function)
{
    for (auto& [key, block] : this->blocks)
    {
        std::for_each(block->voxels.begin(), block->voxels.end(), function);
    }
}

template<typename P>
size_t VoxelMap<P>::countInBox(const Vec3f& min, const Vec3f& max) const
{
    size_t count = 0;
    this->forEachBlockInBox(
        min,
        max,
        [&](const Block& block) { count += block.voxels.size(); });
    return count;
}

};  // namespace perception
};  // namespace csm
