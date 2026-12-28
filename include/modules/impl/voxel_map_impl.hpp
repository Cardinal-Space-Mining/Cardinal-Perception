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

#include "../voxel_map.hpp"


namespace csm
{
namespace perception
{

// --- Content -----------------------------------------------------------------

template<typename P>
void VoxelMap<P>::clear()
{
    this->voxels.clear();
    this->removed_indices.clear();
    this->blocks.clear();
    this->last_block = nullptr;
}

template<typename P>
void VoxelMap<P>::reconfigure(float resolution)
{
    this->clear();
    this->resolution = resolution;
}

template<typename P>
void VoxelMap<P>::addPoint(const PointT& point)
{
    const Vec3i key = this->keyOf(point.getVector3fMap());

    int32_t index = this->findVoxel(key);
    if (index < 0)
    {
        index = this->findMergeable(point, key);
    }

    if (index < 0)
    {
        this->createVoxel(point, key);
    }
    else
    {
        mergePoint(this->voxels[index], point);
    }
}

template<typename P>
void VoxelMap<P>::remove(int32_t index)
{
    Voxel& voxel = this->voxels[index];
    if (voxel.is_removed)
    {
        return;
    }

    voxel.is_removed = true;
    this->setIndex(voxel.key, -1);
    this->outdateNormals(voxel.key);
    this->removed_indices.push_back(index);
}

template<typename P>
void VoxelMap<P>::compact()
{
    // from the back, so that what is moved into a gap is never a gap itself
    std::sort(
        this->removed_indices.begin(),
        this->removed_indices.end(),
        std::greater<int32_t>{});

    for (const int32_t index : this->removed_indices)
    {
        const int32_t last_index =
            static_cast<int32_t>(this->voxels.size()) - 1;
        if (index != last_index)
        {
            this->voxels[index] = this->voxels[last_index];
            this->setIndex(this->voxels[index].key, index);
        }
        this->voxels.pop_back();
    }
    this->removed_indices.clear();
}

template<typename P>
void VoxelMap<P>::crop(const Vec3f& min, const Vec3f& max)
{
    const Vec3f block_size = Vec3f::Constant(this->resolution * BLOCK_SIDE);

    std::vector<int32_t> outside;
    for (const auto& [key, block] : this->blocks)
    {
        const Vec3f block_min = this->minCornerOf(*block);
        const Vec3f block_max = block_min + block_size;
        if ((block_min.array() >= min.array()).all() &&
            (block_max.array() <= max.array()).all())
        {
            continue;
        }

        for (const int32_t index : block->indices)
        {
            if (index < 0)
            {
                continue;
            }
            const auto position = this->voxels[index].point.getArray3fMap();
            if ((position < min.array()).any() ||
                (position > max.array()).any())
            {
                outside.push_back(index);
            }
        }
    }

    for (const int32_t index : outside)
    {
        this->remove(index);
    }
    this->compact();
}


// --- Points ------------------------------------------------------------------

template<typename P>
int32_t VoxelMap<P>::findMergeable(const PointT& point, const Vec3i& key) const
{
    float nearest_distance = MERGE_DISTANCE * this->resolution;
    int32_t nearest_index = -1;
    this->forEachAround(
        key,
        1,
        [&](int32_t index)
        {
            const float distance = (this->voxels[index].point.getVector3fMap() -
                                    point.getVector3fMap())
                                       .norm();
            if (distance < nearest_distance)
            {
                nearest_distance = distance;
                nearest_index = index;
            }
        });
    return nearest_index;
}

template<typename P>
void VoxelMap<P>::createVoxel(const PointT& point, const Vec3i& key)
{
    Voxel& voxel = this->voxels.emplace_back();
    voxel.point = point;
    voxel.key = key;
    voxel.num_points = 1;

    this->setIndex(key, static_cast<int32_t>(this->voxels.size()) - 1);
    this->outdateNormals(key);
}

template<typename P>
void VoxelMap<P>::mergePoint(Voxel& voxel, const PointT& point)
{
    if (voxel.num_points < std::numeric_limits<uint16_t>::max())
    {
        voxel.num_points++;
    }
    voxel.num_sweeps_hidden = 0;
    voxel.num_beams_beneath = 0;

    // the mean, until there are enough points: then recent ones count for more
    const float share =
        1.f / std::min(static_cast<float>(voxel.num_points), MAX_POINT_WEIGHT);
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


// --- Normals -----------------------------------------------------------------

template<typename P>
void VoxelMap<P>::outdateNormals(const Vec3i& key)
{
    this->forEachAround(
        key,
        NORMAL_REACH,
        [this](int32_t index)
        { this->voxels[index].is_normal_outdated = true; });
}

template<typename P>
void VoxelMap<P>::updateNormal(Voxel& voxel) const
{
    if (!voxel.is_normal_outdated)
    {
        return;
    }
    voxel.is_normal_outdated = false;
    voxel.is_flat = false;
    voxel.normal.setZero();

    // --- Moments of the points around ----------------------------------------
    const float max_distance = (NORMAL_REACH + 0.5f) * this->resolution;
    Eigen::Matrix3f sum_of_squares = Eigen::Matrix3f::Zero();
    Vec3f sum = Vec3f::Zero();
    int num_points = 0;
    this->forEachAround(
        voxel.key,
        NORMAL_REACH,
        [&](int32_t index)
        {
            const Vec3f offset = this->voxels[index].point.getVector3fMap() -
                                 voxel.point.getVector3fMap();
            if (offset.squaredNorm() < max_distance * max_distance)
            {
                sum_of_squares.noalias() += offset * offset.transpose();
                sum += offset;
                num_points++;
            }
        });
    if (num_points < MIN_NORMAL_POINTS)
    {
        return;
    }

    // --- The plane through them ----------------------------------------------
    const Vec3f mean = sum / num_points;
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> solver{
        sum_of_squares / num_points - mean * mean.transpose()};
    const Vec3f variances = solver.eigenvalues();

    voxel.normal = solver.eigenvectors().col(0);
    // the points of a single ring lie on a line, which has no normal
    voxel.is_flat = variances[0] < MAX_ROUGHNESS * MAX_ROUGHNESS &&
                    variances[1] > MIN_FLATNESS * variances[0] &&
                    variances[1] > MIN_WIDTH_RATIO * variances[2];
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
int VoxelMap<P>::indexInBlock(const Vec3i& key)
{
    return (key.x() & 7) << 6 | (key.y() & 7) << 3 | (key.z() & 7);
}

template<typename P>
typename VoxelMap<P>::Block* VoxelMap<P>::findBlock(
    const Vec3i& block_key) const
{
    if (!this->last_block || this->last_block_key != block_key)
    {
        const auto found = this->blocks.find(block_key);
        if (found == this->blocks.end())
        {
            return nullptr;
        }
        this->last_block = found->second.get();
        this->last_block_key = block_key;
    }
    return this->last_block;
}

template<typename P>
int32_t VoxelMap<P>::findVoxel(const Vec3i& key) const
{
    const Block* block = this->findBlock(blockKeyOf(key));
    return block ? block->indices[indexInBlock(key)] : -1;
}

template<typename P>
void VoxelMap<P>::setIndex(const Vec3i& key, int32_t index)
{
    const Vec3i block_key = blockKeyOf(key);
    Block* block = this->findBlock(block_key);
    if (!block)
    {
        auto& new_block = this->blocks[block_key];
        new_block = std::make_unique<Block>();
        new_block->key = block_key;
        block = new_block.get();
    }

    int32_t& current_index = block->indices[indexInBlock(key)];
    block->num_voxels += (index >= 0) - (current_index >= 0);
    current_index = index;

    if (block->num_voxels <= 0)
    {
        this->blocks.erase(block_key);
        this->last_block = nullptr;
    }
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
                const Block* block = this->findBlock(block_key);
                if (!block)
                {
                    continue;
                }

                // the part of the block that is within reach
                const Vec3i corner = block_key * BLOCK_SIDE;
                const Vec3i from = (min_key - corner).cwiseMax(0);
                const Vec3i to = (max_key - corner).cwiseMin(BLOCK_SIDE - 1);
                for (int x = from.x(); x <= to.x(); x++)
                {
                    for (int y = from.y(); y <= to.y(); y++)
                    {
                        const int32_t* row = block->indices + (x << 6 | y << 3);
                        for (int z = from.z(); z <= to.z(); z++)
                        {
                            if (row[z] >= 0)
                            {
                                function(row[z]);
                            }
                        }
                    }
                }
            }
        }
    }
}

template<typename P>
typename VoxelMap<P>::Vec3f VoxelMap<P>::minCornerOf(const Block& block) const
{
    return block.key.template cast<float>() *
           (this->resolution * static_cast<float>(BLOCK_SIDE));
}

template<typename P>
template<typename Function_T>
void VoxelMap<P>::forEachInRange(
    const Vec3f& center,
    float range,
    Function_T&& function) const
{
    const Vec3f block_size = Vec3f::Constant(this->resolution * BLOCK_SIDE);
    for (const auto& [key, block] : this->blocks)
    {
        const Vec3f block_min = this->minCornerOf(*block);
        const Vec3f nearest =
            center.cwiseMax(block_min).cwiseMin(block_min + block_size);
        if ((nearest - center).squaredNorm() > range * range)
        {
            continue;
        }
        for (const int32_t index : block->indices)
        {
            if (index >= 0)
            {
                function(index);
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
    const Vec3f block_size = Vec3f::Constant(this->resolution * BLOCK_SIDE);
    for (const auto& [key, block] : this->blocks)
    {
        const Vec3f block_min = this->minCornerOf(*block);
        if ((block_min.array() > max.array()).any() ||
            ((block_min + block_size).array() < min.array()).any())
        {
            continue;
        }
        for (const int32_t index : block->indices)
        {
            if (index < 0)
            {
                continue;
            }
            const auto position = this->voxels[index].point.getArray3fMap();
            if ((position >= min.array()).all() &&
                (position <= max.array()).all())
            {
                function(index);
            }
        }
    }
}

};  // namespace perception
};  // namespace csm
