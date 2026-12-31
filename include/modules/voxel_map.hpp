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

#include <limits>
#include <memory>
#include <vector>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <algorithm>
#include <unordered_map>

#include <Eigen/Core>

#include <pcl/point_types.h>

#include <point_def.hpp>


namespace csm
{
namespace perception
{

/** Points on a voxel grid, at most one per voxel, each the mean of the points
 * that were added to it. Holds what KFCMap needs to know about each.
 *
 * Voxels are stored one after the other. Their indices are found through
 * blocks of 8 x 8 x 8, which are in a hash map, and the blocks in a box through
 * regions of 8 x 8 x 8 blocks, which are in another. An octree would have a
 * node for every halving in between: here, a voxel is always two steps away,
 * and its neighbors are mostly in the same block. */
template<typename Point_T>
class VoxelMap
{
    static_assert(pcl::traits::has_xyz<Point_T>::value);

public:
    using PointT = Point_T;
    using Vec3f = Eigen::Vector3f;
    using Vec3i = Eigen::Vector3i;

    /* The plane through the points around a voxel's */
    struct Surface
    {
        Vec3f normal{Vec3f::Zero()};  // zero if there are too few points
        /* How much of the points' variance is across the plane: 0 if it is
         * flat, up to 1/3 if there is no surface. NaN if they don't make a
         * plane, being too few or on a line. The same as PCL's. */
        float curvature{std::numeric_limits<float>::quiet_NaN()};
        uint8_t num_neighbors{0};

        bool isFlat() const;
    };

    struct Voxel
    {
        PointT point;
        Vec3i key;

        Surface surface;  // see updateSurface()
        bool is_surface_outdated{true};

        bool is_removed{false};
        uint16_t num_points{0};

        // since the last point: how often it was found hidden or alone, and how
        // often a beam passed that makes it unlikely
        uint8_t num_misses{0};
        uint8_t num_doubts{0};

        // only to be shown, see updateShownSurface()
        Surface shown_surface;
        Vec3f seen_from{Vec3f::Zero()};  // where the LiDAR was at the last hit
        bool is_shown_surface_outdated{true};
    };

public:
    explicit VoxelMap(float resolution) : resolution{resolution} {}
    ~VoxelMap() = default;

public:
    void clear();
    /* Also clears the map. */
    void reconfigure(float resolution);

    inline float getResolution() const { return this->resolution; }
    inline size_t size() const { return this->voxels.size(); }
    inline size_t numBlocks() const { return this->blocks.size(); }
    inline const std::vector<Voxel>& getVoxels() const { return this->voxels; }
    inline Voxel& at(int32_t index) { return this->voxels[index]; }

    /* Merges the point into the voxel beside it, if there is one close enough,
     * or else into the one it is in.
     * @param seen_from Where the LiDAR is. */
    void addPoint(const PointT& point, const Vec3f& seen_from);

    /* Marks a voxel as removed. Indices stay valid until compact(). */
    void remove(int32_t index);
    /* Drops removed voxels for good, which changes the indices. */
    void compact();

    /* Removes everything outside of the bounds. */
    void crop(const Vec3f& min, const Vec3f& max);

    /* Calls function(int32_t index) for the voxels in a box, and for others that
     * are not. Takes as long as there are voxels in it, however many there are
     * elsewhere. */
    template<typename Function_T>
    void forEachInBox(const Vec3f& min, const Vec3f& max, Function_T&& function)
        const;
    /* The most voxels that can be in a box. */
    size_t countInBox(const Vec3f& min, const Vec3f& max) const;

    /* Fits a plane to the points around, for voxels where that changed. */
    void updateSurface(Voxel& voxel) const;
    /* The same for shown_surface, whose normal is on the side that the LiDAR
     * saw, and a rough guess if the points around aren't flat. Apart from the
     * above so that looking at the map doesn't change what becomes of it. */
    void updateShownSurface(Voxel& voxel) const;

protected:
    static constexpr int BLOCK_SIDE = 8;
    static constexpr int BLOCK_SIZE = BLOCK_SIDE * BLOCK_SIDE * BLOCK_SIDE;

    struct Block
    {
        Block() { std::fill(std::begin(indices), std::end(indices), -1); }

        Vec3i key;
        int num_voxels{0};
        // a bit for every voxel there is, by x and y, so that empty ones are
        // skipped fast
        uint8_t used_rows[BLOCK_SIDE * BLOCK_SIDE]{};
        int32_t indices[BLOCK_SIZE];
    };

    // the blocks in a cube of so many to a side
    static constexpr int REGION_SIDE = 8;
    using Region = std::vector<Block*>;

    struct KeyHash
    {
        size_t operator()(const Vec3i& key) const;
    };

protected:
    Vec3i keyOf(const Vec3f& position) const;
    static Vec3i blockKeyOf(const Vec3i& key);
    static Vec3i regionKeyOf(const Vec3i& block_key);
    static int indexInBlock(const Vec3i& key);

    Block* findBlock(const Vec3i& block_key) const;
    int32_t findVoxel(const Vec3i& key) const;
    void setIndex(const Vec3i& key, int32_t index);
    Block* createBlock(const Vec3i& block_key);
    void eraseBlock(const Vec3i& block_key);

    int32_t findMergeable(const PointT& point, const Vec3i& key) const;
    int32_t createVoxel(const PointT& point, const Vec3i& key);
    static void mergePoint(Voxel& voxel, const PointT& point);
    void outdateSurfaces(const Vec3i& key);
    Surface fitSurface(const Voxel& voxel) const;

    /* Calls function(int32_t index) for the voxels up to `reach` away. */
    template<typename Function_T>
    void forEachAround(const Vec3i& key, int reach, Function_T&& function)
        const;

    /* Calls function(const Block&) for the blocks that a box touches. */
    template<typename Function_T>
    void forEachBlockInBox(
        const Vec3f& min,
        const Vec3f& max,
        Function_T&& function) const;

protected:
    float resolution;

    std::vector<Voxel> voxels;
    std::vector<int32_t> removed_indices;
    std::unordered_map<Vec3i, std::unique_ptr<Block>, KeyHash> blocks;
    std::unordered_map<Vec3i, Region, KeyHash> regions;
};

};  // namespace perception
};  // namespace csm

#include "impl/voxel_map_impl.hpp"
