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
 * Voxels are stored in blocks of 8 x 8 x 8, so that those next to each other are
 * so in memory too: nearly everything here goes from a voxel to its neighbors.
 * The blocks are in a hash map, and those in a box are found through regions of
 * 8 x 8 x 8 blocks, which are in another. */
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

        bool isFlat() const;
    };

    struct Voxel
    {
        PointT point;
        Vec3i key;

        uint16_t num_points{0};
        uint8_t num_neighbors{0};  // other voxels up to about 2.5 away

        // since the last point: how often it was found hidden or alone, and how
        // often a beam passed that makes it unlikely
        uint8_t num_misses{0};
        uint8_t num_doubts{0};

        Surface surface;  // see updateSurface()
        bool is_surface_outdated{true};

        Vec3f seen_from{Vec3f::Zero()};  // where the LiDAR was at the last hit
    };

public:
    explicit VoxelMap(float resolution) : resolution{resolution} {}
    ~VoxelMap() = default;

public:
    void clear();
    /* Also clears the map. */
    void reconfigure(float resolution);

    inline float getResolution() const { return this->resolution; }
    inline size_t size() const { return this->num_voxels; }
    inline size_t numBlocks() const { return this->blocks.size(); }

    /* Merges the point into the voxel beside it, if there is one close enough,
     * or else into the one it is in.
     * @param seen_from Where the LiDAR is. */
    void addPoint(const PointT& point, const Vec3f& seen_from);

    /* Calls is_gone(Voxel&) for the voxels in a box, and for others that are
     * not, and then removes those for which it was true.
     * @return How many that were. */
    template<typename Function_T>
    size_t removeIf(const Vec3f& min, const Vec3f& max, Function_T&& is_gone);
    /* Removes everything outside of the bounds. */
    void crop(const Vec3f& min, const Vec3f& max);

    /* Calls function(const Voxel&) for the voxels in a box, and for others that
     * are not. Takes as long as there are voxels in it, however many there are
     * elsewhere. */
    template<typename Function_T>
    void forEachInBox(const Vec3f& min, const Vec3f& max, Function_T&& function)
        const;
    /* The most voxels that can be in a box. */
    size_t countInBox(const Vec3f& min, const Vec3f& max) const;
    /* Calls function(Voxel&) for all voxels. */
    template<typename Function_T>
    void forEach(Function_T&& function);

    /* Fits a plane to the points around, for voxels where that changed. */
    void updateSurface(Voxel& voxel) const;
    /* The surface's normal, on the side that the LiDAR saw. A rough guess if it
     * isn't flat. */
    static Vec3f facingNormal(const Voxel& voxel);

protected:
    static constexpr int BLOCK_SIDE = 8;
    static constexpr int BLOCK_SIZE = BLOCK_SIDE * BLOCK_SIDE * BLOCK_SIDE;

    struct Block
    {
        Vec3i key;
        std::vector<Voxel> voxels;
        // a bit for every voxel there is, by x and y, so that empty ones are
        // skipped fast, and where in the vector those are
        uint8_t used_rows[BLOCK_SIDE * BLOCK_SIDE]{};
        uint16_t indices[BLOCK_SIZE];
    };

    struct Location
    {
        Block* block;
        uint16_t index;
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
    Block* createBlock(const Vec3i& block_key);
    void eraseBlock(const Vec3i& block_key);

    Voxel* findVoxel(const Vec3i& key) const;
    Voxel* findMergeable(const PointT& point, const Vec3i& key) const;
    Voxel* createVoxel(const PointT& point, const Vec3i& key);
    static void mergePoint(Voxel& voxel, const PointT& point);

    /* Adds those voxels of a block to removed_voxels for which is_gone(Voxel&)
     * is true. */
    template<typename Function_T>
    void findRemoved(Block& block, Function_T&& is_gone);
    size_t eraseRemoved();
    void eraseVoxel(const Location& location);

    /* Tells the voxels around that this one is new, or gone.
     * @return How many neighbors it has. */
    uint8_t updateNeighbors(const Vec3i& key, bool is_gone);
    Surface fitSurface(const Voxel& voxel) const;

    /* Calls function(Voxel&) for the voxels up to `reach` away. */
    template<typename Function_T>
    void forEachAround(const Vec3i& key, int reach, Function_T&& function)
        const;

    /* Calls function(Block&) for the blocks that a box touches. */
    template<typename Function_T>
    void forEachBlockInBox(
        const Vec3f& min,
        const Vec3f& max,
        Function_T&& function) const;

protected:
    float resolution;

    size_t num_voxels{0};
    std::unordered_map<Vec3i, std::unique_ptr<Block>, KeyHash> blocks;
    std::unordered_map<Vec3i, Region, KeyHash> regions;

    std::vector<Location> removed_voxels;  // until eraseRemoved()
};

};  // namespace perception
};  // namespace csm

#include "impl/voxel_map_impl.hpp"
