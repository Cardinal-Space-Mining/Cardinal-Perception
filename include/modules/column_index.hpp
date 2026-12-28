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
#include <limits>
#include <vector>
#include <cstddef>
#include <cstdint>
#include <algorithm>

#include <Eigen/Core>

#include <pcl/types.h>
#include <pcl/point_cloud.h>

#include <csm_utils/meta_grid.hpp>


namespace csm
{
namespace perception
{

/** Points sorted by the grid column that they are in, to find those near a
 * position. For clouds with few points per column this takes a fraction of the
 * time that a kd-tree does, and there is no tree to build. */
template<typename Point_T>
class ColumnIndex
{
public:
    using PointT = Point_T;
    using Vec3f = Eigen::Vector3f;
    using Vec2i = Eigen::Vector2i;
    using Grid = util::GridMeta<float>;

    struct Nearest
    {
        pcl::index_t index;
        float square_distance;
    };

public:
    ColumnIndex() = default;
    ~ColumnIndex() = default;

public:
    /* Takes in the points of the cloud. All have to be inside of the grid. */
    void build(const Grid& grid, const pcl::PointCloud<PointT>& cloud);
    /* The same with only some of the points. */
    void build(
        const Grid& grid,
        const pcl::PointCloud<PointT>& cloud,
        const pcl::Indices& selection);

    /* Calls function(pcl::index_t index, float square_distance) for every point
     * closer to the position than the radius. */
    template<typename Function_T>
    void forEachWithin(
        const Vec3f& position,
        float radius,
        Function_T&& function) const;

    /* Overwrites the output with the points nearest to the position, nearest
     * first. There are fewer than asked for if the index has fewer. The position
     * has to be inside of the grid. */
    void findNearest(
        const Vec3f& position,
        size_t num_points,
        std::vector<Nearest>& output) const;

protected:
    struct Entry
    {
        Vec3f position;
        pcl::index_t index;
    };

protected:
    void sort(const Grid& grid);
    void measureGaps();
    Vec2i columnOf(const Vec3f& position) const;

    /* Calls function(const Entry&) for the points in a row of columns, from
     * min_x to max_x. Leaves out columns that aren't in the grid. */
    template<typename Function_T>
    void forEachInRow(int min_x, int max_x, int y, Function_T&& function) const;

protected:
    Grid grid;
    int num_x{0};
    int num_y{0};
    float column_size{0.f};

    std::vector<Entry> unsorted_entries;
    std::vector<Entry> entries;
    // where the entries of each column begin, and where the last ones end
    std::vector<uint32_t> first_entries;
    // how many columns away the next one with entries is, in either direction
    std::vector<int> gaps;
};



// --- Implementation ----------------------------------------------------------

template<typename P>
void ColumnIndex<P>::build(
    const Grid& grid,
    const pcl::PointCloud<PointT>& cloud)
{
    this->unsorted_entries.clear();
    this->unsorted_entries.reserve(cloud.size());
    for (size_t i = 0; i < cloud.size(); i++)
    {
        this->unsorted_entries.push_back(
            Entry{
                cloud.points[i].getVector3fMap(),
                static_cast<pcl::index_t>(i)});
    }
    this->sort(grid);
}

template<typename P>
void ColumnIndex<P>::build(
    const Grid& grid,
    const pcl::PointCloud<PointT>& cloud,
    const pcl::Indices& selection)
{
    this->unsorted_entries.clear();
    this->unsorted_entries.reserve(selection.size());
    for (const pcl::index_t index : selection)
    {
        this->unsorted_entries.push_back(
            Entry{cloud.points[index].getVector3fMap(), index});
    }
    this->sort(grid);
}

/* Counts how many there are in each column first, and so knows where they go. */
template<typename P>
void ColumnIndex<P>::sort(const Grid& grid)
{
    const auto last_column =
        grid.expandIdx3(static_cast<int32_t>(grid.size2()) - 1);
    this->grid = grid;
    this->num_x = last_column.x() + 1;
    this->num_y = last_column.y() + 1;
    this->column_size = grid.cellRes2().x();

    this->first_entries.assign(grid.size2() + 1, 0);
    for (const Entry& entry : this->unsorted_entries)
    {
        const Vec2i column = this->columnOf(entry.position);
        this->first_entries[column.y() * this->num_x + column.x() + 1]++;
    }
    for (size_t i = 1; i < this->first_entries.size(); i++)
    {
        this->first_entries[i] += this->first_entries[i - 1];
    }

    // moves the beginnings to the ends, which are the next ones' beginnings
    this->entries.resize(this->unsorted_entries.size());
    for (const Entry& entry : this->unsorted_entries)
    {
        const Vec2i column = this->columnOf(entry.position);
        this->entries
            [this->first_entries[column.y() * this->num_x + column.x()]++] =
            entry;
    }
    for (size_t i = this->first_entries.size() - 1; i > 0; i--)
    {
        this->first_entries[i] = this->first_entries[i - 1];
    }
    this->first_entries[0] = 0;

    this->measureGaps();
}

/* A column's gap is one more than the least of those around it. Two passes over
 * the grid carry that along, once from each corner. */
template<typename P>
void ColumnIndex<P>::measureGaps()
{
    const int num_x = this->num_x;
    const int num_y = this->num_y;
    const int max_gap = std::max(num_x, num_y);

    this->gaps.resize(static_cast<size_t>(num_x) * num_y);
    const auto lower_to = [&](int& gap, int x, int y)
    {
        if (x >= 0 && x < num_x && y >= 0 && y < num_y)
        {
            gap = std::min(gap, this->gaps[y * num_x + x] + 1);
        }
    };

    for (int y = 0; y < num_y; y++)
    {
        for (int x = 0; x < num_x; x++)
        {
            const int column = y * num_x + x;
            int gap =
                this->first_entries[column + 1] > this->first_entries[column]
                    ? 0
                    : max_gap;
            lower_to(gap, x - 1, y);
            lower_to(gap, x - 1, y - 1);
            lower_to(gap, x, y - 1);
            lower_to(gap, x + 1, y - 1);
            this->gaps[column] = gap;
        }
    }
    for (int y = num_y - 1; y >= 0; y--)
    {
        for (int x = num_x - 1; x >= 0; x--)
        {
            int& gap = this->gaps[y * num_x + x];
            lower_to(gap, x + 1, y);
            lower_to(gap, x + 1, y + 1);
            lower_to(gap, x, y + 1);
            lower_to(gap, x - 1, y + 1);
        }
    }
}

/* The mean of points in a column may lie outside by rounding, so this clamps. */
template<typename P>
typename ColumnIndex<P>::Vec2i ColumnIndex<P>::columnOf(
    const Vec3f& position) const
{
    const Vec2i column =
        this->grid.getBoundingCellPos(Eigen::Vector2f{position.head<2>()});
    return Vec2i{
        std::clamp(column.x(), 0, this->num_x - 1),
        std::clamp(column.y(), 0, this->num_y - 1)};
}

template<typename P>
template<typename Function_T>
void ColumnIndex<P>::forEachInRow(
    int min_x,
    int max_x,
    int y,
    Function_T&& function) const
{
    min_x = std::max(min_x, 0);
    max_x = std::min(max_x, this->num_x - 1);
    if (y < 0 || y >= this->num_y || min_x > max_x)
    {
        return;
    }
    const uint32_t end = this->first_entries[y * this->num_x + max_x + 1];
    for (uint32_t i = this->first_entries[y * this->num_x + min_x]; i < end;
         i++)
    {
        function(this->entries[i]);
    }
}

template<typename P>
template<typename Function_T>
void ColumnIndex<P>::forEachWithin(
    const Vec3f& position,
    float radius,
    Function_T&& function) const
{
    const Vec2i column = this->columnOf(position);
    const int reach = static_cast<int>(radius / this->column_size) + 1;
    for (int y = column.y() - reach; y <= column.y() + reach; y++)
    {
        this->forEachInRow(
            column.x() - reach,
            column.x() + reach,
            y,
            [&](const Entry& entry)
            {
                const float square_distance =
                    (entry.position - position).squaredNorm();
                if (square_distance < radius * radius)
                {
                    function(entry.index, square_distance);
                }
            });
    }
}

template<typename P>
void ColumnIndex<P>::findNearest(
    const Vec3f& position,
    size_t num_points,
    std::vector<Nearest>& output) const
{
    output.clear();
    const auto consider = [&](const Entry& entry)
    {
        const float square_distance = (entry.position - position).squaredNorm();
        if (output.size() >= num_points)
        {
            if (square_distance >= output.back().square_distance)
            {
                return;
            }
            output.pop_back();
        }
        const auto place = std::upper_bound(
            output.begin(),
            output.end(),
            square_distance,
            [](float distance, const Nearest& nearest)
            { return distance < nearest.square_distance; });
        output.insert(place, Nearest{entry.index, square_distance});
    };

    // squares of columns around the position, each around the one before, until
    // the next is too far away
    const Vec2i column = this->columnOf(position);
    const float to_border =
        this->column_size * 0.5f -
        (this->grid.getCellCenter2(column) - position.head<2>())
            .cwiseAbs()
            .maxCoeff();
    const int max_ring = std::max(this->num_x, this->num_y);
    for (int ring = this->gaps[column.y() * this->num_x + column.x()];
         ring < max_ring && num_points > 0;
         ring++)
    {
        const float min_distance = (ring - 1) * this->column_size + to_border;
        if (output.size() >= num_points && min_distance > 0.f &&
            min_distance * min_distance > output.back().square_distance)
        {
            break;
        }

        const int min_x = column.x() - ring;
        const int max_x = column.x() + ring;
        this->forEachInRow(min_x, max_x, column.y() - ring, consider);
        for (int y = column.y() - ring + 1; y < column.y() + ring; y++)
        {
            this->forEachInRow(min_x, min_x, y, consider);
            this->forEachInRow(max_x, max_x, y, consider);
        }
        if (ring > 0)
        {
            this->forEachInRow(min_x, max_x, column.y() + ring, consider);
        }
    }
}

};  // namespace perception
};  // namespace csm
