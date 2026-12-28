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

#include <array>
#include <cmath>
#include <vector>
#include <cstddef>
#include <cstdint>
#include <algorithm>

#include <Eigen/Core>


namespace csm
{
namespace perception
{

/** One sweep's beams, to be looked up by direction.
 *
 * Beams are kept in a table over azimuth and the sine of the elevation. Every
 * beam is listed in all the cells that its search radius touches, so that
 * finding the beams around a direction takes a single lookup. */
class BeamIndex
{
public:
    using Vec3f = Eigen::Vector3f;

    struct Beam
    {
        Vec3f direction;
        float length;  // infinite if the beam hit nothing
    };

    /* Where a direction is in the table. Work it out once per direction. */
    struct Heading
    {
        float azimuth;  // see azimuthOf()
        float sin_elevation;
    };

public:
    BeamIndex() = default;
    ~BeamIndex() = default;

public:
    void clear();
    void addBeam(const Vec3f& direction, float length);
    /* Sorts in the beams added since clear().
     * @param search_radius How far from a direction forEachNear() looks (rad). */
    void build(float search_radius);

    static Heading headingOf(const Vec3f& direction);

    /* Calls function(const Beam&) for every beam within the search radius, and
     * for some that are a little further away. */
    template<typename Function_T>
    void forEachNear(const Heading& heading, Function_T&& function) const;

    /* The next beam straight below a direction, or nullptr if there is none
     * within max_angle (rad). */
    const Beam* findBeneath(const Heading& heading, float max_angle) const;

protected:
    struct Entry
    {
        uint32_t beam;
        int32_t next;
    };

    struct ColumnBeam
    {
        float sin_elevation;
        uint32_t beam;
    };

    static constexpr int NUM_COLUMNS = 360;
    // azimuthOf() of a full turn
    static constexpr float FULL_TURN = 8.f;
    static constexpr float MAX_STEEPNESS = 2.f;

protected:
    /* Grows with the azimuth from 0 to FULL_TURN, by 1 to MAX_STEEPNESS per
     * radian. Stands in for the arctangent, which takes much longer. */
    static float azimuthOf(const Vec3f& direction);
    static int columnOf(const Heading& heading);

    int rowOf(float sin_elevation) const;
    void insertBeam(uint32_t beam, float search_radius);

protected:
    std::vector<Beam> beams;

    // linked lists of the beams near every cell
    std::vector<int32_t> first_entries;
    std::vector<uint32_t> used_cells;
    std::vector<Entry> entries;
    int num_rows{0};
    int num_cols{0};

    // the beams in each degree of azimuth, from the lowest to the highest
    std::array<std::vector<ColumnBeam>, NUM_COLUMNS> columns;
};



// --- Implementation ----------------------------------------------------------

inline void BeamIndex::clear() { this->beams.clear(); }

inline void BeamIndex::addBeam(const Vec3f& direction, float length)
{
    this->beams.push_back(Beam{direction, length});
}

inline void BeamIndex::build(float search_radius)
{
    // --- Reset the table -----------------------------------------------------
    const int num_rows = std::max(1, static_cast<int>(2.f / search_radius));
    const int num_cols =
        std::max(1, static_cast<int>(FULL_TURN / (1.5f * search_radius)));
    if (num_rows != this->num_rows || num_cols != this->num_cols)
    {
        this->num_rows = num_rows;
        this->num_cols = num_cols;
        this->first_entries.assign(
            static_cast<size_t>(num_rows) * static_cast<size_t>(num_cols),
            -1);
    }
    else
    {
        for (const uint32_t cell : this->used_cells)
        {
            this->first_entries[cell] = -1;
        }
    }
    this->used_cells.clear();
    this->entries.clear();
    for (auto& column : this->columns)
    {
        column.clear();
    }

    // --- Insert --------------------------------------------------------------
    for (uint32_t i = 0; i < this->beams.size(); i++)
    {
        this->insertBeam(i, search_radius);
    }
    for (auto& column : this->columns)
    {
        std::sort(
            column.begin(),
            column.end(),
            [](const ColumnBeam& a, const ColumnBeam& b)
            { return a.sin_elevation < b.sin_elevation; });
    }
}

inline BeamIndex::Heading BeamIndex::headingOf(const Vec3f& direction)
{
    return Heading{azimuthOf(direction), direction.z()};
}

template<typename Function_T>
inline void BeamIndex::forEachNear(
    const Heading& heading,
    Function_T&& function) const
{
    const int col = std::min(
        static_cast<int>(
            heading.azimuth * (static_cast<float>(this->num_cols) / FULL_TURN)),
        this->num_cols - 1);
    const int cell = this->rowOf(heading.sin_elevation) * this->num_cols + col;

    for (int32_t i = this->first_entries[cell]; i >= 0;
         i = this->entries[i].next)
    {
        function(this->beams[this->entries[i].beam]);
    }
}

inline const BeamIndex::Beam* BeamIndex::findBeneath(
    const Heading& heading,
    float max_angle) const
{
    const auto& column = this->columns[columnOf(heading)];
    const auto above = std::lower_bound(
        column.begin(),
        column.end(),
        heading.sin_elevation,
        [](const ColumnBeam& beam, float sin_elevation)
        { return beam.sin_elevation < sin_elevation; });
    if (above == column.begin())
    {
        return nullptr;
    }

    const ColumnBeam& beneath = *(above - 1);
    // the sine changes by less than the angle does, by the cosine
    const float cos_elevation = std::sqrt(
        std::max(0.f, 1.f - heading.sin_elevation * heading.sin_elevation));
    return heading.sin_elevation - beneath.sin_elevation <=
                   max_angle * cos_elevation
               ? &this->beams[beneath.beam]
               : nullptr;
}

inline float BeamIndex::azimuthOf(const Vec3f& direction)
{
    // walks around a square instead of a circle, by one per half side
    const float x = direction.x();
    const float y = direction.y();
    const float abs_x = std::abs(x);
    const float abs_y = std::abs(y);
    if (abs_x + abs_y <= 0.f)
    {
        return 0.f;
    }
    if (abs_x >= abs_y)
    {
        return x > 0.f ? 1.f + y / abs_x : 5.f - y / abs_x;
    }
    return y > 0.f ? 3.f - x / abs_y : 7.f + x / abs_y;
}

inline int BeamIndex::columnOf(const Heading& heading)
{
    return std::min(
        static_cast<int>(heading.azimuth * (NUM_COLUMNS / FULL_TURN)),
        NUM_COLUMNS - 1);
}

inline int BeamIndex::rowOf(float sin_elevation) const
{
    return std::clamp(
        static_cast<int>((sin_elevation + 1.f) * 0.5f * this->num_rows),
        0,
        this->num_rows - 1);
}

inline void BeamIndex::insertBeam(uint32_t beam, float search_radius)
{
    const Heading heading = headingOf(this->beams[beam].direction);
    this->columns[columnOf(heading)].push_back(
        ColumnBeam{heading.sin_elevation, beam});

    const int first_row = this->rowOf(heading.sin_elevation - search_radius);
    const int last_row = this->rowOf(heading.sin_elevation + search_radius);

    // the search radius spans more azimuth the nearer it is to straight up
    const float highest =
        std::min(1.f, std::abs(heading.sin_elevation) + search_radius);
    const float cos_elevation = std::sqrt(1.f - highest * highest);
    const float azimuth_reach =
        cos_elevation > search_radius
            ? MAX_STEEPNESS * 1.05f * search_radius / cos_elevation
            : FULL_TURN;
    const float cols_per_azimuth =
        static_cast<float>(this->num_cols) / FULL_TURN;
    int first_col = static_cast<int>(
        std::floor((heading.azimuth - azimuth_reach) * cols_per_azimuth));
    int last_col = static_cast<int>(
        std::floor((heading.azimuth + azimuth_reach) * cols_per_azimuth));
    if (last_col - first_col >= this->num_cols)
    {
        first_col = 0;
        last_col = this->num_cols - 1;
    }

    for (int row = first_row; row <= last_row; row++)
    {
        for (int i = first_col; i <= last_col; i++)
        {
            const int col = (i + this->num_cols) % this->num_cols;
            const uint32_t cell =
                static_cast<uint32_t>(row * this->num_cols + col);
            if (this->first_entries[cell] < 0)
            {
                this->used_cells.push_back(cell);
            }
            this->entries.push_back(Entry{beam, this->first_entries[cell]});
            this->first_entries[cell] =
                static_cast<int32_t>(this->entries.size()) - 1;
        }
    }
}

};  // namespace perception
};  // namespace csm
