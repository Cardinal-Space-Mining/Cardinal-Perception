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

#include <memory>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <algorithm>

#include <sensor_msgs/msg/point_field.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>


namespace util
{

/* The scan without its ghost points: returns from where nothing is. The LiDAR
 * driver decides which they are and gives them a negative `artifact`, but leaves
 * them in so that recordings are complete. Hands back the scan itself if there
 * is nothing to remove. */
inline sensor_msgs::msg::PointCloud2::ConstSharedPtr withoutGhosts(
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr& scan)
{
    using PointFieldMsg = sensor_msgs::msg::PointField;
    using PointCloudMsg = sensor_msgs::msg::PointCloud2;

    const auto field = std::find_if(
        scan->fields.begin(),
        scan->fields.end(),
        [](const PointFieldMsg& candidate)
        {
            return candidate.name == "artifact" &&
                   candidate.datatype == PointFieldMsg::FLOAT32;
        });
    const size_t num_points = static_cast<size_t>(scan->width) * scan->height;
    if (field == scan->fields.end() || !num_points)
    {
        return scan;
    }

    const auto pointAt = [&](size_t i)
    {
        return scan->data.data() + (i / scan->width) * scan->row_step +
               (i % scan->width) * scan->point_step;
    };
    const auto isGhost = [&](size_t i)
    {
        float artifact;
        std::memcpy(&artifact, pointAt(i) + field->offset, sizeof(artifact));
        return artifact < 0.f;
    };

    size_t first_ghost = 0;
    while (first_ghost < num_points && !isGhost(first_ghost))
    {
        first_ghost++;
    }
    if (first_ghost == num_points)
    {
        return scan;
    }

    auto kept = std::make_shared<PointCloudMsg>();
    kept->header = scan->header;
    kept->fields = scan->fields;
    kept->is_bigendian = scan->is_bigendian;
    kept->is_dense = scan->is_dense;
    kept->point_step = scan->point_step;
    kept->data.reserve(num_points * scan->point_step);
    for (size_t i = 0; i < num_points; i++)
    {
        if (i < first_ghost || !isGhost(i))
        {
            const uint8_t* point = pointAt(i);
            kept->data.insert(
                kept->data.end(),
                point,
                point + scan->point_step);
        }
    }
    kept->height = 1;
    kept->row_step = static_cast<uint32_t>(kept->data.size());
    kept->width = kept->row_step / kept->point_step;
    return kept;
}

}  // namespace util
