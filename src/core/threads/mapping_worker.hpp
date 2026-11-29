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

#include <config.hpp>

#include <atomic>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>

#include <csm_utils/pub_map.hpp>
#include <csm_utils/synchronization.hpp>

#include <modules/kfc_map.hpp>
#include <modules/map_octree.hpp>

#include "shared_resources.hpp"
#include "../perception_presets.hpp"


namespace csm
{
namespace perception
{

class MappingWorker
{
    friend class PerceptionNode;

    using RclNode = rclcpp::Node;

    template<typename PointT>
    using SparseMap =
        KFCMap<PointT, MapOctree<PointT, MAP_OCTREE_STORE_NORMALS>>;

public:
    MappingWorker(RclNode& node);
    ~MappingWorker();

public:
    void configure(
        const std::string& odom_frame,
        float map_crop_horizontal_range,
        float map_crop_vertical_range,
        float map_export_horizontal_range,
        float map_export_vertical_range);

    util::ResourcePipeline<MappingResources>& getInput();
    void connectOutput(
        util::ResourcePipeline<TraversibilityResources>&
            traversibility_resources);

    void startThreads();
    void stopThreads();

protected:
    void mapping_thread_worker();
    void mapping_callback(MappingResources& buff);

protected:
    RclNode& node;
    util::GenericPubMap pub_map;

    std::string odom_frame;
    float map_crop_horizontal_range{0.f};
    float map_crop_vertical_range{0.f};
    float map_export_horizontal_range{0.f};
    float map_export_vertical_range{0.f};
    // > 0: also publish the chunk handed to traversability on "map_chunk",
    // at most once per this many seconds (offline evaluation)
    double chunk_debug_period_s{0.};
    double last_chunk_debug_stamp{-1e9};

    std::atomic<bool> threads_running{false};

    SparseMap<MappingPointType> sparse_map;
    util::ResourcePipeline<MappingResources> mapping_resources;
    util::ResourcePipeline<TraversibilityResources>* traversibility_resources{
        nullptr};
    std::thread mapping_thread;
};

};  // namespace perception
};  // namespace csm
