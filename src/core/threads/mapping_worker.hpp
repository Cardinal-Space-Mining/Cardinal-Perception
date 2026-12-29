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
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <std_msgs/msg/header.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <pcl/point_cloud.h>

#include <csm_utils/pub_map.hpp>
#include <csm_utils/synchronization.hpp>

#include <modules/kfc_map.hpp>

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
    /* Can be called while the threads run.
     * @param complete_period_s How often to publish all of the surface. */
    void setSurfacePatch(bool enabled, double complete_period_s);

    util::ResourcePipeline<MappingResources>& getInput();
    void connectOutput(
        util::ResourcePipeline<TraversibilityResources>&
            traversibility_resources);

    void startThreads();
    void stopThreads();

protected:
    void mapping_thread_worker();
    void mapping_callback(MappingResources& buff);

    /* Publishes the clouds that are only there to be looked at. */
    void publishClouds(
        const pcl::PointCloud<MappingPointType>& filtered_scan,
        const std_msgs::msg::Header::_stamp_type& stamp);
    template<typename PointT>
    void publishCloud(
        const std::string& topic,
        const pcl::PointCloud<PointT>& cloud,
        const std_msgs::msg::Header::_stamp_type& stamp);
    template<typename MsgT = sensor_msgs::msg::PointCloud2>
    bool hasSubscribers(const std::string& topic);
    /* Publishes what the sweep changed of the map's surface, or all of it.
     * @param robot_z The robot's height, in the middle of what is looked at. */
    void publishSurface(
        float robot_z,
        const std_msgs::msg::Header::_stamp_type& stamp);

protected:
    RclNode& node;
    util::GenericPubMap pub_map;

    std::string odom_frame;
    float map_crop_horizontal_range{0.f};
    float map_crop_vertical_range{0.f};
    float map_export_horizontal_range{0.f};
    float map_export_vertical_range{0.f};

    std::atomic<bool> surface_patch_enabled{false};
    std::atomic<double> surface_complete_period_s{0.};
    // both used by the mapping thread only
    bool is_surface_watched{false};
    double last_complete_surface_s{0.};

    std::atomic<bool> threads_running{false};

    KFCMap<MappingPointType> sparse_map;
    util::ResourcePipeline<MappingResources> mapping_resources;
    util::ResourcePipeline<TraversibilityResources>* traversibility_resources{
        nullptr};
    std::thread mapping_thread;
};

};  // namespace perception
};  // namespace csm
