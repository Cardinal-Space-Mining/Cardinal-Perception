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

#include <tf2_ros/buffer.hpp>

#include <geometry_msgs/msg/pose_stamped.hpp>

#include <csm_utils/pub_map.hpp>
#include <csm_utils/synchronization.hpp>

#include <cardinal_perception/srv/update_path_planning_mode.hpp>

#include <modules/path_planner.hpp>
#include <modules/path_plan_map.hpp>

#include "shared_resources.hpp"
#include "../perception_presets.hpp"


namespace csm
{
namespace perception
{

class PathPlanningWorker
{
    friend class PerceptionNode;

    using RclNode = rclcpp::Node;
    using Tf2Buffer = tf2_ros::Buffer;

    using PoseStampedMsg = geometry_msgs::msg::PoseStamped;

    using UpdatePathPlanSrv = cardinal_perception::srv::UpdatePathPlanningMode;

    using Vec3f = Eigen::Vector3f;

public:
    PathPlanningWorker(RclNode& node, const Tf2Buffer& tf_buffer);
    ~PathPlanningWorker();

public:
    void configure(
        const std::string& odom_frame,
        float map_obstacle_merge_window,
        float passive_crop_horizontal_range,
        float passive_crop_vertical_range);

    void accept(
        const UpdatePathPlanSrv::Request::SharedPtr& req,
        const UpdatePathPlanSrv::Response::SharedPtr& resp);

    util::ResourcePipeline<PathPlanningResources>& getInput();

    void startThreads();
    void stopThreads();

protected:
    void path_planning_thread_worker();
    void updateMap(const PathPlanningResources& buff);
    void planPath(const PathPlanningResources& buff, PoseStampedMsg& target);
    /* Publishes an empty path: planning was attempted and failed (no route,
     * or the target could not be transformed). */
    void publishNoPath(const PathPlanningResources& buff);

protected:
    RclNode& node;
    const Tf2Buffer& tf_buffer;
    util::GenericPubMap pub_map;

    std::string odom_frame;
    float passive_crop_horizontal_range{0.f};
    float passive_crop_vertical_range{0.f};

    std::atomic<bool> threads_running{false};
    std::atomic<bool> srv_enable_state{false};
    std::atomic<bool> need_clear_buffered{false};

    std::thread path_planning_thread;

    std::vector<Vec3f> path;
    PathPlanMap<TraversibilityPointType> pplan_map;
    PathPlanner<TraversibilityPointType> path_planner;
    util::ResourcePipeline<PoseStampedMsg> pplan_target_notifier;
    util::ResourcePipeline<PathPlanningResources> path_planning_resources;
};

};  // namespace perception
};  // namespace csm
