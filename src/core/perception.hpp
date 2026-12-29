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

#include <rclcpp/rclcpp.hpp>

#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include <csm_metrics/stats.hpp>
#include <csm_utils/pub_map.hpp>
#include <csm_utils/ros_utils.hpp>
#include <csm_utils/std_utils.hpp>

#include <cardinal_perception/msg/tags_transform.hpp>
#include <cardinal_perception/srv/update_mining_eval_mode.hpp>
#include <cardinal_perception/srv/update_path_planning_mode.hpp>

#include "threads/imu_worker.hpp"
#include "threads/mapping_worker.hpp"
#include "threads/mining_eval_worker.hpp"
#include "threads/localization_worker.hpp"
#include "threads/path_planning_worker.hpp"
#include "threads/traversibility_worker.hpp"

#include "perception_presets.hpp"


namespace csm
{
namespace perception
{

using namespace util::ros_aliases;


struct PerceptionConfig;

class PerceptionNode : public rclcpp::Node
{
protected:
    using ImuMsg = sensor_msgs::msg::Imu;
    using PointCloudMsg = sensor_msgs::msg::PointCloud2;
    using TagsTransformMsg = cardinal_perception::msg::TagsTransform;

    using SetBoolSrv = std_srvs::srv::SetBool;
    using UpdatePathPlanSrv = cardinal_perception::srv::UpdatePathPlanningMode;
    using UpdateMiningEvalSrv = cardinal_perception::srv::UpdateMiningEvalMode;

    using ProcessStatsCtx = csm::metrics::ProcessStats;

public:
    PerceptionNode();
    ~PerceptionNode();
    DECLARE_IMMOVABLE(PerceptionNode)

    void shutdown();

protected:
    void getParams(PerceptionConfig& cfg);
    /* Hands the parameters of dust_filter to the localization. Unlike the
     * others they can be changed while the node runs. */
    void updateDustFilter();
    /* The same for surface_patch and the mapping. */
    void updateSurfacePatch();
    void initPubSubs(PerceptionConfig& cfg);
    void printStartup(PerceptionConfig& cfg);

private:
    // --- TRANSFORM UTILITEIS -------------------------------------------------
    tf2_ros::Buffer tf_buffer;
    tf2_ros::TransformListener tf_listener;

    // --- CORE COMPONENTS -----------------------------------------------------
    ImuWorker imu_worker;
    LocalizationWorker localization_worker;
    MappingWorker mapping_worker;
    TraversibilityWorker traversibility_worker;
    PathPlanningWorker path_planning_worker;
    MiningEvalWorker mining_eval_worker;

    // --- SUBSCRIPTIONS/SERVICES/PUBLISHERS -----------------------------------
    SharedSub<ImuMsg> imu_sub;
    SharedSub<PointCloudMsg> scan_sub;
    IF_TAG_DETECTION_ENABLED(SharedSub<TagsTransformMsg> detections_sub;)

    SharedSrv<SetBoolSrv> alignment_state_service;
    SharedSrv<UpdatePathPlanSrv> path_plan_service;
    SharedSrv<UpdateMiningEvalSrv> mining_eval_service;

    RclTimer proc_stats_timer;

    rclcpp::node_interfaces::PostSetParametersCallbackHandle::SharedPtr
        params_changed_callback;

    util::GenericPubMap generic_pub;

    // --- METRICS -------------------------------------------------------------
    ProcessStatsCtx process_stats;
};

};  // namespace perception
};  // namespace csm
