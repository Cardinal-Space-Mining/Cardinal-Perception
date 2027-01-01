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

#include <vector>
#include <optional>

#include <Eigen/Geometry>

#include <csm_utils/geometry.hpp>
#include <csm_utils/time_search.hpp>

#include "pose_average.hpp"
#include "trajectory_filter.hpp"


namespace csm
{
namespace perception
{

/* Where odometry's frame is in the map */
struct AlignmentResult
{
    Eigen::Isometry3d odom_in_map;
    // of the newest measurement in it
    double stamp;
};


/** Finds where odometry's frame is in the map, from measurements of the robot's
 *  pose in the map (fiducial detections). Two steps:
 *
 *  1. TrajectoryFilter compares how the measured pose moves with how odometry
 *     moves, and accepts the measurements while the two agree.
 *  2. PoseAverage takes the mean of the accepted ones, since they all measure
 *     the same transform. There is no result before enough of them agree. */
template<typename Pose3_T = util::geom::Pose3d>
class GlobalAlignment
{
    template<typename F>
    using Pose3_ = util::geom::Pose3<F>;

public:
    using Pose3 = Pose3_T;
    using TrajectoryFilterT = TrajectoryFilter<Pose3>;
    using StampedMeasPair = typename TrajectoryFilterT::StampedMeasPair;

public:
    template<typename F>
    void addOdometry(const Pose3_<F>& base_in_odom, double stamp);
    template<typename F>
    void addMeasurement(const Pose3_<F>& base_in_map, double stamp);

    /* Forget all measurements up to the stamp. The result stays until the newer
     * ones have a new one. */
    void restart(double stamp);

    /* Whether the newest measurements move like odometry */
    bool isAccepting() const;
    const std::optional<AlignmentResult>& getResult() const;

    TrajectoryFilterT& getTrajectoryFilter();
    const TrajectoryFilterT& getTrajectoryFilter() const;
    PoseAverage& getAverage();

protected:
    void averageAccepted();

protected:
    TrajectoryFilterT trajectory_filter;
    // of the map's pose in odometry's frame
    PoseAverage average;

    std::optional<AlignmentResult> result;
    double newest_averaged_stamp{0.};
};



// --- Implementation ----------------------------------------------------------

template<typename P>
template<typename F>
void GlobalAlignment<P>::addOdometry(
    const Pose3_<F>& base_in_odom,
    double stamp)
{
    this->trajectory_filter.addOdom(base_in_odom, stamp);
    this->averageAccepted();
}

template<typename P>
template<typename F>
void GlobalAlignment<P>::addMeasurement(
    const Pose3_<F>& base_in_map,
    double stamp)
{
    this->trajectory_filter.addAbsolute(base_in_map, stamp);
    this->averageAccepted();
}


template<typename P>
void GlobalAlignment<P>::restart(double stamp)
{
    this->average.reset();
    // Leaves out what is still in the trajectory filter's window
    this->newest_averaged_stamp = stamp;
}


template<typename P>
bool GlobalAlignment<P>::isAccepting() const
{
    return this->trajectory_filter.getStatus().last_filter_status;
}

template<typename P>
const std::optional<AlignmentResult>& GlobalAlignment<P>::getResult() const
{
    return this->result;
}


template<typename P>
typename GlobalAlignment<P>::TrajectoryFilterT&
    GlobalAlignment<P>::getTrajectoryFilter()
{
    return this->trajectory_filter;
}

template<typename P>
const typename GlobalAlignment<P>::TrajectoryFilterT&
    GlobalAlignment<P>::getTrajectoryFilter() const
{
    return this->trajectory_filter;
}

template<typename P>
PoseAverage& GlobalAlignment<P>::getAverage()
{
    return this->average;
}


template<typename P>
void GlobalAlignment<P>::averageAccepted()
{
    using namespace util::geom::cvt::ops;

    if (!this->isAccepting())
    {
        return;
    }

    const std::vector<StampedMeasPair> new_measurements =
        this->trajectory_filter.getTrajectory(this->newest_averaged_stamp);
    if (new_measurements.empty())
    {
        return;
    }

    for (const StampedMeasPair& measurement : new_measurements)
    {
        const typename TrajectoryFilterT::MeasPair& poses =
            util::tsq::value(measurement);

        typename util::geom::PoseTf3<typename Pose3::Scalar_T>::Tf_T
            base_in_map,
            base_in_odom;
        base_in_map << poses.absolute;
        base_in_odom << poses.odometry;

        // Averaged as the map's pose in odometry's frame: its position is that
        // of the fiducial, so an error in rotation doesn't move it, however far
        // away odometry's origin is
        this->average.add(
            (base_in_odom * base_in_map.inverse()).template cast<double>());
    }
    this->newest_averaged_stamp = util::tsq::tstamp(new_measurements.back());

    const std::optional<Eigen::Isometry3d> map_in_odom = this->average.result();
    if (map_in_odom)
    {
        this->result = AlignmentResult{
            map_in_odom->inverse(),
            this->newest_averaged_stamp};
    }
}

};  // namespace perception
};  // namespace csm
