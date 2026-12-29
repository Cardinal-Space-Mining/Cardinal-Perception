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

#include <array>
#include <mutex>
#include <string>
#include <cstdint>
#include <cstring>
#include <optional>
#include <algorithm>
#include <vector>
#include <utility>
#include <string_view>
#include <unordered_map>
#include <iostream>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <tf2_ros/buffer.hpp>

#include <pcl_conversions/pcl_conversions.h>

#include <std_msgs/msg/header.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <csm_utils/geometry.hpp>
#include <csm_utils/time_cvt.hpp>
#include <csm_utils/std_utils.hpp>
#include <csm_utils/time_search.hpp>

#include <point_def.hpp>
#include <util/cloud_ops.hpp>

#include "imu_integrator.hpp"


namespace csm
{
namespace perception
{

template<
    typename Point_T,
    typename Ray_T,
    typename SDir_T,
    typename PointTime_T>
class ScanPreprocessor
{
    static_assert(
        pcl::traits::has_xyz<Point_T>::value &&
        pcl::traits::has_normal<Ray_T>::value &&
        util::traits::has_spherical<SDir_T>::value &&
        util::traits::has_integer_time<PointTime_T>::value);

public:
    using PointT = Point_T;
    using SDirT = SDir_T;
    using PointTimeT = PointTime_T;
    using RayT = Ray_T;

    using PointCloudT = pcl::PointCloud<PointT>;
    using SDirCloudT = pcl::PointCloud<SDir_T>;
    using TimeCloudT = pcl::PointCloud<PointTimeT>;
    using RayBuff = std::vector<RayT>;

    using HeaderMsg = std_msgs::msg::Header;
    using PointFieldMsg = sensor_msgs::msg::PointField;
    using PointCloudMsg = sensor_msgs::msg::PointCloud2;

    using Box3f = Eigen::AlignedBox3f;
    using Mat4f = Eigen::Matrix4f;
    using Iso3f = Eigen::Isometry3f;
    using Vec3f = Eigen::Vector3f;

public:
    enum
    {
        PREPROC_EXCLUDE_ZONES = 0b001,
        PREPROC_PERFORM_DESKEW = 0b010,
        PREPROC_EXPORT_NULL_RAYS = 0b100
    };

    // times through a sweep at which the motion is worked out when deskewing
    static constexpr size_t NUM_DESKEW_STEPS = 50;
    // point times further apart than this aren't one sweep's
    static constexpr double MAX_SWEEP_DURATION_S = 0.25;

public:
    /* Leaves out what the lidar sees of dust in the air: returns that are close
     * and brighter than the ground ever is. Reflectors stay. */
    struct DustFilter
    {
        bool enabled{false};
        float max_range{0.f};      // from the lidar
        float min_intensity{0.f};  // as in the scan's intensity field
    };

public:
    ScanPreprocessor() = default;
    ~ScanPreprocessor() = default;

public:
    void addExclusionZone(std::string_view frame_id, const Box3f& bounds);
    /* Takes effect with the next scan. */
    void setDustFilter(const DustFilter& filter);
    template<
        int Config_Value =
            (PREPROC_EXCLUDE_ZONES | PREPROC_PERFORM_DESKEW |
             PREPROC_EXPORT_NULL_RAYS),
        typename ImuFloatT = double>
    int process(
        const PointCloudMsg& scan,
        const std::string& target_frame_id,
        const tf2_ros::Buffer& tf_buffer,
        const ImuIntegrator<ImuFloatT>& imu_samples,
        const Vec3f& velocity = Vec3f::Zero());

public:
    const PointCloudT& getInputPoints() const;
    const PointCloudT& getOutputPoints() const;
    /* What the dust filter left out of the last scan, in the lidar's frame. */
    const PointCloudT& getDustPoints() const;
    /* Whether the dust filter works on a scan: it needs a field `intensity`. */
    static inline bool canSeeDust(const PointCloudMsg& scan)
    {
        return findFloatField(scan, "intensity").has_value();
    }
    const RayBuff& getNullRays() const;
    const pcl::Indices& getNullIndices() const;
    const pcl::Indices& getExclIndices() const;
    const pcl::Indices& getRemovalIndices() const;

    void swapInputPoints(PointCloudT& buff);
    void swapOutputPoints(PointCloudT& buff);
    void swapNullRays(RayBuff& buff);
    void swapNullIndices(pcl::Indices& buff);
    void swapExclIndices(pcl::Indices& buff);
    void swapRemovalIndices(pcl::Indices& buff);

    inline const Iso3f& getTargetTf() const { return this->target_tf; }

protected:
    template<int Config_Value>
    int computeTfZones(
        const HeaderMsg& scan_header,
        const std::string& target_frame_id,
        const tf2_ros::Buffer& tf_buffer);
    template<int Config_Value>
    int filterPoints(const PointCloudMsg& scan);
    void computeNullRays(const PointCloudMsg& scan);
    template<int Config_Value, typename ImuFloatT>
    int deskewPoints(
        const PointCloudMsg& scan,
        const ImuIntegrator<ImuFloatT>& imu_samples,
        const Vec3f& velocity);
    template<typename ImuFloatT>
    void computeSweepMotion(
        const ImuIntegrator<ImuFloatT>& imu_samples,
        double start_s,
        double duration_s,
        const Vec3f& velocity);

protected:
    /* Reads one float of each point in a scan. */
    struct FloatField
    {
        const PointCloudMsg& scan;
        size_t offset;

        inline float at(size_t i) const
        {
            const size_t start = (i / this->scan.width) * this->scan.row_step +
                                 (i % this->scan.width) * this->scan.point_step;
            float value;
            std::memcpy(
                &value,
                this->scan.data.data() + start + this->offset,
                sizeof(value));
            return value;
        }
    };

    static std::optional<FloatField> findFloatField(
        const PointCloudMsg& scan,
        std::string_view name);

    inline void clearAll()
    {
        this->point_buff.clear();
        this->dust_buff.clear();
        this->tf_point_buff.clear();
        this->null_ray_buff.clear();
        this->null_indices.clear();
        this->excl_indices.clear();
        this->remove_indices.clear();
    }

protected:
    template<typename T>
    using UoStrMultiMap = std::unordered_multimap<
        std::string,
        T,
        util::TransparentStringHash,
        util::TransparentStringEq>;

    using TfZoneList = std::pair<Iso3f, std::vector<Box3f>>;

protected:
    UoStrMultiMap<Box3f> excl_zones;
    DustFilter dust_filter;

    std::vector<TfZoneList> computed_tf_zones;
    Iso3f target_tf{Iso3f::Identity()};

    // input points (FULL RANGE)
    PointCloudT point_buff;
    // transformed and deskewed points (DENSE RANGE --> ~remove_indices)
    PointCloudT tf_point_buff;
    // what the dust filter left out
    PointCloudT dust_buff;
    // internal buffer of azimuth/elevation (FULL RANGE)
    SDirCloudT sdir_buff;
    // internal buffer of timestamp (FULL RANGE)
    TimeCloudT times_buff;
    // ray directions (DENSE RANGE --> null_indices)
    RayBuff null_ray_buff;

    // the target frame's motion since the scan's stamp
    std::array<Iso3f, NUM_DESKEW_STEPS + 1> sweep_motion;

    pcl::Indices null_indices;    // FULL RANGE
    pcl::Indices excl_indices;    // FULL RANGE
    pcl::Indices remove_indices;  // FULL RANGE

    std::mutex mtx;
    //
};





template<typename P, typename S, typename R, typename T>
void ScanPreprocessor<P, S, R, T>::addExclusionZone(
    std::string_view frame_id,
    const Box3f& bounds)
{
    std::lock_guard lock{this->mtx};
    this->excl_zones.emplace(frame_id, bounds);
}

template<typename P, typename S, typename R, typename T>
void ScanPreprocessor<P, S, R, T>::setDustFilter(const DustFilter& filter)
{
    std::lock_guard lock{this->mtx};
    this->dust_filter = filter;
}

template<typename P, typename S, typename R, typename T>
template<int Config_Value, typename ImuFloatT>
int ScanPreprocessor<P, S, R, T>::process(
    const PointCloudMsg& scan,
    const std::string& target_frame_id,
    const tf2_ros::Buffer& tf_buffer,
    const ImuIntegrator<ImuFloatT>& imu_samples,
    const Vec3f& velocity)
{
    std::lock_guard lock{this->mtx};

    if (this->computeTfZones<Config_Value>(
            scan.header,
            target_frame_id,
            tf_buffer))
    {
        this->clearAll();
        this->target_tf.setIdentity();
        return -1;
    }
    if (this->filterPoints<Config_Value>(scan))
    {
        this->clearAll();
        return -2;
    }

    if constexpr (Config_Value & PREPROC_EXPORT_NULL_RAYS)
    {
        this->computeNullRays(scan);
    }
    if constexpr (Config_Value & PREPROC_PERFORM_DESKEW)
    {
        if (this->deskewPoints<Config_Value, ImuFloatT>(
                scan,
                imu_samples,
                velocity))
        {
            return -3;
        }
    }

    return 0;
}

template<typename P, typename S, typename R, typename T>
template<int Config_Value>
int ScanPreprocessor<P, S, R, T>::computeTfZones(
    const HeaderMsg& scan_header,
    const std::string& target_frame_id,
    const tf2_ros::Buffer& tf_buffer)
{
    using namespace util::geom::cvt::ops;

    auto tf2_tp_stamp = util::toTf2TimePoint(scan_header.stamp);

    auto target_itr_range = this->excl_zones.equal_range(target_frame_id);
    int64_t target_tf_idx = -1;

    this->computed_tf_zones.clear();
    if constexpr (Config_Value & PREPROC_EXCLUDE_ZONES)
    {
        for (auto it = this->excl_zones.begin(); it != this->excl_zones.end();)
        {
            auto range = this->excl_zones.equal_range(it->first);

            try
            {
                auto& zone = this->computed_tf_zones.emplace_back(TfZoneList{});
                tf_buffer
                        .lookupTransform(
                            it->first,
                            scan_header.frame_id,
                            tf2_tp_stamp)
                        .transform >>
                    zone.first;

                auto& box_refs = zone.second;
                box_refs.reserve(std::distance(range.first, range.second));
                for (auto val_it = range.first; val_it != range.second;
                     val_it++)
                {
                    box_refs.push_back(val_it->second);
                }

                if (range.first == target_itr_range.first)
                {
                    target_tf_idx = this->computed_tf_zones.size() - 1;
                }
            }
            catch (...)
            {
                this->computed_tf_zones.pop_back();
            }

            it = range.second;
        }
    }

    if (target_tf_idx < 0)
    {
        try
        {
            auto& zone = this->computed_tf_zones.emplace_back(TfZoneList{});
            tf_buffer
                    .lookupTransform(
                        target_frame_id,
                        scan_header.frame_id,
                        tf2_tp_stamp)
                    .transform >>
                zone.first;
            target_tf_idx = this->computed_tf_zones.size() - 1;
        }
        catch (...)
        {
            return -1;
        }
    }
    else if (
        static_cast<size_t>(target_tf_idx) !=
        this->computed_tf_zones.size() - 1)
    {
        std::swap(
            this->computed_tf_zones[target_tf_idx],
            this->computed_tf_zones.back());
    }
    this->target_tf = this->computed_tf_zones.back().first;

    return 0;
}

template<typename P, typename S, typename R, typename T>
std::optional<typename ScanPreprocessor<P, S, R, T>::FloatField>
    ScanPreprocessor<P, S, R, T>::findFloatField(
        const PointCloudMsg& scan,
        std::string_view name)
{
    for (const PointFieldMsg& field : scan.fields)
    {
        if (field.name == name && field.datatype == PointFieldMsg::FLOAT32)
        {
            return FloatField{scan, field.offset};
        }
    }
    return std::nullopt;
}

template<typename P, typename S, typename R, typename T>
template<int Config_Value>
int ScanPreprocessor<P, S, R, T>::filterPoints(const PointCloudMsg& scan)
{
    // convert, resize tf output
    this->point_buff.clear();
    this->tf_point_buff.clear();
    this->dust_buff.clear();
    pcl::fromROSMsg(scan, this->point_buff);

    if (this->point_buff.empty())
    {
        return -1;
    }
    this->tf_point_buff.points.resize(this->point_buff.size());

    this->null_indices.clear();
    this->excl_indices.clear();
    this->remove_indices.clear();

    const auto intensity = findFloatField(scan, "intensity");
    const auto reflective = findFloatField(scan, "reflective");
    const bool remove_dust = this->dust_filter.enabled && intensity;
    const float max_dust_range_squared =
        this->dust_filter.max_range * this->dust_filter.max_range;

    // loop through all points
    for (size_t i = 0; i < this->point_buff.size(); i++)
    {
        // access input and output
        const auto& in_pt = this->point_buff.points[i];
        auto out_pt_v3m = this->tf_point_buff.points[i].getVector3fMap();

        // check validity
        if (in_pt.getArray3fMap().isNaN().any() ||
            in_pt.getArray3fMap().isInf().any() ||
            in_pt.getVector3fMap().isZero())
        {
            // zero output and add indices if null
            out_pt_v3m.setZero();
            this->null_indices.push_back(i);
            this->remove_indices.push_back(i);
            continue;
        }

        // bool out_was_nan = false;
        bool is_excluded = false;
        // loop through each zone tf
        for (const auto& zones_tf : this->computed_tf_zones)
        {
            // out_was_nan = false;
            // transform point to output
            out_pt_v3m = zones_tf.first * in_pt.getVector3fMap();
            // if (out_pt_v3m.array().isNaN().any())
            // {
            //     // for some reason some points pass the input NaN test
            //     // but blow up when being transformed???
            //     out_was_nan = true;
            //     continue;
            // }

            // check all bounding zones in this frame
            for (const auto& zone : zones_tf.second)
            {
                // if in exclusion zone, add to indices and zero
                if (zone.contains(out_pt_v3m))
                {
                    out_pt_v3m.setZero();
                    this->excl_indices.push_back(i);
                    this->remove_indices.push_back(i);
                    is_excluded = true;
                    break;
                }
            }
            // don't test other transforms
            if (is_excluded)
            {
                break;
            }
        }

        if (remove_dust && !is_excluded &&
            in_pt.getVector3fMap().squaredNorm() < max_dust_range_squared &&
            intensity->at(i) > this->dust_filter.min_intensity &&
            !(reflective && reflective->at(i) > 0.f))
        {
            out_pt_v3m.setZero();
            this->dust_buff.push_back(in_pt);
            this->remove_indices.push_back(i);
        }

        // if (out_was_nan)
        // {
        //     std::cout << "[PREPROC]: NaN value detected after transform" << std::endl;

        //     out_pt_v3m.setZero();
        //     this->null_indices.push_back(i);
        //     this->remove_indices.push_back(i);
        // }
    }

    if constexpr (!(Config_Value & PREPROC_PERFORM_DESKEW))
    {
        // condense output points now since no deskew operation
        util::removeSelection(this->tf_point_buff, this->remove_indices);
    }

    return 0;
}

template<typename P, typename S, typename R, typename T>
void ScanPreprocessor<P, S, R, T>::computeNullRays(const PointCloudMsg& scan)
{
    if (!this->null_indices.empty())
    {
        this->sdir_buff.clear();
        pcl::fromROSMsg(scan, this->sdir_buff);

        this->null_ray_buff.clear();
        this->null_ray_buff.reserve(this->null_indices.size());

        for (auto i : this->null_indices)
        {
            const auto& sdir = this->sdir_buff.points[i];

            const float sin_phi = std::sin(sdir.phi());
            this->null_ray_buff.emplace_back(
                std::cos(sdir.theta()) * sin_phi,
                std::sin(sdir.theta()) * sin_phi,
                std::cos(sdir.phi()));
        }
    }
}

/* Moves every point to where it would have been seen from at the scan's stamp,
 * the time of its first point: by the turn the IMU measured since, and
 * straight on at the given velocity. A sweep takes 50 ms, in which the robot
 * turns up to 4 degrees and drives 4 cm. Without this the whole sweep is
 * matched as if seen at once, so the pose found is the one mid-sweep. */
template<typename P, typename S, typename R, typename T>
template<int Config_Value, typename ImuFloatT>
int ScanPreprocessor<P, S, R, T>::deskewPoints(
    const PointCloudMsg& scan,
    const ImuIntegrator<ImuFloatT>& imu_samples,
    const Vec3f& velocity)
{
    this->times_buff.clear();
    pcl::fromROSMsg(scan, this->times_buff);

    if (this->times_buff.size() != this->point_buff.size())
    {
        return -1;
    }

    const auto [first, last] = std::minmax_element(
        this->times_buff.begin(),
        this->times_buff.end(),
        [](const PointTimeT& a, const PointTimeT& b)
        { return a.integer_time() < b.integer_time(); });
    const auto first_time = first->integer_time();
    const double duration_s =
        static_cast<double>(last->integer_time() - first_time) /
        PointTimeT::time_base();
    if (duration_s > 0. && duration_s < MAX_SWEEP_DURATION_S)
    {
        this->computeSweepMotion(
            imu_samples,
            util::toFloatSeconds(scan.header.stamp),
            duration_s,
            velocity);

        const double steps_per_tick =
            static_cast<double>(NUM_DESKEW_STEPS) /
            static_cast<double>(last->integer_time() - first_time);
        const auto motion_at = [&](size_t i) -> const Iso3f&
        {
            const double step =
                static_cast<double>(
                    this->times_buff[i].integer_time() - first_time) *
                steps_per_tick;
            return this->sweep_motion[static_cast<size_t>(step + 0.5)];
        };

        // removed points are all zero, and dropped below
        for (size_t i = 0; i < this->tf_point_buff.size(); i++)
        {
            auto point = this->tf_point_buff.points[i].getVector3fMap();
            point = motion_at(i) * point;
        }
        if constexpr (Config_Value & PREPROC_EXPORT_NULL_RAYS)
        {
            // these are still in the lidar's frame
            const Eigen::Matrix3f to_target = this->target_tf.linear();
            for (size_t i = 0; i < this->null_ray_buff.size(); i++)
            {
                auto ray = this->null_ray_buff[i].getNormalVector3fMap();
                ray = to_target.transpose() *
                      (motion_at(this->null_indices[i]).linear() *
                       (to_target * ray));
            }
        }
    }

    util::removeSelection(this->tf_point_buff, this->remove_indices);
    return 0;
}

/* The target frame's pose at NUM_DESKEW_STEPS + 1 times through the sweep,
 * relative to its pose at the start. */
template<typename P, typename S, typename R, typename T>
template<typename ImuFloatT>
void ScanPreprocessor<P, S, R, T>::computeSweepMotion(
    const ImuIntegrator<ImuFloatT>& imu_samples,
    double start_s,
    double duration_s,
    const Vec3f& velocity)
{
    for (size_t i = 0; i <= NUM_DESKEW_STEPS; i++)
    {
        const double since_start_s = duration_s * i / NUM_DESKEW_STEPS;
        Iso3f& motion = this->sweep_motion[i];
        motion.setIdentity();
        if (i > 0 && imu_samples.hasSamples())
        {
            motion.linear() =
                imu_samples.getDelta(start_s, start_s + since_start_s)
                    .template cast<float>()
                    .toRotationMatrix();
        }
        motion.translation() = velocity * static_cast<float>(since_start_s);
    }
}


template<typename P, typename S, typename R, typename T>
const typename ScanPreprocessor<P, S, R, T>::PointCloudT&
    ScanPreprocessor<P, S, R, T>::getInputPoints() const
{
    return this->point_buff;
}
template<typename P, typename S, typename R, typename T>
const typename ScanPreprocessor<P, S, R, T>::PointCloudT&
    ScanPreprocessor<P, S, R, T>::getOutputPoints() const
{
    return this->tf_point_buff;
}
template<typename P, typename S, typename R, typename T>
const typename ScanPreprocessor<P, S, R, T>::PointCloudT&
    ScanPreprocessor<P, S, R, T>::getDustPoints() const
{
    return this->dust_buff;
}
template<typename P, typename S, typename R, typename T>
const typename ScanPreprocessor<P, S, R, T>::RayBuff&
    ScanPreprocessor<P, S, R, T>::getNullRays() const
{
    return this->null_ray_buff;
}
template<typename P, typename S, typename R, typename T>
const pcl::Indices& ScanPreprocessor<P, S, R, T>::getNullIndices() const
{
    return this->null_indices;
}
template<typename P, typename S, typename R, typename T>
const pcl::Indices& ScanPreprocessor<P, S, R, T>::getExclIndices() const
{
    return this->excl_indices;
}
template<typename P, typename S, typename R, typename T>
const pcl::Indices& ScanPreprocessor<P, S, R, T>::getRemovalIndices() const
{
    return this->remove_indices;
}

template<typename P, typename S, typename R, typename T>
void ScanPreprocessor<P, S, R, T>::swapInputPoints(PointCloudT& buff)
{
    std::lock_guard lock{this->mtx};
    this->point_buff.swap(buff);
    this->point_buff.clear();
}
template<typename P, typename S, typename R, typename T>
void ScanPreprocessor<P, S, R, T>::swapOutputPoints(PointCloudT& buff)
{
    std::lock_guard lock{this->mtx};
    this->tf_point_buff.swap(buff);
    this->tf_point_buff.clear();
}
template<typename P, typename S, typename R, typename T>
void ScanPreprocessor<P, S, R, T>::swapNullRays(RayBuff& buff)
{
    std::lock_guard lock{this->mtx};
    this->null_ray_buff.swap(buff);
    this->null_ray_buff.clear();
}
template<typename P, typename S, typename R, typename T>
void ScanPreprocessor<P, S, R, T>::swapNullIndices(pcl::Indices& buff)
{
    std::lock_guard lock{this->mtx};
    this->null_indices.swap(buff);
    this->null_indices.clear();
}
template<typename P, typename S, typename R, typename T>
void ScanPreprocessor<P, S, R, T>::swapExclIndices(pcl::Indices& buff)
{
    std::lock_guard lock{this->mtx};
    this->excl_indices.swap(buff);
    this->excl_indices.clear();
}
template<typename P, typename S, typename R, typename T>
void ScanPreprocessor<P, S, R, T>::swapRemovalIndices(pcl::Indices& buff)
{
    std::lock_guard lock{this->mtx};
    this->remove_indices.swap(buff);
    this->remove_indices.clear();
}


};  // namespace perception
};  // namespace csm
