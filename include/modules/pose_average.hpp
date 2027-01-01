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

#include <algorithm>
#include <cstddef>
#include <deque>
#include <limits>
#include <optional>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>


namespace csm
{
namespace perception
{

/** Combines repeated measurements of one fixed pose. The result is the mean of
 *  those that agree with the middle one, and only exists once enough of them
 *  do.
 *
 *  A Kalman filter for a pose that doesn't change gives the same mean, as long
 *  as all measurements are equally good. This one also leaves out wrong
 *  measurements whenever they come, even the first, and needs no model of the
 *  noise. */
class PoseAverage
{
public:
    using Iso3 = Eigen::Isometry3d;

public:
    /* @param min_samples how many measurements have to agree
     * @param max_samples how many are kept, the newest ones. Fewer follow a
     *      pose that drifts more closely, more are less noisy. The time that
     *      result() takes grows with the square of this.
     * @param max_linear_dev how far from the middle position a measurement may
     *      be to agree (meters)
     * @param max_angular_dev how far it may be turned from the middle rotation
     *      to agree (radians) */
    inline void applyParams(
        size_t min_samples,
        size_t max_samples,
        double max_linear_dev,
        double max_angular_dev)
    {
        this->min_samples = std::max<size_t>(min_samples, 1);
        this->max_samples = std::max(max_samples, this->min_samples);
        this->max_linear_dev = max_linear_dev;
        this->max_angular_dev = max_angular_dev;
    }

    inline void reset() { this->samples.clear(); }
    inline size_t size() const { return this->samples.size(); }

    /* Add a measurement. Only the newest max_samples are kept. */
    inline void add(const Iso3& pose)
    {
        this->samples.push_back(
            {pose.translation(), Eigen::Quaterniond{pose.linear()}});
        if (this->samples.size() > this->max_samples)
        {
            this->samples.pop_front();
        }
    }

    /* The mean pose, if at least min_samples measurements and most of all that
     * are kept agree. */
    std::optional<Iso3> result() const;

protected:
    struct Sample
    {
        Eigen::Vector3d position;
        Eigen::Quaterniond rotation;
    };

    Eigen::Vector3d middlePosition() const;
    Eigen::Quaterniond middleRotation() const;

protected:
    std::deque<Sample> samples;

    size_t min_samples{10};
    size_t max_samples{100};
    double max_linear_dev{0.05};
    double max_angular_dev{0.05};
};



// --- Implementation ----------------------------------------------------------

inline std::optional<PoseAverage::Iso3> PoseAverage::result() const
{
    if (this->samples.size() < this->min_samples)
    {
        return std::nullopt;
    }

    const Eigen::Vector3d middle_position = this->middlePosition();
    const Eigen::Quaterniond middle_rotation = this->middleRotation();

    size_t num_agreeing = 0;
    Eigen::Vector3d position_sum = Eigen::Vector3d::Zero();
    Eigen::Vector4d rotation_sum = Eigen::Vector4d::Zero();
    for (const Sample& s : this->samples)
    {
        if ((s.position - middle_position).norm() > this->max_linear_dev ||
            s.rotation.angularDistance(middle_rotation) > this->max_angular_dev)
        {
            continue;
        }

        // q and -q are the same rotation: bring all to the same side
        const double side = s.rotation.dot(middle_rotation) < 0. ? -1. : 1.;
        position_sum += s.position;
        rotation_sum += side * s.rotation.coeffs();
        num_agreeing++;
    }

    if (num_agreeing < this->min_samples ||
        num_agreeing * 2 <= this->samples.size())
    {
        return std::nullopt;
    }

    Iso3 mean = Iso3::Identity();
    mean.translation() = position_sum / static_cast<double>(num_agreeing);
    mean.linear() =
        Eigen::Quaterniond{rotation_sum.normalized()}.toRotationMatrix();
    return mean;
}

inline Eigen::Vector3d PoseAverage::middlePosition() const
{
    Eigen::Vector3d middle;
    std::vector<double> values(this->samples.size());
    for (Eigen::Index axis = 0; axis < 3; axis++)
    {
        std::transform(
            this->samples.begin(),
            this->samples.end(),
            values.begin(),
            [axis](const Sample& s) { return s.position[axis]; });
        const auto half = values.begin() + values.size() / 2;
        std::nth_element(values.begin(), half, values.end());
        middle[axis] = *half;
    }
    return middle;
}

inline Eigen::Quaterniond PoseAverage::middleRotation() const
{
    // the measured rotation that is closest to all others
    const Sample* middle = nullptr;
    double min_sum = std::numeric_limits<double>::infinity();
    for (const Sample& a : this->samples)
    {
        double sum = 0.;
        for (const Sample& b : this->samples)
        {
            sum += a.rotation.angularDistance(b.rotation);
        }
        if (sum < min_sum)
        {
            min_sum = sum;
            middle = &a;
        }
    }
    return middle->rotation;
}

};  // namespace perception
};  // namespace csm
