#include "fpv_png_guidance/png_guidance.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>

namespace fpv_png_guidance
{

PngGuidance::PngGuidance(const PngConfig &config) : config_(config)
{
    config_.max_speed = std::max(config_.min_speed, config_.max_speed);
}

void PngGuidance::Reset()
{
    initialized_ = false;
    previous_los_ = Eigen::Vector3d::UnitX();
    desired_direction_ = Eigen::Vector3d::UnitX();
    filtered_los_rate_.setZero();
}

PngOutput PngGuidance::Update(const Eigen::Vector3d &self_ned,
                              const Eigen::Vector3d &target_ned,
                              const Eigen::Vector3d &self_velocity_ned, double dt)
{
    PngOutput output;
    const Eigen::Vector3d relative = target_ned - self_ned;
    const double range = relative.norm();
    if (!relative.allFinite() || !std::isfinite(range) || range < 1e-6)
    {
        Reset();
        return output;
    }

    output.valid = true;
    output.range_m = range;
    const Eigen::Vector3d current_los = relative / range;
    output.los_ned = current_los;

    if (!initialized_ || dt <= 0.0 || dt > 0.5)
    {
        desired_direction_ = LimitElevation(current_los, config_.max_elevation);
        filtered_los_rate_.setZero();
        initialized_ = true;
    }
    else
    {
        Eigen::Vector3d measured_rate = LosAngularRate(previous_los_, current_los, dt);
        const double measured_norm = measured_rate.norm();
        if (measured_norm > config_.max_los_rate)
        {
            measured_rate *= config_.max_los_rate / measured_norm;
        }
        const double alpha = std::clamp(config_.filter_alpha, 0.0, 1.0);
        filtered_los_rate_ = alpha * measured_rate + (1.0 - alpha) * filtered_los_rate_;
        desired_direction_ = RotateDirection(current_los,
                                             config_.navigation_constant * filtered_los_rate_,
                                             dt, config_.max_direction_rate);
        desired_direction_ = LimitElevation(desired_direction_, config_.max_elevation);
    }
    previous_los_ = current_los;
    output.los_rate_rad_s = filtered_los_rate_.norm();

    const double alignment_error = std::acos(std::clamp(
        desired_direction_.dot(current_los), -1.0, 1.0));
    const double alignment = 1.0 - std::clamp(
        alignment_error / std::max(0.1, config_.slowdown_angle), 0.0, 1.0);
    const double alignment_limit = config_.min_speed +
                                   (config_.max_speed - config_.min_speed) * alignment;
    const double range_limit = std::max(config_.terminal_speed,
                                        config_.range_speed_gain * range);
    const double speed_limit = std::min(alignment_limit, range_limit);
    const double current_speed = self_velocity_ned.allFinite() ? self_velocity_ned.norm() : 0.0;
    const double speed = std::clamp(current_speed + config_.speed_gain,
                                    std::min(config_.min_speed, speed_limit), speed_limit);
    output.velocity_ned = desired_direction_ * speed;
    return output;
}

Eigen::Vector3d PngGuidance::LosAngularRate(const Eigen::Vector3d &previous_los,
                                            const Eigen::Vector3d &current_los, double dt)
{
    if (dt <= 0.0 || previous_los.norm() < 1e-9 || current_los.norm() < 1e-9)
    {
        return Eigen::Vector3d::Zero();
    }
    const Eigen::Vector3d previous = previous_los.normalized();
    const Eigen::Vector3d current = current_los.normalized();
    const Eigen::Vector3d cross = previous.cross(current);
    const double sin_angle = cross.norm();
    if (sin_angle < 1e-9)
    {
        return Eigen::Vector3d::Zero();
    }
    const double cos_angle = std::clamp(previous.dot(current), -1.0, 1.0);
    const double angle = std::atan2(sin_angle, cos_angle);
    return cross / sin_angle * (angle / dt);
}

Eigen::Vector3d PngGuidance::RotateDirection(const Eigen::Vector3d &direction,
                                             const Eigen::Vector3d &rate, double dt,
                                             double max_rate)
{
    if (direction.norm() < 1e-9)
    {
        return Eigen::Vector3d::UnitX();
    }
    const Eigen::Vector3d unit = direction.normalized();
    const double rate_norm = rate.norm();
    if (dt <= 0.0 || rate_norm < 1e-9 || max_rate <= 0.0)
    {
        return unit;
    }
    const double limited_rate = std::min(rate_norm, max_rate);
    const Eigen::Vector3d axis = rate / rate_norm;
    return (Eigen::AngleAxisd(limited_rate * dt, axis) * unit).normalized();
}

Eigen::Vector3d PngGuidance::LimitElevation(const Eigen::Vector3d &direction,
                                            double max_elevation)
{
    if (direction.norm() < 1e-9)
    {
        return Eigen::Vector3d::UnitX();
    }
    Eigen::Vector3d limited = direction.normalized();
    const double down = std::clamp(limited.z(), -std::sin(max_elevation),
                                   std::sin(max_elevation));
    const double horizontal = std::hypot(limited.x(), limited.y());
    const double target_horizontal = std::sqrt(std::max(0.0, 1.0 - down * down));
    if (horizontal < 1e-9)
    {
        return {target_horizontal, 0.0, down};
    }
    limited.x() *= target_horizontal / horizontal;
    limited.y() *= target_horizontal / horizontal;
    limited.z() = down;
    return limited;
}

}  // namespace fpv_png_guidance
