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
    has_target_velocity_ = false;
    previous_los_ = Eigen::Vector3d::UnitX();
    previous_target_ned_.setZero();
    filtered_target_velocity_ned_.setZero();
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

    const Eigen::Vector3d self_vel = self_velocity_ned.allFinite()
                                     ? self_velocity_ned
                                     : Eigen::Vector3d::Zero();

    if (!initialized_ || dt <= 0.0 || dt > 0.5)
    {
        desired_direction_ = LimitElevation(current_los, config_.max_elevation);
        filtered_los_rate_.setZero();
        filtered_target_velocity_ned_.setZero();
        has_target_velocity_ = false;
        initialized_ = true;
    }
    else
    {
        Eigen::Vector3d inst_target_vel = (target_ned - previous_target_ned_) / dt;
        const double tv_norm = inst_target_vel.norm();
        if (tv_norm > 30.0)
        {
            inst_target_vel *= 30.0 / tv_norm;
        }
        if (!has_target_velocity_)
        {
            filtered_target_velocity_ned_ = inst_target_vel;
            has_target_velocity_ = true;
        }
        else
        {
            filtered_target_velocity_ned_ = 0.4 * inst_target_vel + 0.6 * filtered_target_velocity_ned_;
        }

        Eigen::Vector3d measured_rate = LosAngularRate(previous_los_, current_los, dt);
        const double measured_norm = measured_rate.norm();
        if (measured_norm > config_.max_los_rate)
        {
            measured_rate *= config_.max_los_rate / measured_norm;
        }
        const double alpha = std::clamp(config_.filter_alpha, 0.0, 1.0);
        filtered_los_rate_ = alpha * measured_rate + (1.0 - alpha) * filtered_los_rate_;

        // 基于估计剩余飞行时间 t_go 计算碰撞前置方向，结合比例导引旋转方向
        const Eigen::Vector3d rel_vel = filtered_target_velocity_ned_ - self_vel;
        const double closing = std::max(10.0, -rel_vel.dot(current_los));
        const double t_go = range / closing;
        const Eigen::Vector3d lead_vec = relative + filtered_target_velocity_ned_ * t_go;
        if (lead_vec.norm() > 1e-6)
        {
            desired_direction_ = LimitElevation(lead_vec.normalized(), config_.max_elevation);
        }
        else
        {
            desired_direction_ = LimitElevation(
                                     RotateDirection(desired_direction_,
                                             config_.navigation_constant * filtered_los_rate_,
                                             dt, config_.max_direction_rate),
                                     config_.max_elevation);
        }
    }
    previous_los_ = current_los;
    previous_target_ned_ = target_ned;
    output.los_rate_rad_s = filtered_los_rate_.norm();

    // 导弹式末段全速直撞：小偏轴死区内全速突击，不设近距减速
    const double alignment_error = std::acos(std::clamp(
                                       desired_direction_.dot(current_los), -1.0, 1.0));
    const double effective_error = std::max(0.0, alignment_error - 0.25);
    const double alignment = 1.0 - std::clamp(
                                 effective_error / std::max(0.1, config_.slowdown_angle), 0.0, 1.0);
    const double speed_limit = config_.min_speed +
                               (config_.max_speed - config_.min_speed) * alignment;
    const double current_speed = self_vel.norm();
    const double speed = std::clamp(current_speed + config_.speed_gain,
                                    config_.min_speed, speed_limit);
    output.velocity_ned = desired_direction_ * speed;

    // 零控脱靶量 (ZEM) 法向制导加速度前馈 + 轴向加速，精准消除高速下垂与横偏
    const Eigen::Vector3d rel_vel = filtered_target_velocity_ned_ - self_vel;
    const double closing_speed = std::max(8.0, -rel_vel.dot(current_los));
    const double t_go = range / closing_speed;
    const Eigen::Vector3d zem = relative + rel_vel * t_go;
    const Eigen::Vector3d zem_perp = zem - zem.dot(current_los) * current_los;
    Eigen::Vector3d a_zem = (config_.navigation_constant / std::max(t_go * t_go, 0.06)) * zem_perp;
    const double max_normal = 0.8 * config_.max_accel;
    if (a_zem.norm() > max_normal && a_zem.norm() > 1e-9)
    {
        a_zem *= max_normal / a_zem.norm();
    }
    const Eigen::Vector3d v_error = output.velocity_ned - self_vel;
    const double axial_acc = std::clamp(config_.velocity_track_gain * v_error.dot(current_los),
                                        0.0, config_.max_accel);
    Eigen::Vector3d accel = a_zem + axial_acc * current_los;
    if (accel.norm() > config_.max_accel && accel.norm() > 1e-9)
    {
        accel *= config_.max_accel / accel.norm();
    }
    output.acceleration_ned = accel;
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
