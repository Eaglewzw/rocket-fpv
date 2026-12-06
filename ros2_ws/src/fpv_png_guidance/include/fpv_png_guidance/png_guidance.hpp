#pragma once

#include <Eigen/Core>

namespace fpv_png_guidance
{

struct PngConfig
{
    double navigation_constant{4.0};
    double filter_alpha{0.35};
    double max_los_rate{5.0};
    double max_direction_rate{6.0};
    double min_speed{12.0};
    double max_speed{32.0};
    double speed_gain{32.0};
    double slowdown_angle{1.1};
    double velocity_track_gain{3.5};
    double max_accel{38.0};
    double max_elevation{0.7853981633974483};
};

struct PngOutput
{
    bool valid{false};
    Eigen::Vector3d velocity_ned{Eigen::Vector3d::Zero()};
    Eigen::Vector3d acceleration_ned{Eigen::Vector3d::Zero()};
    Eigen::Vector3d los_ned{Eigen::Vector3d::UnitX()};
    double range_m{0.0};
    double los_rate_rad_s{0.0};
};

class PngGuidance
{
public:
    explicit PngGuidance(const PngConfig &config = PngConfig{});

    void Reset();
    PngOutput Update(const Eigen::Vector3d &self_ned, const Eigen::Vector3d &target_ned,
                     const Eigen::Vector3d &self_velocity_ned, double dt);

    static Eigen::Vector3d LosAngularRate(const Eigen::Vector3d &previous_los,
                                          const Eigen::Vector3d &current_los, double dt);
    static Eigen::Vector3d RotateDirection(const Eigen::Vector3d &direction,
                                           const Eigen::Vector3d &rate, double dt,
                                           double max_rate);
    static Eigen::Vector3d LimitElevation(const Eigen::Vector3d &direction,
                                          double max_elevation);

private:
    PngConfig config_;
    bool initialized_{false};
    bool has_target_velocity_{false};
    Eigen::Vector3d previous_los_{Eigen::Vector3d::UnitX()};
    Eigen::Vector3d previous_target_ned_{Eigen::Vector3d::Zero()};
    Eigen::Vector3d filtered_target_velocity_ned_{Eigen::Vector3d::Zero()};
    Eigen::Vector3d desired_direction_{Eigen::Vector3d::UnitX()};
    Eigen::Vector3d filtered_los_rate_{Eigen::Vector3d::Zero()};
};

}  // namespace fpv_png_guidance
