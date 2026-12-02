#pragma once

#include <Eigen/Core>

namespace fpv_png_guidance
{

struct PngConfig
{
    double navigation_constant{4.0};
    double filter_alpha{0.35};
    double max_los_rate{4.0};
    double max_direction_rate{3.0};
    double min_speed{6.0};
    double max_speed{12.0};
    double speed_gain{2.0};
    double slowdown_angle{0.8};
    double range_speed_gain{1.8};
    double terminal_speed{1.0};
    double max_elevation{0.7853981633974483};
};

struct PngOutput
{
    bool valid{false};
    Eigen::Vector3d velocity_ned{Eigen::Vector3d::Zero()};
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
    Eigen::Vector3d previous_los_{Eigen::Vector3d::UnitX()};
    Eigen::Vector3d desired_direction_{Eigen::Vector3d::UnitX()};
    Eigen::Vector3d filtered_los_rate_{Eigen::Vector3d::Zero()};
};

}  // namespace fpv_png_guidance
