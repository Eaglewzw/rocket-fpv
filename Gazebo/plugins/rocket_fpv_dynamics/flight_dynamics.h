#pragma once

#include <mutex>
#include <gz/msgs/actuators.pb.h>
#include <gz/sim/Link.hh>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>

namespace rocket_fpv
{
class FlightDynamics : public gz::sim::System, public gz::sim::ISystemConfigure, public gz::sim::ISystemPreUpdate
{
public:
    void Configure(const gz::sim::Entity &entity, const std::shared_ptr<const sdf::Element> &,
                   gz::sim::EntityComponentManager &ecm, gz::sim::EventManager &) override;
    void PreUpdate(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &ecm) override;

private:
    void motor_callback(const gz::msgs::Actuators &command);
    gz::math::Vector3d com_;
    std::mutex motor_mutex_;
    gz::msgs::Actuators motor_command_;
    gz::sim::Link body_;
    gz::transport::Node::Publisher odometry_pub_;
    gz::transport::Node::Publisher motor_pub_;
    std::chrono::steady_clock::duration last_sample_{};
    gz::transport::Node transport_;
};
}
