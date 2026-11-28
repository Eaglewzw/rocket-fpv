#include "flight_dynamics.h"

#include <gz/msgs/odometry.pb.h>
#include <gz/sim/Model.hh>
#include <gz/msgs/Utility.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/components/Inertial.hh>
#include <algorithm>
#include <cmath>

namespace rocket_fpv
{
using namespace gz;
using namespace std::chrono_literals;
using math::Vector3d;
namespace
{
const Vector3d pressure_center(0, 0, 0.174);
constexpr double linear_damping = 0.25;
constexpr double angular_damping = 0.0012;

Vector3d pressure_force(const Vector3d &air)
{
    const Vector3d up = Vector3d::UnitZ;
    const double axial = air.Z();
    const Vector3d lateral(air.X(), air.Y(), 0);
    const Vector3d direction = air.Normalized();
    const double cosine = direction.Z();
    const Vector3d drag = -0.5 * 1.225 * (up * (0.35 * 0.00636 * std::abs(axial) * axial)
                          + lateral * (1.05 * 0.0252 * lateral.Length()));
    return drag + 1.225 * 0.0252 * 0.12 * air.SquaredLength() * cosine * (up - direction * cosine);
}
}

void FlightDynamics::Configure(const sim::Entity &entity, const std::shared_ptr<const sdf::Element> &config,
                              sim::EntityComponentManager &ecm, sim::EventManager &)
{
    const sim::Model model(entity);
    const auto link = model.LinkByName(ecm, config->Get<std::string>("body_link", "body").first);
    const auto *inertial = ecm.Component<sim::components::Inertial>(link);
    if (!inertial)
    {
        gzerr << "FlightDynamics requires a body link with inertia." << std::endl;
        return;
    }
    body_ = sim::Link(link);
    com_ = inertial->Data().Pose().Pos();
    body_.EnableVelocityChecks(ecm);
    const std::string topic = "/" + model.Name(ecm) + "/command/";
    motor_pub_ = transport_.Advertise<msgs::Actuators>(topic + "effective_motor_speed");
    transport_.Subscribe(topic + "motor_speed", &FlightDynamics::motor_callback, this);
    odometry_pub_ = transport_.Advertise<msgs::Odometry>("/flight_bench/odometry");
}

void FlightDynamics::PreUpdate(const sim::UpdateInfo &info, sim::EntityComponentManager &ecm)
{
    if (info.paused || !body_.Valid(ecm))
    {
        return;
    }
    const auto pose = body_.WorldPose(ecm);
    const auto velocity = body_.WorldLinearVelocity(ecm, com_);
    const auto angular = body_.WorldAngularVelocity(ecm);
    if (!pose || !velocity || !angular)
    {
        return;
    }
    const auto &rotation = pose->Rot();
    const Vector3d center = pose->Pos() + rotation.RotateVector(com_);
    const Vector3d offset = rotation.RotateVector(pressure_center - com_);
    const Vector3d air = rotation.RotateVectorReverse(*velocity + angular->Cross(offset));
    const Vector3d force = rotation.RotateVector(pressure_force(air));
    body_.AddWorldWrench(ecm, force - linear_damping * *velocity, offset.Cross(force) - angular_damping * *angular);
    if (info.simTime - last_sample_ < 5ms)
    {
        return;
    }
    last_sample_ = info.simTime;
    const Vector3d body_velocity = rotation.RotateVectorReverse(*velocity);
    msgs::Actuators effective;
    {
        std::lock_guard<std::mutex> lock(motor_mutex_);
        effective = motor_command_;
    }
    if (effective.velocity_size() > 0)
    {
        // Gazebo's stock motor model produces thrust proportional to speed squared.
        const double loss = (2.45 / 0.0635) * std::max(0.0, body_velocity.Z());
        for (double &speed : *effective.mutable_velocity())
        {
            speed = std::sqrt(0.90 * std::max(0.0, speed) * std::max(0.0, speed - loss));
        }
        motor_pub_.Publish(effective);
    }
    msgs::Odometry msg;
    msgs::Set(msg.mutable_header()->mutable_stamp(), info.simTime);
    msgs::Set(msg.mutable_pose(), math::Pose3d(center, rotation));
    msgs::Set(msg.mutable_twist()->mutable_linear(), body_velocity);
    msgs::Set(msg.mutable_twist()->mutable_angular(), rotation.RotateVectorReverse(*angular));
    odometry_pub_.Publish(msg);
}

void FlightDynamics::motor_callback(const msgs::Actuators &command)
{
    std::lock_guard<std::mutex> lock(motor_mutex_);
    motor_command_ = command;
}
}
GZ_ADD_PLUGIN(rocket_fpv::FlightDynamics, gz::sim::System,
              rocket_fpv::FlightDynamics::ISystemConfigure,
              rocket_fpv::FlightDynamics::ISystemPreUpdate)
