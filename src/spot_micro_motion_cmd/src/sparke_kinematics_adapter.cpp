#include "sparke_kinematics_adapter.h"

#include <cmath>
#include <stdexcept>

#include "sparke_base_IK.hpp"
#include "base_transformations.hpp"
#include "leg_transformations.hpp"

namespace smk {
namespace {

constexpr float pi = 3.14159265358979323846f;

// Gait frame: X forward, Y up, Z right.
// SPARKE frame: X forward, Y left, Z up.
Eigen::Matrix4f gaitToSparke()
{
  Eigen::Matrix4f frame;
  frame << 1, 0, 0, 0,
           0, 0, -1, 0,
           0, 1, 0, 0,
           0, 0, 0, 1;
  return frame;
}

}  // namespace

SparkeKinematicsAdapter::SparkeKinematicsAdapter(float x, float y, float z,
                                               const SpotMicroConfig& config)
    : x_(x), y_(y), z_(z)
{
  if (std::abs(config.hip_link_length - LEN_1) > 1e-6 ||
      std::abs(config.upper_leg_link_length - LEN_2) > 1e-6 ||
      std::abs(config.lower_leg_link_length - LEN_3) > 1e-6 ||
      std::abs(config.body_length - 0.202f) > 1e-6 ||
      std::abs(config.body_width - 0.110f) > 1e-6) {
    throw std::invalid_argument("SPARKE kinematics dimensions do not match configuration");
  }

  setLegJointAngles({});
}

Eigen::Matrix4f SparkeKinematicsAdapter::getSparkeBodyHt() const
{
  // Preserve the gait's Rx(phi) * Ry(psi) * Rz(theta) rotation order
  // after the change of axes. Translation is expressed in the world frame.
  return create_base_translation(x_, -z_, y_) *
         create_rotx(phi_) * create_rotz(psi_) * create_roty(theta_);
}

Eigen::Matrix4f SparkeKinematicsAdapter::getBodyHt() const
{
  const auto frame = gaitToSparke();
  return frame.transpose() * getSparkeBodyHt() * frame;
}

void SparkeKinematicsAdapter::setLegJointAngles(const LegsJointAngles& angles)
{
  const auto set_leg = [this](int i, float side, const JointAngles& leg) {
    angles_[i] = pi - side * leg.ang3;
    angles_[i+1] = pi/2 + side * leg.ang2;
    angles_[i+2] = -leg.ang1;
  };
  set_leg(0, 1, angles.right_front);
  set_leg(3, 1, angles.right_back);
  set_leg(6, -1, angles.left_back);
  set_leg(9, -1, angles.left_front);
}

LegsJointAngles SparkeKinematicsAdapter::getLegsJointAngles() const
{
  // Only convert to the original angles at the gait/servo interface.
  const auto leg = [this](int i, float side) -> JointAngles {
    return {-angles_[i+2], side * (angles_[i+1] - pi/2),
            side * (pi - angles_[i])};
  };
  return {leg(3, 1), leg(0, 1), leg(9, -1), leg(6, -1)};
}

void SparkeKinematicsAdapter::setFeetPosGlobalCoordinates(const LegsFootPos& feet)
{
  const auto& fl = feet.left_front;
  const auto& fr = feet.right_front;
  const auto& bl = feet.left_back;
  const auto& br = feet.right_back;
  SparkeBase solver;
  angles_ = solver.get_angles_from_trajectory(
      getSparkeBodyHt(), {{fl.x, fr.x, bl.x, br.x}},
      {{-fl.z, -fr.z, -bl.z, -br.z}},
      {{fl.y, fr.y, bl.y, br.y}});
}

LegsFootPos SparkeKinematicsAdapter::getLegsFootPos() const
{
  const auto body = getSparkeBodyHt();
  const auto foot = [this, &body](int i, int id, int x_dir, int y_dir) -> Point {
    const auto transform = create_base_to_ee_transformation(
        body, angles_[i+2], angles_[i+1], angles_[i], id, x_dir, y_dir);
    // Convert the SPARKE world position back into the gait frame.
    return {transform(0,3), transform(2,3), -transform(1,3)};
  };
  return {foot(3, 4, -1, -1), foot(0, 2, 1, -1),
          foot(9, 1, 1, 1), foot(6, 3, -1, 1)};
}

void SparkeKinematicsAdapter::setBodyAngles(float phi, float theta, float psi)
{
  BodyState state = getBodyState();
  state.euler_angs = {phi, theta, psi};
  setBodyState(state);
}

void SparkeKinematicsAdapter::setBodyPosition(float x, float y, float z)
{
  BodyState state = getBodyState();
  state.xyz_pos = {x, y, z};
  setBodyState(state);
}

void SparkeKinematicsAdapter::setBodyState(const BodyState& state)
{
  // Do not change the current state if any leg cannot reach its target.
  SparkeKinematicsAdapter next = *this;
  next.x_ = state.xyz_pos.x;
  next.y_ = state.xyz_pos.y;
  next.z_ = state.xyz_pos.z;
  next.phi_ = state.euler_angs.phi;
  next.theta_ = state.euler_angs.theta;
  next.psi_ = state.euler_angs.psi;
  next.setFeetPosGlobalCoordinates(state.leg_feet_pos);
  *this = next;
}

BodyState SparkeKinematicsAdapter::getBodyState() const
{
  return {{phi_, theta_, psi_}, {x_, y_, z_}, getLegsFootPos()};
}

AllRobotRelativeTransforms SparkeKinematicsAdapter::getRobotTransforms() const
{
  const auto leg = [this](int i, int x_dir, int y_dir) -> LegRelativeTransforms {
    const auto t0 = create_Tb0(Eigen::Matrix4f::Identity(), x_dir, y_dir);
    const Eigen::Matrix4f t1 = t0 * create_T01(angles_[i+2]);
    const Eigen::Matrix4f t2 = t1 * create_T12(angles_[i+1]);
    const Eigen::Matrix4f t3 = t2 * create_T23(angles_[i]);

    // Convert the reflected local right-leg frame into a right-handed ROS
    // link frame; the legacy ROS links point along local -Z.
    Eigen::Matrix4f mirror = Eigen::Matrix4f::Identity();
    mirror(1,1) = static_cast<float>(y_dir);
    Eigen::Matrix4f shoulder = t1 * mirror;
    shoulder.col(3) = t0.col(3);
    Eigen::Matrix4f upper = t2 * mirror * create_roty(-pi/2);
    upper.col(3) = t1.col(3);

    // T23 encodes the foot position. Construct the lower link orientation
    // from that position and the upper link's lateral axis, rather than
    // assuming the end-effector basis is the ROS lower-link mesh basis.
    Eigen::Matrix4f lower = Eigen::Matrix4f::Identity();
    lower.col(3) = t2.col(3);
    const Eigen::Vector3f z = (t2.block<3,1>(0,3) - t3.block<3,1>(0,3)).normalized();
    const Eigen::Vector3f x = upper.block<3,1>(0,1).cross(z).normalized();
    lower.block<3,1>(0,0) = x;
    lower.block<3,1>(0,1) = z.cross(x);
    lower.block<3,1>(0,2) = z;

    return {shoulder, shoulder.inverse() * upper, upper.inverse() * lower};
  };

  return {getSparkeBodyHt(), leg(3, -1, -1), leg(0, 1, -1),
          leg(9, 1, 1), leg(6, -1, 1)};
}

}  // namespace smk
