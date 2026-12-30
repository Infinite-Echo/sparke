#pragma once

#include <array>
#include <Eigen/Dense>

namespace smk {

// Interface types adapted from the original MIT-licensed Spot Micro library.
// See LICENSE.spot_micro_kinematics. Keep the gait controller's conventions.
struct Point {
  float x;
  float y;
  float z;
};

struct JointAngles {
  float ang1;
  float ang2;
  float ang3;
};

struct LegsJointAngles {
  JointAngles right_back;
  JointAngles right_front;
  JointAngles left_front;
  JointAngles left_back;
};

struct LegsFootPos {
  Point right_back;
  Point right_front;
  Point left_front;
  Point left_back;
};

struct SpotMicroConfig {
  float hip_link_length;
  float upper_leg_link_length;
  float lower_leg_link_length;
  float body_width;
  float body_length;
};

struct EulerAngs {
  float phi;
  float theta;
  float psi;
};

struct BodyState {
  EulerAngs euler_angs;
  Point xyz_pos;
  LegsFootPos leg_feet_pos;
};

// Relative, right-handed ROS link transforms, in the existing TF frame names.
struct LegRelativeTransforms {
  Eigen::Matrix4f shoulder;
  Eigen::Matrix4f upper_leg;
  Eigen::Matrix4f lower_leg;
};

struct AllRobotRelativeTransforms {
  Eigen::Matrix4f bodyCenter;
  LegRelativeTransforms rightBackLeg;
  LegRelativeTransforms rightFrontLeg;
  LegRelativeTransforms leftFrontLeg;
  LegRelativeTransforms leftBackLeg;
};

class SparkeKinematicsAdapter {
 public:
  SparkeKinematicsAdapter() = default;
  SparkeKinematicsAdapter(float x, float y, float z, const SpotMicroConfig& config);

  Eigen::Matrix4f getBodyHt() const;
  void setLegJointAngles(const LegsJointAngles& angles);
  void setFeetPosGlobalCoordinates(const LegsFootPos& feet);
  void setBodyAngles(float phi, float theta, float psi);
  void setBodyPosition(float x, float y, float z);
  void setBodyState(const BodyState& state);
  LegsJointAngles getLegsJointAngles() const;
  LegsFootPos getLegsFootPos() const;
  BodyState getBodyState() const;
  AllRobotRelativeTransforms getRobotTransforms() const;

 private:
  Eigen::Matrix4f getSparkeBodyHt() const;
  float x_ = 0, y_ = 0, z_ = 0;
  float phi_ = 0, theta_ = 0, psi_ = 0;

  // Store native SPARKE angles: FR, BR, BL, FL; knee, pitch, shoulder.
  std::array<float, 12> angles_{};
};

}  // namespace smk
