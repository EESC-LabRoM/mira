#ifndef FAST_LIO__BASE_FRAME_OUTPUT_HPP_
#define FAST_LIO__BASE_FRAME_OUTPUT_HPP_

#include <Eigen/Geometry>

namespace fast_lio
{

struct BaseFrameOutput
{
  Eigen::Isometry3d world_T_base;
  Eigen::Vector3d linear_velocity_base;
  Eigen::Vector3d angular_velocity_base;
};

inline BaseFrameOutput make_base_frame_output(
  const Eigen::Isometry3d & world_T_imu,
  const Eigen::Vector3d & linear_velocity_world_at_imu,
  const Eigen::Vector3d & angular_velocity_imu,
  const Eigen::Isometry3d & base_T_imu)
{
  const Eigen::Isometry3d imu_T_base = base_T_imu.inverse();
  const Eigen::Isometry3d world_T_base = world_T_imu * imu_T_base;
  const Eigen::Vector3d angular_velocity_world =
    world_T_imu.linear() * angular_velocity_imu;
  const Eigen::Vector3d imu_to_base_world =
    world_T_imu.linear() * imu_T_base.translation();
  const Eigen::Vector3d linear_velocity_world_at_base =
    linear_velocity_world_at_imu + angular_velocity_world.cross(imu_to_base_world);

  return {
    world_T_base,
    world_T_base.linear().transpose() * linear_velocity_world_at_base,
    base_T_imu.linear() * angular_velocity_imu,
  };
}

}  // namespace fast_lio

#endif  // FAST_LIO__BASE_FRAME_OUTPUT_HPP_
