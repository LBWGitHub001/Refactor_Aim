#ifndef MODULES_TF_INITIAL_HPP
#define MODULES_TF_INITIAL_HPP

#include <Eigen/Geometry>

#include "modules/params/assemble.hpp"
#include "modules/tact.hpp"
#include "modules/tf/frames.hpp"

namespace modules
{

/// 启动时一次性写入 `tact::tf` 静态外参边。
/// 静态外参归类为启动只读标定参数，运行期不热更新（匹配 StaticEdge 无锁语义）。
template <typename App>
struct TfStaticInitial : tact::Initial<App>
{
  using Base = tact::Initial<App>;
  using typename Base::GlobalAccess;
  using TableBus = tact::GlobalBus<ParamTable, ParamTableTopic>;

  TableBus::ReadOnly table_;

  explicit TfStaticInitial(App & parent) : Base(parent) {}

  void init() override
  {
    CREATE_GLOBAL_BUS(table_);
    const auto track_params = assemble_track(table_.value());

    const Eigen::Matrix3d R_g2i =
      Eigen::Matrix<double, 3, 3, Eigen::RowMajor>(track_params.R_gimbal2imubody.data());
    const Eigen::Matrix3d R_c2g =
      Eigen::Matrix<double, 3, 3, Eigen::RowMajor>(track_params.R_camera2gimbal.data());
    const Eigen::Vector3d t_c2g(track_params.t_camera2gimbal.data());

    const Eigen::Quaterniond q_g2i(R_g2i);
    const Eigen::Quaterniond q_i2g(R_g2i.transpose());
    const Eigen::Quaterniond q_c2g(R_c2g);

    auto & app = this->parent();
    auto w_world_imuabs = tact::tf::transform_writer<EdgeWorldImuAbs>(app);
    auto w_imubody_gimbal = tact::tf::transform_writer<EdgeImuBodyGimbal>(app);
    auto w_gimbal_camera = tact::tf::transform_writer<EdgeGimbalCamera>(app);

    w_world_imuabs.set(tact::tf::Transform(q_i2g.normalized(), Eigen::Vector3d::Zero()));
    w_imubody_gimbal.set(tact::tf::Transform(q_g2i.normalized(), Eigen::Vector3d::Zero()));
    w_gimbal_camera.set(tact::tf::Transform(q_c2g.normalized(), t_c2g));
  }
};

}  // namespace modules

#endif  // MODULES_TF_INITIAL_HPP
