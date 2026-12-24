/*
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/
// Modified for FAST_LIVO2_ROS2, December 2026. Based on src/LIVMapper.cpp and include/LIVMapper.h of FAST-LIVO2 @ 0d2c034:
// estimator separated from the ROS node.
// estimator separated from the ROS node, VIO no longer waits for the next scan.
#include "fast_livo/core/estimator.h"

#include "common_lib.h"
#include "imu_processing.h"
#include "map_exporter.h"
#include "vio.h"
#include "voxel_map.h"

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <deque>
#include <iostream>
#include <memory>
#include <pcl/filters/voxel_grid.h>
#include <sstream>
#include <unordered_map>
#include <utils/so3_math.h>
#include <vector>

namespace fast_livo
{

namespace
{
class StderrLogger : public Logger
{
public:
  explicit StderrLogger(LogLevel min_level) : min_level_(min_level) {}
  bool isEnabled(LogLevel level) const override { return level >= min_level_; }
  void log(LogLevel level, const std::string &msg) override
  {
    if (level < min_level_) return;
    static const char *names[] = {"DEBUG", "INFO", "WARN", "ERROR"};
    std::cerr << "[fast_livo][" << names[static_cast<int>(level)] << "] " << msg << '\n';
  }

private:
  LogLevel min_level_;
};

double nowSec()
{
  const auto now = std::chrono::steady_clock::now().time_since_epoch();
  return std::chrono::duration<double>(now).count();
}

NavState toNavState(double t, const StatesGroup &s)
{
  NavState out;
  out.t = t;
  out.R = s.rot_end;
  out.p = s.pos_end;
  out.v = s.vel_end;
  out.bg = s.bias_g;
  out.ba = s.bias_a;
  out.g = s.gravity;
  out.inv_expo = s.inv_expo_time;
  out.cov = s.cov;
  return out;
}

} // namespace

std::shared_ptr<Logger> makeStderrLogger(LogLevel min_level) { return std::make_shared<StderrLogger>(min_level); }

struct Estimator::Impl
{
  Config config;
  std::shared_ptr<Logger> logger;

  SLAM_MODE slam_mode = LIVO;
  M3D extR = M3D::Identity();
  V3D extT = V3D::Zero();

  VoxelMapManagerPtr voxelmap_manager;
  VIOManagerPtr vio_manager;
  ImuProcessPtr p_imu;
  std::unique_ptr<MapExporter> exporter;

  pcl::VoxelGrid<PointType> downSizeFilterSurf;

  PointCloudXYZI::Ptr feats_undistort;
  PointCloudXYZI::Ptr feats_down_body;
  PointCloudXYZI::Ptr feats_down_world;
  PointCloudXYZI::Ptr pcl_w_wait_pub;
  PointCloudXYZI::Ptr pcl_wait_pub;

  LidarMeasureGroup LidarMeasures;
  StatesGroup _state;
  StatesGroup state_propagat;
  StatesGroup latest_ekf_state;
  StatesGroup imu_propagate;
  std::vector<pointWithVar> _pv_list;

  std::deque<ImuSample> imu_buffer;
  std::deque<ImuSample> prop_imu_buffer;
  std::deque<PointCloudXYZI::Ptr> lid_raw_data_buffer;
  std::deque<double> lid_header_time_buffer;
  std::deque<cv::Mat> img_buffer;
  std::deque<double> img_time_buffer;

  double last_timestamp_lidar = -1.0;
  double last_timestamp_imu = -1.0;
  double last_timestamp_img = -1.0;
  double _first_lidar_time = 0.0;
  double latest_ekf_time = 0.0;
  double imu_propagate_time = 0.0;
  double last_prop_t_from_ekf = 0.0; // per instance; replaces upstream static last_t_from_lidar_end_time

  bool is_first_frame = false;
  bool lidar_pushed = false;
  bool lidar_map_inited = false;
  bool gravity_align_finished = false;
  bool ekf_finish_once = false;
  bool has_propagated_state = false;

  int hilti_frame_counter = 0; // per instance; replaces upstream static frame_counter in img_cbk
  int pub_num = 1;             // per instance; replaces upstream static pub_num in publish_frame_world
  int frame_num = 0;
  double aver_time_consu = 0.0;

  void log(LogLevel level, const std::string &msg) const
  {
    if (logger) logger->log(level, msg);
  }

  void init()
  {
    switch (config.slamMode())
    {
    case SlamMode::Livo:
      slam_mode = LIVO;
      break;
    case SlamMode::OnlyLio:
      slam_mode = ONLY_LIO;
      break;
    case SlamMode::OnlyLo:
      slam_mode = ONLY_LO;
      break;
    }

    feats_undistort.reset(new PointCloudXYZI());
    feats_down_body.reset(new PointCloudXYZI());
    feats_down_world.reset(new PointCloudXYZI());
    pcl_w_wait_pub.reset(new PointCloudXYZI());
    pcl_wait_pub.reset(new PointCloudXYZI());

    const float leaf = static_cast<float>(config.preprocess.filter_size_surf);
    downSizeFilterSurf.setLeafSize(leaf, leaf, leaf);

    extT = config.extrinsic.T_il;
    extR = config.extrinsic.R_il;

    VoxelMapConfig voxel_config = makeVoxelMapConfig(config);
    voxelmap_manager.reset(new VoxelMapManager(voxel_config));
    voxelmap_manager->set_logger(logger);
    voxelmap_manager->extT_ = extT;
    voxelmap_manager->extR_ = extR;
    voxelmap_manager->num_threads_ = config.num_threads;

    if (slam_mode == LIVO)
    {
      vio_manager.reset(new VIOManager());
      vio_manager->grid_size = config.vio.grid_size;
      vio_manager->grid_n_height = config.vio.grid_n_height;
      vio_manager->patch_size = config.vio.patch_size;
      vio_manager->patch_pyrimid_level = config.vio.patch_pyrimid_level;
      vio_manager->max_iterations = config.vio.max_iterations;
      vio_manager->img_point_cov = config.vio.img_point_cov;
      vio_manager->outlier_threshold = config.vio.outlier_threshold;
      vio_manager->normal_en = config.vio.normal_en;
      vio_manager->inverse_composition_en = config.vio.inverse_composition_en;
      vio_manager->raycast_en = config.vio.raycast_en;
      vio_manager->reject_points_behind_camera = config.vio.reject_points_behind_camera;
      vio_manager->exposure_estimate_en = config.vio.exposure_estimate_en;
      vio_manager->colmap_output_en = config.pcd_save.colmap_output_en;
      vio_manager->num_threads_ = config.num_threads;
      vio_manager->state = &_state;
      vio_manager->state_propagat = &state_propagat;
      vio_manager->setImuToLidarExtrinsic(extT, extR);
      vio_manager->setLidarToCameraExtrinsic(config.extrinsic.R_cl, config.extrinsic.P_cl);
      vio_manager->set_logger(logger);
      vio_manager->set_debug_output(config.debug.write_debug_files, config.output_dir);
      vio_manager->initCamera(config.camera);
      vio_manager->initializeVIO();
    }

    p_imu.reset(new ImuProcess(logger));
    p_imu->set_debug_output(config.debug.write_debug_files, config.output_dir);
    p_imu->lidar_type = static_cast<int>(config.preprocess.lidar_type);
    p_imu->set_extrinsic(extT, extR);
    p_imu->set_gyr_cov_scale(V3D::Constant(config.imu.gyr_cov));
    p_imu->set_acc_cov_scale(V3D::Constant(config.imu.acc_cov));
    p_imu->set_inv_expo_cov(config.vio.inv_expo_cov);
    // Hardcoded 0.0001 per upstream LIVMapper.cpp:243-244.
    p_imu->set_gyr_bias_cov(V3D(0.0001, 0.0001, 0.0001));
    p_imu->set_acc_bias_cov(V3D(0.0001, 0.0001, 0.0001));
    p_imu->set_imu_init_frame_num(config.imu.imu_int_frame);

    if (!config.imu.imu_en) p_imu->disable_imu();
    if (!config.imu.gravity_est_en) p_imu->disable_gravity_est();
    if (!config.imu.ba_bg_est_en) p_imu->disable_bias_est();
    if (!config.vio.exposure_estimate_en) p_imu->disable_exposure_est();

    exporter = std::make_unique<MapExporter>(config, logger);
  }

  void transformLidar(const Eigen::Matrix3d &rot,
                      const Eigen::Vector3d &t,
                      const PointCloudXYZI::Ptr &input_cloud,
                      PointCloudXYZI::Ptr &trans_cloud) const
  {
    PointCloudXYZI().swap(*trans_cloud);
    trans_cloud->reserve(input_cloud->size());
    for (size_t i = 0; i < input_cloud->size(); i++)
    {
      const pcl::PointXYZINormal &p_c = input_cloud->points[i];
      Eigen::Vector3d p(p_c.x, p_c.y, p_c.z);
      p = rot * (extR * p + extT) + t;
      PointType pi;
      pi.x = static_cast<float>(p(0));
      pi.y = static_cast<float>(p(1));
      pi.z = static_cast<float>(p(2));
      pi.intensity = p_c.intensity;
      trans_cloud->points.push_back(pi);
    }
  }

  void RGBpointBodyToWorld(PointType const *const pi, PointType *const po) const
  {
    const V3D p_body(pi->x, pi->y, pi->z);
    const V3D p_global(_state.rot_end * (extR * p_body + extT) + _state.pos_end);
    po->x = static_cast<float>(p_global(0));
    po->y = static_cast<float>(p_global(1));
    po->z = static_cast<float>(p_global(2));
    po->intensity = pi->intensity;
  }

  void prop_imu_once(StatesGroup &imu_prop_state, const double dt, V3D acc_avr, V3D angvel_avr) const
  {
    const double mean_acc_norm = p_imu->IMU_mean_acc_norm;
    acc_avr = acc_avr * G_m_s2 / mean_acc_norm - imu_prop_state.bias_a;
    angvel_avr -= imu_prop_state.bias_g;

    const M3D Exp_f = Exp(angvel_avr, dt);
    imu_prop_state.rot_end = imu_prop_state.rot_end * Exp_f;

    const V3D acc_imu = imu_prop_state.rot_end * acc_avr +
                        V3D(imu_prop_state.gravity[0], imu_prop_state.gravity[1], imu_prop_state.gravity[2]);

    imu_prop_state.pos_end = imu_prop_state.pos_end + imu_prop_state.vel_end * dt + 0.5 * acc_imu * dt * dt;
    imu_prop_state.vel_end = imu_prop_state.vel_end + acc_imu * dt;
  }

  void replayPropImuAfterStateUpdate()
  {
    ekf_finish_once = true;
    latest_ekf_state = _state;
    latest_ekf_time = LidarMeasures.last_lio_update_time;
    if (p_imu->imu_need_init) return;

    imu_propagate = latest_ekf_state;
    while (!prop_imu_buffer.empty() && prop_imu_buffer.front().t < latest_ekf_time)
    {
      prop_imu_buffer.pop_front();
    }
    last_prop_t_from_ekf = 0.0;
    for (size_t i = 0; i < prop_imu_buffer.size(); i++)
    {
      const double t_from_lidar_end_time = prop_imu_buffer[i].t - latest_ekf_time;
      const double dt = t_from_lidar_end_time - last_prop_t_from_ekf;
      prop_imu_once(imu_propagate, dt, prop_imu_buffer[i].acc, prop_imu_buffer[i].gyr);
      last_prop_t_from_ekf = t_from_lidar_end_time;
      imu_propagate_time = prop_imu_buffer[i].t;
    }
    if (prop_imu_buffer.empty())
    {
      imu_propagate_time = latest_ekf_time;
    }
    has_propagated_state = true;
  }

  void handleFirstFrame()
  {
    if (!is_first_frame)
    {
      _first_lidar_time = LidarMeasures.last_lio_update_time;
      p_imu->first_lidar_time = _first_lidar_time;
      is_first_frame = true;
      log(LogLevel::Info, "FIRST LIDAR FRAME!");
    }
  }

  void gravityAlignment()
  {
    if (!p_imu->imu_need_init && !gravity_align_finished)
    {
      log(LogLevel::Info, "Gravity Alignment Starts");
      const V3D ez(0, 0, -1), gz(_state.gravity);
      const Eigen::Quaterniond G_q_I0 = Eigen::Quaterniond::FromTwoVectors(gz, ez);
      const M3D G_R_I0 = G_q_I0.toRotationMatrix();

      _state.pos_end = G_R_I0 * _state.pos_end;
      _state.rot_end = G_R_I0 * _state.rot_end;
      _state.vel_end = G_R_I0 * _state.vel_end;
      _state.gravity = G_R_I0 * _state.gravity;
      gravity_align_finished = true;
      log(LogLevel::Info, "Gravity Alignment Finished");
    }
  }

  void processImu()
  {
    p_imu->Process2(LidarMeasures, _state, feats_undistort);
    if (config.uav.gravity_align_en) gravityAlignment();
    state_propagat = _state;
    voxelmap_manager->state_ = _state;
    voxelmap_manager->feats_undistort_ = feats_undistort;
  }

  bool sync_packages(LidarMeasureGroup &meas)
  {
    // The VIO half of a frame needs no new scan. Waiting for one would delay the next pose by the whole VIO time.
    const bool vio_pending = slam_mode == LIVO && meas.lio_vio_flg == LIO;
    if (lid_raw_data_buffer.empty() && config.common.lidar_en && !vio_pending) return false;
    if (img_buffer.empty() && config.common.img_en) return false;
    if (imu_buffer.empty() && config.imu.imu_en) return false;

    switch (slam_mode)
    {
    case ONLY_LIO:
    {
      if (meas.last_lio_update_time < 0.0) meas.last_lio_update_time = lid_header_time_buffer.front();
      if (!lidar_pushed)
      {
        meas.lidar = lid_raw_data_buffer.front();
        if (meas.lidar->points.size() <= 1) return false;

        meas.lidar_frame_beg_time = lid_header_time_buffer.front();
        meas.lidar_frame_end_time =
            meas.lidar_frame_beg_time + meas.lidar->points.back().curvature / double(1000);
        meas.pcl_proc_cur = meas.lidar;
        lidar_pushed = true;
      }

      if (config.imu.imu_en && last_timestamp_imu < meas.lidar_frame_end_time)
      {
        return false;
      }

      MeasureGroup m;
      m.imu.clear();
      m.lio_time = meas.lidar_frame_end_time;
      while (!imu_buffer.empty())
      {
        if (imu_buffer.front().t > meas.lidar_frame_end_time) break;
        m.imu.push_back(imu_buffer.front());
        imu_buffer.pop_front();
      }
      lid_raw_data_buffer.pop_front();
      lid_header_time_buffer.pop_front();

      meas.lio_vio_flg = LIO;
      meas.measures.push_back(m);
      lidar_pushed = false;
      return true;
    }

    case LIVO:
    {
      const EKF_STATE last_lio_vio_flg = meas.lio_vio_flg;
      switch (last_lio_vio_flg)
      {
      case WAIT:
      case VIO:
      {
        const double img_capture_time = img_time_buffer.front() + config.time_offset.exposure_time_init;
        if (meas.last_lio_update_time < 0.0) meas.last_lio_update_time = lid_header_time_buffer.front();

        const double lid_newest_time =
            lid_header_time_buffer.back() + lid_raw_data_buffer.back()->points.back().curvature / double(1000);
        const double imu_newest_time = imu_buffer.back().t;

        if (img_capture_time < meas.last_lio_update_time + 0.00001)
        {
          img_buffer.pop_front();
          img_time_buffer.pop_front();
          log(LogLevel::Error, "[ Data Cut ] Throw one image frame!");
          return false;
        }

        if (img_capture_time > lid_newest_time || img_capture_time > imu_newest_time)
        {
          return false;
        }

        MeasureGroup m;
        m.imu.clear();
        m.lio_time = img_capture_time;
        while (!imu_buffer.empty())
        {
          if (imu_buffer.front().t > m.lio_time) break;
          if (imu_buffer.front().t > meas.last_lio_update_time) m.imu.push_back(imu_buffer.front());
          imu_buffer.pop_front();
        }

        *(meas.pcl_proc_cur) = *(meas.pcl_proc_next);
        PointCloudXYZI().swap(*meas.pcl_proc_next);

        const int lid_frame_num = static_cast<int>(lid_raw_data_buffer.size());
        const int max_size = static_cast<int>(meas.pcl_proc_cur->size()) + 24000 * lid_frame_num;
        meas.pcl_proc_cur->reserve(max_size);
        meas.pcl_proc_next->reserve(max_size);

        while (!lid_raw_data_buffer.empty())
        {
          if (lid_header_time_buffer.front() > img_capture_time) break;
          const auto &pcl = lid_raw_data_buffer.front()->points;
          const double frame_header_time = lid_header_time_buffer.front();
          const float max_offs_time_ms = static_cast<float>((m.lio_time - frame_header_time) * 1000.0f);

          for (size_t i = 0; i < pcl.size(); i++)
          {
            auto pt = pcl[i];
            if (pcl[i].curvature < max_offs_time_ms)
            {
              pt.curvature += (frame_header_time - meas.last_lio_update_time) * 1000.0f;
              meas.pcl_proc_cur->points.push_back(pt);
            }
            else
            {
              pt.curvature += (frame_header_time - m.lio_time) * 1000.0f;
              meas.pcl_proc_next->points.push_back(pt);
            }
          }
          lid_raw_data_buffer.pop_front();
          lid_header_time_buffer.pop_front();
        }

        meas.measures.push_back(m);
        meas.lio_vio_flg = LIO;
        return true;
      }

      case LIO:
      {
        const double img_capture_time = img_time_buffer.front() + config.time_offset.exposure_time_init;
        meas.lio_vio_flg = VIO;
        meas.measures.clear();

        MeasureGroup m;
        m.vio_time = img_capture_time;
        m.lio_time = meas.last_lio_update_time;
        m.img = img_buffer.front();

        img_buffer.pop_front();
        img_time_buffer.pop_front();
        meas.measures.push_back(m);
        lidar_pushed = false;
        return true;
      }

      default:
        return false;
      }
    }

    case ONLY_LO:
    {
      if (!lidar_pushed)
      {
        if (lid_raw_data_buffer.empty()) return false;
        meas.lidar = lid_raw_data_buffer.front();
        meas.lidar_frame_beg_time = lid_header_time_buffer.front();
        meas.lidar_frame_end_time =
            meas.lidar_frame_beg_time + meas.lidar->points.back().curvature / double(1000);
        lidar_pushed = true;
      }
      MeasureGroup m;
      m.lio_time = meas.lidar_frame_end_time;
      lid_raw_data_buffer.pop_front();
      lid_header_time_buffer.pop_front();
      lidar_pushed = false;
      meas.lio_vio_flg = LO;
      meas.measures.push_back(m);
      return true;
    }

    default:
      log(LogLevel::Error, "!! WRONG SLAM TYPE !!");
      return false;
    }
  }

  StepResult handleLIO(const OutputRequest &request, double step_start_sec)
  {
    StepResult res;
    res.stage = Stage::Wait;

    exporter->writeMatPre(LidarMeasures.last_lio_update_time - _first_lidar_time, _state);

    if (!feats_undistort || feats_undistort->empty())
    {
      log(LogLevel::Warn, "[ LIO ]: No point!!!");
      return res;
    }

    const double t0 = nowSec();

    downSizeFilterSurf.setInputCloud(feats_undistort);
    downSizeFilterSurf.filter(*feats_down_body);

    const double t_down = nowSec();

    const int feats_down_size = static_cast<int>(feats_down_body->points.size());
    voxelmap_manager->feats_down_body_ = feats_down_body;
    transformLidar(_state.rot_end, _state.pos_end, feats_down_body, feats_down_world);
    voxelmap_manager->feats_down_world_ = feats_down_world;
    voxelmap_manager->feats_down_size_ = feats_down_size;

    if (!lidar_map_inited)
    {
      lidar_map_inited = true;
      voxelmap_manager->BuildVoxelMap();
    }

    const double t1 = nowSec();

    voxelmap_manager->StateEstimation(state_propagat);
    _state = voxelmap_manager->state_;
    _pv_list = voxelmap_manager->pv_list_;

    const double t2 = nowSec();

    if (config.uav.imu_rate_odom)
    {
      replayPropImuAfterStateUpdate();
    }

    const double t3 = nowSec();

    PointCloudXYZI::Ptr world_lidar(new PointCloudXYZI());
    transformLidar(_state.rot_end, _state.pos_end, feats_down_body, world_lidar);
    for (size_t i = 0; i < world_lidar->points.size(); i++)
    {
      voxelmap_manager->pv_list_[i].point_w << world_lidar->points[i].x, world_lidar->points[i].y,
          world_lidar->points[i].z;
      const M3D point_crossmat = voxelmap_manager->cross_mat_list_[i];
      M3D var = voxelmap_manager->body_cov_list_[i];
      var = (_state.rot_end * extR) * var * (_state.rot_end * extR).transpose() +
            (-point_crossmat) * _state.cov.block<3, 3>(0, 0) * (-point_crossmat).transpose() +
            _state.cov.block<3, 3>(3, 3);
      voxelmap_manager->pv_list_[i].var = var;
    }
    voxelmap_manager->UpdateVoxelMap(voxelmap_manager->pv_list_);
    if (logger && logger->isEnabled(LogLevel::Debug))
    {
      log(LogLevel::Debug, "[ LIO ] Update Voxel Map");
    }
    _pv_list = voxelmap_manager->pv_list_;

    const double t4 = nowSec();

    if (voxelmap_manager->config_setting_.map_sliding_en)
    {
      voxelmap_manager->mapSliding();
    }

    // ALWAYS update pcl_w_wait_pub regardless of request.scan_world because handleVIO() and pcd_save depend on it.
    PointCloudXYZI::Ptr laserCloudFullRes(config.publish.dense_map_en ? feats_undistort : feats_down_body);
    const int size = static_cast<int>(laserCloudFullRes->points.size());
    PointCloudXYZI::Ptr laserCloudWorld(new PointCloudXYZI(size, 1));
    for (int i = 0; i < size; i++)
    {
      RGBpointBodyToWorld(&laserCloudFullRes->points[i], &laserCloudWorld->points[i]);
    }
    *pcl_w_wait_pub = *laserCloudWorld;

    if (!pcl_w_wait_pub->empty())
    {
      pub_num++;
      exporter->onStep(LidarMeasures.lio_vio_flg,
                       slam_mode == LIVO,
                       LidarMeasures.measures.back().lio_time,
                       _state,
                       extR,
                       extT,
                       feats_undistort,
                       pcl_w_wait_pub,
                       nullptr,
                       cv::Mat());
    }

    if (request.scan_world)
    {
      res.scan_world = PointCloudPtr(new PointCloud(*pcl_w_wait_pub));
    }

    if (request.effect_points && config.publish.pub_effect_point_en)
    {
      const int effect_feat_num = static_cast<int>(voxelmap_manager->ptpl_list_.size());
      PointCloudPtr eff(new PointCloud(effect_feat_num, 1));
      for (int i = 0; i < effect_feat_num; i++)
      {
        eff->points[i].x = static_cast<float>(voxelmap_manager->ptpl_list_[i]->point_w_[0]);
        eff->points[i].y = static_cast<float>(voxelmap_manager->ptpl_list_[i]->point_w_[1]);
        eff->points[i].z = static_cast<float>(voxelmap_manager->ptpl_list_[i]->point_w_[2]);
      }
      res.effect_points = eff;
    }

    if (request.planes && voxelmap_manager->config_setting_.is_pub_plane_map_)
    {
      res.planes = voxelmap_manager->collectUpdatedPlanes();
    }

    frame_num++;
    aver_time_consu = aver_time_consu * (frame_num - 1) / frame_num + (t4 - t0) / frame_num;

    if (logger && logger->isEnabled(LogLevel::Debug))
    {
      std::ostringstream oss;
      oss << "LIO Mapping Time: down=" << (t_down - t0)
          << "s icp=" << (t2 - t1)
          << "s updateVoxelMap=" << (t4 - t3)
          << "s total=" << (t4 - t0)
          << "s avg=" << aver_time_consu << "s";
      log(LogLevel::Debug, oss.str());
    }

    exporter->writeMatOut(LidarMeasures.last_lio_update_time - _first_lidar_time,
                          _state,
                          feats_undistort->points.size());

    res.stage = (LidarMeasures.lio_vio_flg == LO) ? Stage::Lo : Stage::Lio;
    res.state = toNavState(LidarMeasures.last_lio_update_time, _state);
    res.timings.lio_ms = (t4 - t0) * 1000.0;
    res.timings.map_update_ms = (t4 - t3) * 1000.0;
    res.timings.total_ms = (nowSec() - step_start_sec) * 1000.0;

    if (request.diagnostics)
    {
      StepDiagnostics diag;
      diag.lidar_points = static_cast<int>(feats_undistort->points.size());
      diag.effect_points = static_cast<int>(voxelmap_manager->ptpl_list_.size());
      diag.last_lio_time = LidarMeasures.last_lio_update_time;
      res.diagnostics = diag;
    }

    return res;
  }

  StepResult handleVIO(const OutputRequest &request, double step_start_sec)
  {
    StepResult res;
    res.stage = Stage::Wait;

    exporter->writeMatPre(LidarMeasures.last_lio_update_time - _first_lidar_time, _state);

    if (!pcl_w_wait_pub || pcl_w_wait_pub->empty())
    {
      log(LogLevel::Warn, "[ VIO ] No point!!!");
      return res;
    }

    if (logger && logger->isEnabled(LogLevel::Debug))
    {
      log(LogLevel::Debug, "[ VIO ] Raw feature num: " + std::to_string(pcl_w_wait_pub->points.size()));
    }

    if (std::fabs((LidarMeasures.last_lio_update_time - _first_lidar_time) - config.debug.plot_time) <
        (config.debug.frame_cnt / 2 * 0.1))
    {
      vio_manager->plot_flag = true;
    }
    else
    {
      vio_manager->plot_flag = false;
    }

    vio_manager->processFrame(LidarMeasures.measures.back().img,
                              _pv_list,
                              voxelmap_manager->voxel_map_,
                              LidarMeasures.last_lio_update_time - _first_lidar_time);

    if (config.uav.imu_rate_odom)
    {
      replayPropImuAfterStateUpdate();
    }

    // Mirror LIVMapper::publish_frame_world for VIO: skip RGB projection only when nobody consumes it.
    PointCloudXYZRGB::Ptr laserCloudWorldRGB(new PointCloudXYZRGB());
    if (!pcl_w_wait_pub->empty())
    {
      pub_num++;
      const bool need_rgb = request.scan_world_rgb || config.pcd_save.pcd_save_en;
      if (need_rgb)
      {
        *pcl_wait_pub += *pcl_w_wait_pub;
        if (pub_num >= config.publish.pub_scan_num)
        {
          pub_num = 1;
          const size_t size = pcl_wait_pub->points.size();
          laserCloudWorldRGB->reserve(size);
          cv::Mat img_rgb = vio_manager->img_rgb;
          for (size_t i = 0; i < size; i++)
          {
            PointTypeRGB pointRGB;
            pointRGB.x = pcl_wait_pub->points[i].x;
            pointRGB.y = pcl_wait_pub->points[i].y;
            pointRGB.z = pcl_wait_pub->points[i].z;

            const V3D p_w(pcl_wait_pub->points[i].x, pcl_wait_pub->points[i].y, pcl_wait_pub->points[i].z);
            const V3D pf(vio_manager->new_frame_->w2f(p_w));
            if (pf[2] < 0) continue;
            const V2D pc(vio_manager->new_frame_->w2c(p_w));

            if (vio_manager->new_frame_->cam_->isInFrame(pc.cast<int>(), 3))
            {
              const V3F pixel = vio_manager->getInterpolatedPixel(img_rgb, pc);
              pointRGB.r = static_cast<uint8_t>(pixel[2]);
              pointRGB.g = static_cast<uint8_t>(pixel[1]);
              pointRGB.b = static_cast<uint8_t>(pixel[0]);
              if (pf.norm() > config.publish.blind_rgb_points)
              {
                laserCloudWorldRGB->push_back(pointRGB);
              }
            }
          }
        }
      }

      exporter->onStep(VIO,
                       slam_mode == LIVO,
                       LidarMeasures.measures.back().vio_time,
                       _state,
                       extR,
                       extT,
                       feats_undistort,
                       pcl_w_wait_pub,
                       laserCloudWorldRGB,
                       vio_manager->img_rgb);

      if (laserCloudWorldRGB->size() > 0) PointCloudXYZI().swap(*pcl_wait_pub);
      PointCloudXYZI().swap(*pcl_w_wait_pub);
    }

    if (request.scan_world_rgb)
    {
      res.scan_world_rgb = laserCloudWorldRGB;
    }

    if (request.visual_submap && vio_manager && vio_manager->visual_submap)
    {
      const auto &vpts = vio_manager->visual_submap->voxel_points;
      PointCloudPtr submap(new PointCloud());
      submap->reserve(vpts.size());
      for (const VisualPoint *pt : vpts)
      {
        if (!pt) continue;
        Point p{};
        p.x = static_cast<float>(pt->pos_[0]);
        p.y = static_cast<float>(pt->pos_[1]);
        p.z = static_cast<float>(pt->pos_[2]);
        p.intensity = 0.0f;
        submap->points.push_back(p);
      }
      submap->width = static_cast<uint32_t>(submap->points.size());
      submap->height = 1;
      submap->is_dense = true;
      res.visual_submap = submap;
    }

    if (request.image_rgb)
    {
      res.image_rgb = vio_manager->img_cp.clone();
    }

    exporter->writeMatOut(LidarMeasures.last_lio_update_time - _first_lidar_time,
                          _state,
                          feats_undistort->points.size());

    res.stage = Stage::Vio;
    res.state = toNavState(LidarMeasures.last_lio_update_time, _state);
    res.timings.vio_ms = vio_manager->last_vio_time_ms_;
    res.timings.total_ms = (nowSec() - step_start_sec) * 1000.0;

    if (request.diagnostics)
    {
      StepDiagnostics diag;
      diag.vio_points = vio_manager->visual_submap ? static_cast<int>(vio_manager->visual_submap->voxel_points.size()) : 0;
      diag.img_capture_time = LidarMeasures.measures.back().vio_time;
      diag.last_lio_time = LidarMeasures.last_lio_update_time;
      res.diagnostics = diag;
    }

    return res;
  }
};

Estimator::Estimator(const Config &config, std::shared_ptr<Logger> logger) : impl_(std::make_unique<Impl>())
{
  // Pin Eigen's internal OpenMP GEMM thread count and CPU cache blocking sizes for deterministic
  // execution across threads and hybrid P/E-core CPUs, separate from config.num_threads.
  Eigen::setNbThreads(1);
  Eigen::setCpuCacheSizes(32 * 1024, 256 * 1024, 2 * 1024 * 1024);
  impl_->config = config;
  impl_->logger = logger ? std::move(logger) : makeStderrLogger();
  impl_->init();
}

Estimator::~Estimator() = default;

void Estimator::addImu(const ImuSample &imu)
{
  if (!impl_->config.imu.imu_en || impl_->last_timestamp_lidar < 0.0) return;

  // Pure double subtraction; upstream rounds to whole nanoseconds here.
  double timestamp = imu.t - impl_->config.time_offset.imu_time_offset;

  if (std::fabs(impl_->last_timestamp_lidar - timestamp) > 0.5 && !impl_->config.common.ros_driver_bug_fix)
  {
    std::ostringstream oss;
    oss << "IMU and LiDAR not synced! delta time: " << (impl_->last_timestamp_lidar - timestamp);
    impl_->log(LogLevel::Warn, oss.str());
  }

  if (impl_->config.common.ros_driver_bug_fix)
  {
    timestamp += std::round(impl_->last_timestamp_lidar - timestamp);
  }

  if (impl_->last_timestamp_imu > 0.0 && timestamp < impl_->last_timestamp_imu)
  {
    std::ostringstream oss;
    oss << "imu loop back, offset: " << (impl_->last_timestamp_imu - timestamp);
    impl_->log(LogLevel::Error, oss.str());
    return;
  }

  impl_->last_timestamp_imu = timestamp;
  ImuSample s = imu;
  s.t = timestamp;
  impl_->imu_buffer.push_back(s);

  if (impl_->config.uav.imu_rate_odom)
  {
    if (!impl_->p_imu->imu_need_init)
    {
      impl_->prop_imu_buffer.push_back(s);
    }
    if (!impl_->p_imu->imu_need_init && impl_->ekf_finish_once)
    {
      const double t_from_lidar_end_time = s.t - impl_->latest_ekf_time;
      const double dt = t_from_lidar_end_time - impl_->last_prop_t_from_ekf;
      impl_->prop_imu_once(impl_->imu_propagate, dt, s.acc, s.gyr);
      impl_->last_prop_t_from_ekf = t_from_lidar_end_time;
      impl_->imu_propagate_time = s.t;
      impl_->has_propagated_state = true;
    }
  }
}

void Estimator::addLidar(const LidarScan &scan)
{
  if (!impl_->config.common.lidar_en) return;

  const bool is_avia = (impl_->config.preprocess.lidar_type == LidarType::Avia);
  if (is_avia && std::abs(impl_->last_timestamp_imu - scan.header_time) > 1.0 && !impl_->imu_buffer.empty())
  {
    const double timediff_imu_wrt_lidar = impl_->last_timestamp_imu - scan.header_time;
    char buf[128];
    std::snprintf(buf, sizeof(buf), "Self sync IMU and LiDAR, HARD time lag is %.10lf",
                  timediff_imu_wrt_lidar - 0.100);
    impl_->log(LogLevel::Warn, buf);
  }

  // Asymmetric offset, as upstream: applied only when lidar_type != Avia.
  const double cur_head_time =
      scan.header_time + (is_avia ? 0.0 : impl_->config.time_offset.lidar_time_offset);

  if (cur_head_time < impl_->last_timestamp_lidar)
  {
    impl_->log(LogLevel::Error, "lidar loop back, clear buffer");
    impl_->lid_raw_data_buffer.clear();
  }

  if (!scan.points || scan.points->empty())
  {
    impl_->log(LogLevel::Warn, "Received an empty point cloud; ignoring scan.");
    return;
  }

  PointCloudXYZI::Ptr ptr = scan.points ? scan.points : PointCloudXYZI::Ptr(new PointCloudXYZI());
  impl_->lid_raw_data_buffer.push_back(ptr);
  impl_->lid_header_time_buffer.push_back(cur_head_time);
  impl_->last_timestamp_lidar = cur_head_time;
}

void Estimator::addImage(const Image &image)
{
  if (!impl_->config.common.img_en) return;

  if (impl_->config.preprocess.hilti_en && (++impl_->hilti_frame_counter % 4 != 0))
  {
    return;
  }

  const double t = image.t + impl_->config.time_offset.img_time_offset;
  if (std::fabs(t - impl_->last_timestamp_img) < 0.001) return;
  if (impl_->last_timestamp_lidar < 0.0) return;

  if (t < impl_->last_timestamp_img)
  {
    impl_->log(LogLevel::Error, "image loop back.");
    return;
  }

  if (t - impl_->last_timestamp_img < 0.02)
  {
    std::ostringstream oss;
    oss << "Image need Jumps: " << t;
    impl_->log(LogLevel::Warn, oss.str());
    return;
  }

  impl_->img_buffer.push_back(image.bgr);
  impl_->img_time_buffer.push_back(t);
  impl_->last_timestamp_img = t;
}

std::optional<StepResult> Estimator::step(const OutputRequest &request)
{
  if (!impl_->sync_packages(impl_->LidarMeasures))
  {
    return std::nullopt;
  }

  const double step_start_sec = nowSec();
  impl_->handleFirstFrame();
  impl_->processImu();

  switch (impl_->LidarMeasures.lio_vio_flg)
  {
  case VIO:
    return impl_->handleVIO(request, step_start_sec);
  case LIO:
  case LO:
    return impl_->handleLIO(request, step_start_sec);
  default:
    return StepResult{Stage::Wait};
  }
}

std::optional<NavState> Estimator::propagatedState() const
{
  if (!impl_->has_propagated_state) return std::nullopt;
  return toNavState(impl_->imu_propagate_time, impl_->imu_propagate);
}

const Config &Estimator::config() const { return impl_->config; }

bool Estimator::saveMap(const std::string &directory) const { return impl_->exporter->saveMap(directory); }

} // namespace fast_livo
