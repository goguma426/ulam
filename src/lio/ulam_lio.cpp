#include "ulam/lio/ulam_lio.hpp"

#include <omp.h>
#include <pcl/common/centroid.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/point_types.h>

#include "ulam/lio/point_plane_search.hpp"

namespace ulam {

Localizer::Localizer(const std::string& config_yaml)
    : process_(false),
      initialized_(false),
      lost_(true),
      quit_(false),
      mode_(Mode::MAPPING),
      frame_(0) {
  try {
    voxlvoxl::PointCloudChunkMap::Config map_cfg;
    ImuParams imu_params;
    LaserParams laser_params;
    Config lio_cfg;

    const auto config = YAML::LoadFile(config_yaml);
    const std::string mode = config["mode"].as<std::string>();
    if (mode == "MAPPING") {
      mode_ = Mode::MAPPING;
      process_ = true;
    } else if (mode == "POSITIONING") {
      mode_ = Mode::POSITIONING;
    } else {
      throw std::runtime_error("Invalid mode: " + mode);
    }
    map_cfg.chunk_map_config.perform_io = config["perform_io"].as<bool>();
    map_cfg.chunk_map_config.update_files = config["update_files"].as<bool>();
    map_cfg.chunk_map_config.resolution =
        config["chunk_map_resolution"].as<double>();
    map_cfg.chunk_map_config.max_points_per_voxel =
        config["max_points_per_voxel"].as<uint16_t>();
    map_cfg.chunk_map_config.sliding_window_size =
        config["sliding_window_size"].as<uint16_t>();
    map_cfg.chunk_map_config.chunk_size = config["chunk_size"].as<uint16_t>();
    map_cfg.chunk_map_config.chunk_life = config["chunk_life"].as<uint16_t>();
    map_cfg.chunk_map_config.chunk_directory =
        config["chunk_directory"].as<std::string>();
    map_cfg.do_raytracing = config["do_raytracing"].as<bool>();

    imu_params.accel_noise_density = config["accel_noise_density"].as<double>();
    imu_params.accel_random_walk = config["accel_random_walk"].as<double>();
    imu_params.gyro_noise_density = config["gyro_noise_density"].as<double>();
    imu_params.gyro_random_walk = config["gyro_random_walk"].as<double>();
    imu_params.imu_data_rate = config["imu_data_rate"].as<double>();

    laser_params.point_covariance = config["point_covariance"].as<double>();

    lio_cfg.positioning_load_all_chunks_at_startup =
        config["positioning_load_all_chunks_at_startup"].as<bool>();
    lio_cfg.positioning_load_active_chunks_as_clouds =
        config["positioning_load_active_chunks_as_clouds"].as<bool>();
    lio_cfg.downsample_resolution =
        config["cloud_downsample_resolution"].as<float>();
    lio_cfg.min_range_sq = std::pow(config["cloud_min_range"].as<float>(), 2);
    lio_cfg.max_range_sq = std::pow(config["cloud_max_range"].as<float>(), 2);
    lio_cfg.nn_search_radius = config["nn_search_radius"].as<double>();
    lio_cfg.min_correspondences =
        config["min_num_correspondences"].as<size_t>();
    lio_cfg.convergence_epsilon = config["convergence_epsilon"].as<double>();
    lio_cfg.max_num_iterations = config["max_num_iterations"].as<size_t>();
    lio_cfg.map_update_rot_threshold =
        config["map_update_rot_threshold"].as<double>();
    lio_cfg.map_update_trans_threshold =
        config["map_update_trans_threshold"].as<double>();

    const auto i2l = config["imu_to_lidar_extrinsics"];
    if (!i2l or !i2l.IsSequence() or i2l.size() != 6) {
      throw std::runtime_error(
          "Expected imu_to_lidar_extrinsics: [x, y, z, roll, pitch, yaw]");
    }
    Eigen::Vector3d t = {i2l[0].as<double>(), i2l[1].as<double>(),
                         i2l[2].as<double>()};
    Eigen::Quaterniond q = rpyToQuaternion(
        {i2l[3].as<double>(), i2l[4].as<double>(), i2l[5].as<double>()});
    i2l_ = SE3(t, q);

    cfg_ = lio_cfg;
    chunk_map_ = std::make_unique<voxlvoxl::PointCloudChunkMap>(map_cfg);
    gravity_initializer_ = GravityInitializer();
    engine_ = std::make_unique<IESKF>(imu_params, laser_params,
                                      lio_cfg.convergence_epsilon);
    worker_ = std::thread(&Localizer::workerLoop, this);
  } catch (YAML::BadFile& e) {
    spdlog::error("YAML exception: {}", e.what());
    throw e;
  }
};

Localizer::~Localizer() {
  quit_ = true;
  if (worker_.joinable()) {
    worker_.join();
  }
  spdlog::info("Terminated localizer worker loop");
};

void Localizer::initialize(const SE3& pose) {
  stopProcessing();

  // reset IESKF engine
  IESKF::LIOState state;
  state.p = pose.translation();
  state.r = SO3(pose.quaternion());
  last_update_pose_ = pose;
  engine_->reset(state);

  // clear poses
  poses_.clear();
  poses_.push_back({0, pose});

  // reset states
  if (mode_ == Mode::MAPPING) {
    initialized_ = false;
    lost_ = true;
  } else if (mode_ == Mode::POSITIONING) {
    initialized_ = true;
    lost_ = false;
  }

  // load/initialize map
  chunk_map_->initialize(pose.translation());
  if (mode_ == Mode::POSITIONING and
      cfg_.positioning_load_active_chunks_as_clouds) {
    std::function<void(const Bonxai::CoordT&,
                       voxlvoxl::PointCloudChunkMap::ChunkPtr)>
        pc_loader = [this](const Bonxai::CoordT& coord,
                           voxlvoxl::PointCloudChunkMap::ChunkPtr chunk) {
          if (cloud_map_.find(coord) != cloud_map_.end()) {
            // cloud is already there
            return;
          }
          // collect points from newly loaded chunk
          pcl::PointCloud<pcl::PointXYZ>::Ptr cloud =
              std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
          chunk->map->forEachCell(
              [&cloud](const voxlvoxl::CellT& cell, const Bonxai::CoordT&) {
                cloud->push_back({static_cast<float>(cell.points[0][0]),
                                  static_cast<float>(cell.points[0][1]),
                                  static_cast<float>(cell.points[0][2])});
              });
          if (cloud->size() != 0) {
            cloud_map_.emplace(coord, cloud);
          }
        };
    const auto active_chunk_idxs = chunk_map_->forEachActiveChunk(pc_loader);

    // remove inactive clouds
    auto it = cloud_map_.begin();
    while (it != cloud_map_.end()) {
      if (std::find(active_chunk_idxs.begin(), active_chunk_idxs.end(),
                    it->first) == active_chunk_idxs.end()) {
        it = cloud_map_.erase(it);
      } else {
        ++it;
      }
    }
  }

  // start processing after all else is prepared
  process_ = true;
}

void Localizer::workerLoop() {
  while (!quit_) {
    // busy waiting while paused
    if (!process_) {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
      continue;
    }

    // busy wait for point cloud input
    std::shared_lock<std::shared_mutex> point_cloud_lock(point_cloud_mtx_);
    if (point_cloud_data_.empty()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
      continue;
    }

    // get next cloud
    const auto next_point_cloud = point_cloud_data_.front();
    point_cloud_data_.pop_front();
    point_cloud_lock.unlock();

    // check if imu data before cloud inception is available
    // essentially a synchronization check
    std::unique_lock<std::shared_mutex> imu_lock1(imu_mtx_);
    bool skip = false;
    if (imu_data_.empty()) {
      continue;
    } else {
      while (true and !quit_ and process_) {
        auto it = imu_data_.begin();
        if (it->timestamp > next_point_cloud.timestamp_start) {
          // whoops
          skip = true;
          break;
        } else {
          if (std::next(it) == imu_data_.end()) {
            // IMU(m) - PC(n) - X
            break;
          }
          if (std::next(it)->timestamp > next_point_cloud.timestamp_start) {
            // IMU(m) - PC(n) - IMU(m+1) - ...
            break;
          } else {
            // IMU(m) - IMU(m+1) - ... - IMU(m+k) - PC(n) - ...
            imu_data_.pop_front();
          }
        }
      }
    }
    imu_lock1.unlock();
    if (skip) {
      continue;
    }

    // wait for imu data to pass cloud timestamp
    nanoSec last_imu_timestamp = next_point_cloud.timestamp_start;
    while (last_imu_timestamp < next_point_cloud.timestamp_end and !quit_ and
           process_) {
      std::shared_lock<std::shared_mutex> imu_lock2(imu_mtx_);
      // safety check (just in case)
      if (imu_data_.empty()) {
        imu_lock2.unlock();
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        continue;
      }
      last_imu_timestamp = imu_data_.back().timestamp;
    }

    // collect imu data
    // imu_data_is now guaranteed to have exactly one element equal or older
    // than scan end time and exactly one element equal or earlier than scan
    // start time IMU(m) - PC(n) - IMU(m+1) - ... - IMU(p) - PC(n+1) - IMU(p+1)
    // we collect IMU(m) to IMU(p) but leave IMU(p) and later in the deque
    std::vector<ImuData> imu_data_window;
    std::unique_lock<std::shared_mutex> imu_lock3(imu_mtx_);
    auto it = imu_data_.begin();
    while (true and !quit_ and process_) {
      if (it == imu_data_.end()) {
        break;
      }
      imu_data_window.push_back(*it);
      if (it->timestamp >= next_point_cloud.timestamp_end) {
        break;
      }
      ++it;
      // do not pop imu data until next scan input
      // because there may be time inversions
    }
    imu_lock3.unlock();

    if (quit_) {
      break;
    }
    if (!process_) {
      clearQueues();
      continue;
    }

    if (!initialized_) {
      Eigen::Vector3d init_rpy;
      const bool success =
          gravity_initializer_.tryInitialize(imu_data_window, init_rpy);
      if (success) {
        Eigen::Quaterniond init_ori = rpyToQuaternion(init_rpy);
        SE3 init_pose = SE3(last_update_pose_.translation(), init_ori);
        initialize(init_pose);
        initialized_ = true;
      } else {
        continue;
      }
    }

    ++frame_;
    spdlog::info("Frame {}: timestamp {}", frame_,
                 next_point_cloud.timestamp_end);

    // IESKF prediction step (with forward propagation for deskew)
    const std::vector<PoseStamped> propagated_poses =
        engine_->predict(next_point_cloud.timestamp_start,
                         next_point_cloud.timestamp_end, imu_data_window);

    // TASK 1: POINT CLOUD DESKEW
    // we perform deskewing BEFORE downsampling
    // because pcl's voxelgrid downsampling breaks timestamps
    // TODO: plug-and-play (lidar model specific)
    auto cloud_deskewed = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
    cloud_deskewed->points.reserve(next_point_cloud.cloud->points.size());
    const SE3 end_pose_inv = propagated_poses.back().pose.inverse();
    const double end_pose_time =
        toDoubleTime(propagated_poses.back().timestamp);
    auto pose_it = std::begin(propagated_poses);
    SE3 deskew_transform = end_pose_inv * pose_it->pose * i2l_;
    for (auto& pt : next_point_cloud.cloud->points) {
      // range cut
      const double norm = pt.x * pt.x + pt.y * pt.y + pt.z * pt.z;
      if (norm < cfg_.min_range_sq or norm > cfg_.max_range_sq) {
        continue;
      }
      // search for timestamp(eww) and set new deskew transform
      const nanoSec pt_time = toNanoSec(pt.timestamp);
      if (pt_time < pose_it->timestamp or
          pt_time >= std::next(pose_it)->timestamp) {
        // timestamp inversion, search again
        pose_it = std::find_if(std::begin(propagated_poses),
                               std::end(propagated_poses),
                               [pt_time](const PoseStamped& pose) {
                                 return pose.timestamp > pt_time;
                               });
        if (pose_it == std::begin(propagated_poses)) {
          // whoops
          continue;
        }
        pose_it = std::prev(pose_it);
        deskew_transform = end_pose_inv * pose_it->pose * i2l_;
      }
      // deskew!
      const Eigen::Vector3d p_xyz = {pt.x, pt.y, pt.z};
      const Eigen::Vector3f p_xyz_deskewed =
          (deskew_transform * p_xyz).cast<float>();
      cloud_deskewed->push_back({p_xyz_deskewed.x(), p_xyz_deskewed.y(),
                                 p_xyz_deskewed.z(), pt.intensity});
    }

    // TASK 2: POINT CLOUD DOWNSAMPLE
    // TODO: custom downsampling
    // TODO: templatize to suit various conventions
    auto cloud_deskewed_filtered =
        std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
    pcl::VoxelGrid<pcl::PointXYZI> vgf;
    vgf.setInputCloud(cloud_deskewed);
    vgf.setLeafSize(cfg_.downsample_resolution, cfg_.downsample_resolution,
                    cfg_.downsample_resolution);
    vgf.filter(*cloud_deskewed_filtered);

    // TASK 3: IESKF iterated update steps
    bool converged = false;
    const auto predicted_state = engine_->getState();
    const auto predicted_covariance = engine_->getCovariance();
    const auto state = predicted_state;
    SE3 pose = SE3(predicted_state.p, predicted_state.r.quaternion());
    std::vector<PointPlane> p2p_correspondences;
    size_t num_iteration = 1;
    while (!converged and num_iteration <= cfg_.max_num_iterations) {
      // spdlog::info("Iteration {}", num_iteration);
      // search point-plane correspondences
      // TODO: parallelize
      p2p_correspondences = searchPointPlaneCorrespondences(
          cloud_deskewed_filtered, pose, chunk_map_, cfg_.nn_search_radius);
      // spdlog::info("Found {} correspondences", p2p_correspondences.size());
      if (p2p_correspondences.size() < cfg_.min_correspondences) {
        spdlog::warn("Not enough correspondences: {} < {}",
                     p2p_correspondences.size(), cfg_.min_correspondences);
        lost_ = true;
        break;
      }

      // update
      const IESKF::UpdateStepResult iter_rst = engine_->updateStep(
          predicted_state, predicted_covariance, p2p_correspondences);

      // check result
      converged = iter_rst.converged;
      pose = SE3(iter_rst.state.p, iter_rst.state.r.quaternion());

      ++num_iteration;
    }

    const auto ret = engine_->getState();
    // spdlog::info("P:  {:.3f} {:.3f} {:.3f}", ret.p.x(), ret.p.y(),
    // ret.p.z()); spdlog::info("V:  {:.3f} {:.3f} {:.3f}", ret.v.x(),
    // ret.v.y(), ret.v.z()); spdlog::info("Ba: {:.3f} {:.3f} {:.3f}",
    // ret.ba.x(), ret.ba.y(),
    //              ret.ba.z());
    // spdlog::info("Bg: {:.3f} {:.3f} {:.3f}", ret.bg.x(), ret.bg.y(),
    //              ret.bg.z());
    // spdlog::info("G:  {:.3f} {:.3f} {:.3f}", ret.g.x(), ret.g.y(),
    // ret.g.z());

    const bool should_stop =
        (mode_ == Mode::MAPPING and (frame_ > 1 and lost_)) or
        (mode_ == Mode::POSITIONING and lost_);
    if (should_stop) {
      spdlog::error("Localizer is LOST, stopping processing!!");
      initialized_ = false;
      process_ = false;
      break;
    }

    std::unique_lock<std::mutex> debug_lock(debug_mtx_);

    // TASK 4: MAP UPDATE
    if (mode_ == Mode::MAPPING) {
      const SE3 delta = last_update_pose_.inverse() * pose;
      const double theta = Eigen::AngleAxisd(delta.rotationMatrix()).angle();
      const bool should_update =
          frame_ == 1 or std::abs(theta) > cfg_.map_update_rot_threshold or
          delta.translation().norm() > cfg_.map_update_trans_threshold;
      if (should_update) {
        last_update_pose_ = pose;
        // spdlog::info("Updating local map at frame {}", frame_);
        lost_ = false;
        std::vector<Eigen::Vector3d> insert;
        insert.reserve(cloud_deskewed_filtered->points.size());
        for (const auto& pt : cloud_deskewed_filtered->points) {
          if (!std::isfinite(pt.x) or !std::isfinite(pt.y) or
              !std::isfinite(pt.z)) {
            continue;
          }
          Eigen::Vector3d p_body = {pt.x, pt.y, pt.z};
          Eigen::Vector3d p_world = pose * p_body;
          insert.push_back(p_world);
        }
        chunk_map_->update(insert, pose.translation());

        debug_cloud_.cloud = cloud_deskewed_filtered;
        debug_cloud_.timestamp = next_point_cloud.timestamp_end;
      }
    }

    // TASK 5: DEBUG CLOUD CONSTRUCTION
    debug_cloud_.feature_cloud =
        std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
    debug_cloud_.feature_cloud->points.reserve(p2p_correspondences.size());
    for (const auto& corr : p2p_correspondences) {
      debug_cloud_.feature_cloud->push_back(
          {static_cast<float>(corr.point_local.x()),
           static_cast<float>(corr.point_local.y()),
           static_cast<float>(corr.point_local.z()), 0});
    }
    debug_cloud_.feature_timestamp = next_point_cloud.timestamp_end;

    debug_lock.unlock();

    poses_.push_back({next_point_cloud.timestamp_end, pose});
  }
}

}  // namespace ulam