#include <ros/ros.h>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <boost/filesystem.hpp>

#include <pcl/common/distances.h>
#include <pcl/common/transforms.h>
#include <pcl/filters/approximate_voxel_grid.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/registration/gicp.h>
#include <pcl/registration/icp.h>
#include <pcl/registration/ndt.h>

#include <cpu_bbs3d/bbs3d.hpp>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

namespace
{

namespace fs = boost::filesystem;

using PointT = pcl::PointXYZ;
using ColorPointT = pcl::PointXYZRGB;
using CloudT = pcl::PointCloud<PointT>;
using CloudPtr = CloudT::Ptr;
using ColorCloudT = pcl::PointCloud<ColorPointT>;
using ColorCloudPtr = ColorCloudT::Ptr;

struct TimedPose
{
  double stamp = 0.0;
  Eigen::Matrix4d pose = Eigen::Matrix4d::Identity();
};

struct RefinementResult
{
  std::string method = "gicp";
  bool converged = false;
  double fitness = std::numeric_limits<double>::infinity();
  Eigen::Matrix4d pose = Eigen::Matrix4d::Identity();
  CloudPtr aligned_scan;
  CloudPtr target_map;
};

bool LoadPcdFile(const std::string& path, CloudPtr cloud)
{
  if (!cloud)
  {
    return false;
  }

  if (pcl::io::loadPCDFile(path, *cloud) != 0)
  {
    ROS_ERROR_STREAM("Failed to load PCD file: " << path);
    return false;
  }
  return true;
}

bool LoadMapCloud(const std::string& map_path, CloudPtr cloud)
{
  if (!cloud)
  {
    return false;
  }

  const fs::path path(map_path);
  if (!fs::exists(path))
  {
    ROS_ERROR_STREAM("Map path does not exist: " << map_path);
    return false;
  }

  if (fs::is_regular_file(path))
  {
    return LoadPcdFile(map_path, cloud);
  }

  std::vector<fs::path> pcd_files;
  for (const auto& entry : fs::directory_iterator(path))
  {
    if (!fs::is_regular_file(entry.path()))
    {
      continue;
    }

    const std::string ext = entry.path().extension().string();
    if (ext == ".pcd" || ext == ".PCD")
    {
      pcd_files.push_back(entry.path());
    }
  }

  std::sort(pcd_files.begin(), pcd_files.end());
  if (pcd_files.empty())
  {
    ROS_ERROR_STREAM("No PCD files found under map path: " << map_path);
    return false;
  }

  cloud->clear();
  for (const auto& pcd_file : pcd_files)
  {
    CloudT partial;
    if (pcl::io::loadPCDFile(pcd_file.string(), partial) != 0)
    {
      ROS_WARN_STREAM("Skip unreadable PCD file: " << pcd_file.string());
      continue;
    }
    *cloud += partial;
  }

  if (cloud->empty())
  {
    ROS_ERROR_STREAM("Map cloud is empty after loading path: " << map_path);
    return false;
  }

  return true;
}

void DownsampleApprox(const CloudPtr& input, float leaf_size, CloudPtr output)
{
  if (!output || !input)
  {
    return;
  }

  if (leaf_size <= 0.0f)
  {
    *output = *input;
    return;
  }

  pcl::ApproximateVoxelGrid<PointT> filter;
  filter.setLeafSize(leaf_size, leaf_size, leaf_size);
  filter.setInputCloud(input);
  filter.filter(*output);
}

void DownsampleVoxel(const CloudPtr& input, float leaf_size, CloudPtr output)
{
  if (!output || !input)
  {
    return;
  }

  if (leaf_size <= 0.0f)
  {
    *output = *input;
    return;
  }

  pcl::VoxelGrid<PointT> filter;
  filter.setLeafSize(leaf_size, leaf_size, leaf_size);
  filter.setInputCloud(input);
  filter.filter(*output);
}

CloudPtr CropScanRange(const CloudPtr& input, double min_range, double max_range)
{
  CloudPtr output(new CloudT());
  if (!input)
  {
    return output;
  }

  if (min_range <= 0.0 && max_range <= 0.0)
  {
    *output = *input;
    return output;
  }

  output->reserve(input->size());
  for (const auto& point : input->points)
  {
    const double distance = pcl::euclideanDistance(point, PointT(0.0f, 0.0f, 0.0f));
    if (distance >= min_range && distance <= max_range)
    {
      output->push_back(point);
    }
  }
  output->width = static_cast<std::uint32_t>(output->size());
  output->height = 1;
  output->is_dense = input->is_dense;
  return output;
}

std::vector<Eigen::Vector3d> ToEigenPoints(const CloudPtr& cloud)
{
  std::vector<Eigen::Vector3d> points;
  if (!cloud)
  {
    return points;
  }

  points.reserve(cloud->size());
  for (const auto& point : cloud->points)
  {
    points.emplace_back(point.x, point.y, point.z);
  }
  return points;
}

std::pair<Eigen::Vector3d, Eigen::Vector3d> ComputeBounds(const std::vector<Eigen::Vector3d>& points)
{
  Eigen::Vector3d min_xyz = Eigen::Vector3d::Constant(std::numeric_limits<double>::max());
  Eigen::Vector3d max_xyz = Eigen::Vector3d::Constant(std::numeric_limits<double>::lowest());
  for (const auto& point : points)
  {
    min_xyz = min_xyz.cwiseMin(point);
    max_xyz = max_xyz.cwiseMax(point);
  }
  return {min_xyz, max_xyz};
}

double NormalizeAngle(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

double YawFromMatrix(const Eigen::Matrix4d& pose)
{
  return std::atan2(pose(1, 0), pose(0, 0));
}

bool ParseKeyValueFile(const std::string& path, std::unordered_map<std::string, std::string>* values)
{
  if (values == nullptr)
  {
    return false;
  }

  std::ifstream input(path);
  if (!input.is_open())
  {
    return false;
  }

  values->clear();
  std::string line;
  while (std::getline(input, line))
  {
    const std::size_t pos = line.find('=');
    if (pos == std::string::npos)
    {
      continue;
    }
    (*values)[line.substr(0, pos)] = line.substr(pos + 1U);
  }
  return true;
}

bool LoadReferencePoses(const std::string& path, std::vector<TimedPose>* poses)
{
  if (poses == nullptr)
  {
    return false;
  }

  std::ifstream input(path);
  if (!input.is_open())
  {
    return false;
  }

  poses->clear();
  std::string line;
  std::getline(input, line);
  while (std::getline(input, line))
  {
    std::stringstream ss(line);
    std::string cell;
    std::vector<std::string> parts;
    while (std::getline(ss, cell, ','))
    {
      parts.push_back(cell);
    }
    if (parts.size() != 8U)
    {
      continue;
    }

    TimedPose pose;
    pose.stamp = std::stod(parts[0]);
    const double x = std::stod(parts[1]);
    const double y = std::stod(parts[2]);
    const double z = std::stod(parts[3]);
    const double qx = std::stod(parts[4]);
    const double qy = std::stod(parts[5]);
    const double qz = std::stod(parts[6]);
    const double qw = std::stod(parts[7]);

    Eigen::Quaterniond q(qw, qx, qy, qz);
    pose.pose.setIdentity();
    pose.pose.block<3, 3>(0, 0) = q.normalized().toRotationMatrix();
    pose.pose(0, 3) = x;
    pose.pose(1, 3) = y;
    pose.pose(2, 3) = z;
    poses->push_back(pose);
  }
  return !poses->empty();
}

bool LookupNearestPose(const std::vector<TimedPose>& poses, double stamp, double tolerance_sec, TimedPose* result)
{
  if (result == nullptr || poses.empty())
  {
    return false;
  }

  auto it = std::min_element(poses.begin(), poses.end(), [stamp](const TimedPose& lhs, const TimedPose& rhs) {
    return std::fabs(lhs.stamp - stamp) < std::fabs(rhs.stamp - stamp);
  });
  if (it == poses.end() || std::fabs(it->stamp - stamp) > tolerance_sec)
  {
    return false;
  }

  *result = *it;
  return true;
}

CloudPtr CropMapAroundPose(const CloudPtr& map, const Eigen::Matrix4d& pose, double radius)
{
  if (!map || radius <= 0.0)
  {
    return map;
  }

  CloudPtr cropped(new CloudT());
  const Eigen::Vector3d center = pose.block<3, 1>(0, 3);
  const double radius_sq = radius * radius;
  cropped->reserve(map->size());
  for (const auto& point : map->points)
  {
    const double dx = point.x - center.x();
    const double dy = point.y - center.y();
    const double dz = point.z - center.z();
    if ((dx * dx + dy * dy + dz * dz) <= radius_sq)
    {
      cropped->push_back(point);
    }
  }
  cropped->width = static_cast<std::uint32_t>(cropped->size());
  cropped->height = 1;
  cropped->is_dense = map->is_dense;
  return cropped;
}

ColorCloudPtr MakeOverlayCloud(const CloudPtr& map, const CloudPtr& aligned_scan)
{
  ColorCloudPtr overlay(new ColorCloudT());
  const std::size_t map_size = map ? map->size() : 0U;
  const std::size_t scan_size = aligned_scan ? aligned_scan->size() : 0U;
  overlay->reserve(map_size + scan_size);

  if (map)
  {
    for (const auto& point : map->points)
    {
      ColorPointT colored;
      colored.x = point.x;
      colored.y = point.y;
      colored.z = point.z;
      colored.r = 180;
      colored.g = 180;
      colored.b = 180;
      overlay->push_back(colored);
    }
  }

  if (aligned_scan)
  {
    for (const auto& point : aligned_scan->points)
    {
      ColorPointT colored;
      colored.x = point.x;
      colored.y = point.y;
      colored.z = point.z;
      colored.r = 255;
      colored.g = 32;
      colored.b = 32;
      overlay->push_back(colored);
    }
  }

  overlay->width = static_cast<std::uint32_t>(overlay->size());
  overlay->height = 1;
  overlay->is_dense = true;
  return overlay;
}

bool SaveSummary(const std::string& path,
                 double anchor_stamp,
                 const Eigen::Matrix4d& coarse_pose,
                 bool have_reference,
                 const TimedPose& reference_pose,
                 double coarse_translation_error,
                 double coarse_yaw_error_deg,
                 double coarse_elapsed_time_ms,
                 int coarse_best_score,
                 const RefinementResult& refine_result,
                 double refine_translation_error,
                 double refine_yaw_error_deg)
{
  std::ofstream output(path);
  if (!output.is_open())
  {
    return false;
  }

  output << "anchor_stamp,"
         << "coarse_x,coarse_y,coarse_z,coarse_yaw_deg,coarse_best_score,coarse_elapsed_time_ms,"
         << "refine_method,refine_converged,refine_fitness,refine_x,refine_y,refine_z,refine_yaw_deg,"
         << "refine_delta_translation_m,refine_delta_yaw_deg,"
         << "reference_stamp,reference_x,reference_y,reference_z,reference_yaw_deg,"
         << "coarse_translation_error_m,coarse_yaw_error_deg,"
         << "refine_translation_error_m,refine_yaw_error_deg\n";

  const double refine_delta_translation =
    (refine_result.pose.block<3, 1>(0, 3) - coarse_pose.block<3, 1>(0, 3)).norm();
  const double refine_delta_yaw_deg =
    NormalizeAngle(YawFromMatrix(refine_result.pose) - YawFromMatrix(coarse_pose)) * 180.0 / M_PI;

  output << std::fixed << std::setprecision(9)
         << anchor_stamp << ','
         << coarse_pose(0, 3) << ','
         << coarse_pose(1, 3) << ','
         << coarse_pose(2, 3) << ','
         << (YawFromMatrix(coarse_pose) * 180.0 / M_PI) << ','
         << coarse_best_score << ','
         << coarse_elapsed_time_ms << ','
         << refine_result.method << ','
         << (refine_result.converged ? 1 : 0) << ','
         << refine_result.fitness << ','
         << refine_result.pose(0, 3) << ','
         << refine_result.pose(1, 3) << ','
         << refine_result.pose(2, 3) << ','
         << (YawFromMatrix(refine_result.pose) * 180.0 / M_PI) << ','
         << refine_delta_translation << ','
         << refine_delta_yaw_deg << ',';

  if (have_reference)
  {
    output << reference_pose.stamp << ','
           << reference_pose.pose(0, 3) << ','
           << reference_pose.pose(1, 3) << ','
           << reference_pose.pose(2, 3) << ','
           << (YawFromMatrix(reference_pose.pose) * 180.0 / M_PI) << ','
           << coarse_translation_error << ','
           << coarse_yaw_error_deg << ','
           << refine_translation_error << ','
           << refine_yaw_error_deg << '\n';
  }
  else
  {
    output << ",,,,,,,,,\n";
  }

  return true;
}

RefinementResult RunRefinement(const CloudPtr& source_scan,
                               const CloudPtr& full_map,
                               const Eigen::Matrix4d& coarse_pose,
                               const std::string& method,
                               double crop_radius,
                               double max_correspondence_distance,
                               int max_iterations,
                               double transformation_epsilon,
                               double euclidean_fitness_epsilon,
                               double ndt_resolution,
                               double ndt_step_size)
{
  RefinementResult result;
  result.method = method;
  result.pose = coarse_pose;
  result.aligned_scan.reset(new CloudT());
  result.target_map = CropMapAroundPose(full_map, coarse_pose, crop_radius);
  if (!source_scan || !result.target_map || source_scan->empty() || result.target_map->empty())
  {
    return result;
  }

  if (method == "icp")
  {
    pcl::IterativeClosestPoint<PointT, PointT> icp;
    icp.setInputSource(source_scan);
    icp.setInputTarget(result.target_map);
    icp.setMaxCorrespondenceDistance(max_correspondence_distance);
    icp.setMaximumIterations(max_iterations);
    icp.setTransformationEpsilon(transformation_epsilon);
    icp.setEuclideanFitnessEpsilon(euclidean_fitness_epsilon);
    icp.align(*result.aligned_scan, coarse_pose.cast<float>());
    result.converged = icp.hasConverged();
    result.fitness = icp.getFitnessScore();
    if (result.converged)
    {
      result.pose = icp.getFinalTransformation().cast<double>();
    }
  }
  else if (method == "ndt")
  {
    pcl::NormalDistributionsTransform<PointT, PointT> ndt;
    ndt.setInputSource(source_scan);
    ndt.setInputTarget(result.target_map);
    ndt.setResolution(ndt_resolution);
    ndt.setStepSize(ndt_step_size);
    ndt.setMaximumIterations(max_iterations);
    ndt.setTransformationEpsilon(transformation_epsilon);
    ndt.setEuclideanFitnessEpsilon(euclidean_fitness_epsilon);
    ndt.align(*result.aligned_scan, coarse_pose.cast<float>());
    result.converged = ndt.hasConverged();
    result.fitness = ndt.getFitnessScore();
    if (result.converged)
    {
      result.pose = ndt.getFinalTransformation().cast<double>();
    }
  }
  else
  {
    pcl::GeneralizedIterativeClosestPoint<PointT, PointT> gicp;
    gicp.setInputSource(source_scan);
    gicp.setInputTarget(result.target_map);
    gicp.setMaxCorrespondenceDistance(max_correspondence_distance);
    gicp.setMaximumIterations(max_iterations);
    gicp.setTransformationEpsilon(transformation_epsilon);
    gicp.setEuclideanFitnessEpsilon(euclidean_fitness_epsilon);
    gicp.align(*result.aligned_scan, coarse_pose.cast<float>());
    result.converged = gicp.hasConverged();
    result.fitness = gicp.getFitnessScore();
    if (result.converged)
    {
      result.pose = gicp.getFinalTransformation().cast<double>();
    }
  }

  if (!result.converged)
  {
    pcl::transformPointCloud(*source_scan, *result.aligned_scan, coarse_pose.cast<float>());
  }
  return result;
}

}  // namespace

int main(int argc, char** argv)
{
  ros::init(argc, argv, "bbs3d_cpu_offline");
  ros::NodeHandle nh("~");

  std::string map_path;
  std::string scan_path;
  std::string source_meta_path;
  std::string reference_pose_csv;
  std::string output_aligned_scan_path;
  std::string output_overlay_path;
  std::string output_summary_path;
  nh.param<std::string>("map_path", map_path, "/home/qishi/catkin_ws/src/FAST_LIO/PCD/scans.pcd");
  nh.param<std::string>("scan_path", scan_path, "");
  nh.param<std::string>("source_meta_path", source_meta_path, "");
  nh.param<std::string>("reference_pose_csv", reference_pose_csv, "/home/qishi/catkin_ws/src/FAST_LIO/Log/fast_lio_odom.csv");
  nh.param<std::string>("output_aligned_scan_path", output_aligned_scan_path, "");
  nh.param<std::string>("output_overlay_path", output_overlay_path, "");
  nh.param<std::string>("output_summary_path", output_summary_path, "");

  double min_level_res = 1.0;
  int max_level = 6;
  int num_threads = 4;
  int timeout_msec = 0;
  double score_threshold_percentage = 0.9;
  double min_scan_range = 0.0;
  double max_scan_range = 100.0;
  double search_padding_xy = 0.0;
  double search_padding_z = 0.0;
  float map_leaf_size = 0.5f;
  float scan_leaf_size = 0.5f;
  double min_roll = -0.02;
  double max_roll = 0.02;
  double min_pitch = -0.02;
  double max_pitch = 0.02;
  double min_yaw = 0.0;
  double max_yaw = 2.0 * M_PI;
  double reference_pose_tolerance_sec = 0.2;
  double overlay_crop_radius_m = 60.0;
  std::string refinement_method = "gicp";
  double refine_crop_radius_m = 40.0;
  double refine_max_correspondence_distance = 2.0;
  int refine_max_iterations = 50;
  double refine_transformation_epsilon = 1e-3;
  double refine_euclidean_fitness_epsilon = 1e-3;
  double refine_ndt_resolution = 2.0;
  double refine_ndt_step_size = 0.2;

  nh.param("min_level_res", min_level_res, min_level_res);
  nh.param("max_level", max_level, max_level);
  nh.param("num_threads", num_threads, num_threads);
  nh.param("timeout_msec", timeout_msec, timeout_msec);
  nh.param("score_threshold_percentage", score_threshold_percentage, score_threshold_percentage);
  nh.param("min_scan_range", min_scan_range, min_scan_range);
  nh.param("max_scan_range", max_scan_range, max_scan_range);
  nh.param("search_padding_xy", search_padding_xy, search_padding_xy);
  nh.param("search_padding_z", search_padding_z, search_padding_z);
  nh.param("map_leaf_size", map_leaf_size, map_leaf_size);
  nh.param("scan_leaf_size", scan_leaf_size, scan_leaf_size);
  nh.param("min_roll", min_roll, min_roll);
  nh.param("max_roll", max_roll, max_roll);
  nh.param("min_pitch", min_pitch, min_pitch);
  nh.param("max_pitch", max_pitch, max_pitch);
  nh.param("min_yaw", min_yaw, min_yaw);
  nh.param("max_yaw", max_yaw, max_yaw);
  nh.param("reference_pose_tolerance_sec", reference_pose_tolerance_sec, reference_pose_tolerance_sec);
  nh.param("overlay_crop_radius_m", overlay_crop_radius_m, overlay_crop_radius_m);
  nh.param<std::string>("refinement_method", refinement_method, refinement_method);
  nh.param("refine_crop_radius_m", refine_crop_radius_m, refine_crop_radius_m);
  nh.param("refine_max_correspondence_distance", refine_max_correspondence_distance, refine_max_correspondence_distance);
  nh.param("refine_max_iterations", refine_max_iterations, refine_max_iterations);
  nh.param("refine_transformation_epsilon", refine_transformation_epsilon, refine_transformation_epsilon);
  nh.param("refine_euclidean_fitness_epsilon", refine_euclidean_fitness_epsilon, refine_euclidean_fitness_epsilon);
  nh.param("refine_ndt_resolution", refine_ndt_resolution, refine_ndt_resolution);
  nh.param("refine_ndt_step_size", refine_ndt_step_size, refine_ndt_step_size);
  if (refinement_method != "icp" && refinement_method != "gicp" && refinement_method != "ndt")
  {
    ROS_ERROR_STREAM("Unsupported refinement_method: " << refinement_method << ". Expected 'icp', 'gicp', or 'ndt'.");
    return 1;
  }

  if (scan_path.empty())
  {
    ROS_ERROR("~scan_path is required.");
    return 1;
  }

  CloudPtr raw_map(new CloudT());
  CloudPtr raw_scan(new CloudT());
  if (!LoadMapCloud(map_path, raw_map) || !LoadPcdFile(scan_path, raw_scan))
  {
    return 1;
  }

  CloudPtr filtered_map(new CloudT());
  CloudPtr filtered_scan(new CloudT());
  DownsampleApprox(raw_map, map_leaf_size, filtered_map);
  CloudPtr cropped_scan = CropScanRange(raw_scan, min_scan_range, max_scan_range);
  DownsampleVoxel(cropped_scan, scan_leaf_size, filtered_scan);

  if (filtered_map->empty() || filtered_scan->empty())
  {
    ROS_ERROR_STREAM("Input cloud became empty after filtering. map_points=" << filtered_map->size()
                     << " scan_points=" << filtered_scan->size());
    return 1;
  }

  std::vector<Eigen::Vector3d> map_points = ToEigenPoints(filtered_map);
  std::vector<Eigen::Vector3d> scan_points = ToEigenPoints(filtered_scan);

  auto search_bounds = ComputeBounds(map_points);
  search_bounds.first.x() -= search_padding_xy;
  search_bounds.first.y() -= search_padding_xy;
  search_bounds.first.z() -= search_padding_z;
  search_bounds.second.x() += search_padding_xy;
  search_bounds.second.y() += search_padding_xy;
  search_bounds.second.z() += search_padding_z;

  cpu::BBS3D bbs3d;
  bbs3d.set_num_threads(num_threads);
  bbs3d.set_score_threshold_percentage(score_threshold_percentage);
  bbs3d.set_tar_points(map_points, min_level_res, max_level);
  bbs3d.set_trans_search_range(search_bounds.first, search_bounds.second);
  bbs3d.set_angular_search_range(
    Eigen::Vector3d(min_roll, min_pitch, min_yaw),
    Eigen::Vector3d(max_roll, max_pitch, max_yaw));
  bbs3d.set_src_points(scan_points);

  if (timeout_msec > 0)
  {
    bbs3d.enable_timeout();
    bbs3d.set_timeout_duration_in_msec(timeout_msec);
  }

  ROS_INFO_STREAM("Loaded map points: " << raw_map->size() << " -> " << filtered_map->size());
  ROS_INFO_STREAM("Loaded scan points: " << raw_scan->size() << " -> " << filtered_scan->size());
  ROS_INFO_STREAM("Search range x:[" << search_bounds.first.x() << ", " << search_bounds.second.x()
                  << "] y:[" << search_bounds.first.y() << ", " << search_bounds.second.y()
                  << "] z:[" << search_bounds.first.z() << ", " << search_bounds.second.z() << "]");

  bbs3d.localize();

  ROS_INFO_STREAM("Localization elapsed time [ms]: " << bbs3d.get_elapsed_time());
  ROS_INFO_STREAM("Localization best score: " << bbs3d.get_best_score());

  if (!bbs3d.has_localized())
  {
    ROS_ERROR_STREAM("Localization failed. timed_out=" << (bbs3d.has_timed_out() ? "true" : "false"));
    return 2;
  }

  const Eigen::Matrix4d coarse_pose = bbs3d.get_global_pose();
  ROS_INFO_STREAM("Estimated coarse pose:\n" << coarse_pose);

  double anchor_stamp = std::numeric_limits<double>::quiet_NaN();
  if (!source_meta_path.empty())
  {
    std::unordered_map<std::string, std::string> meta;
    if (ParseKeyValueFile(source_meta_path, &meta))
    {
      auto it = meta.find("anchor_stamp");
      if (it != meta.end())
      {
        anchor_stamp = std::stod(it->second);
      }
    }
  }

  TimedPose reference_pose;
  bool have_reference = false;
  double coarse_translation_error = std::numeric_limits<double>::quiet_NaN();
  double coarse_yaw_error_deg = std::numeric_limits<double>::quiet_NaN();
  if (!reference_pose_csv.empty() && std::isfinite(anchor_stamp))
  {
    std::vector<TimedPose> reference_poses;
    if (LoadReferencePoses(reference_pose_csv, &reference_poses) &&
        LookupNearestPose(reference_poses, anchor_stamp, reference_pose_tolerance_sec, &reference_pose))
    {
      have_reference = true;
      coarse_translation_error = (coarse_pose.block<3, 1>(0, 3) - reference_pose.pose.block<3, 1>(0, 3)).norm();
      coarse_yaw_error_deg = NormalizeAngle(YawFromMatrix(coarse_pose) - YawFromMatrix(reference_pose.pose)) * 180.0 / M_PI;
      ROS_INFO_STREAM("Reference stamp: " << reference_pose.stamp
                      << " coarse_translation_error[m]=" << coarse_translation_error
                      << " coarse_yaw_error[deg]=" << coarse_yaw_error_deg);
    }
    else
    {
      ROS_WARN_STREAM("Could not find a reference pose near anchor stamp " << anchor_stamp);
    }
  }

  CloudPtr aligned_scan(new CloudT());
  pcl::transformPointCloud(*filtered_scan, *aligned_scan, coarse_pose.cast<float>());
  if (!output_aligned_scan_path.empty())
  {
    if (pcl::io::savePCDFileBinary(output_aligned_scan_path, *aligned_scan) != 0)
    {
      ROS_WARN_STREAM("Failed to save aligned scan to: " << output_aligned_scan_path);
    }
    else
    {
      ROS_INFO_STREAM("Saved aligned scan to: " << output_aligned_scan_path);
    }
  }

  RefinementResult refine_result = RunRefinement(filtered_scan,
                                                 filtered_map,
                                                 coarse_pose,
                                                 refinement_method,
                                                 refine_crop_radius_m,
                                                 refine_max_correspondence_distance,
                                                 refine_max_iterations,
                                                 refine_transformation_epsilon,
                                                 refine_euclidean_fitness_epsilon,
                                                 refine_ndt_resolution,
                                                 refine_ndt_step_size);
  ROS_INFO_STREAM("Refinement (" << refinement_method << "): converged="
                  << (refine_result.converged ? "true" : "false")
                  << " fitness=" << refine_result.fitness);

  double refine_translation_error = std::numeric_limits<double>::quiet_NaN();
  double refine_yaw_error_deg = std::numeric_limits<double>::quiet_NaN();
  if (have_reference)
  {
    refine_translation_error =
      (refine_result.pose.block<3, 1>(0, 3) - reference_pose.pose.block<3, 1>(0, 3)).norm();
    refine_yaw_error_deg =
      NormalizeAngle(YawFromMatrix(refine_result.pose) - YawFromMatrix(reference_pose.pose)) * 180.0 / M_PI;
    ROS_INFO_STREAM("Refinement reference error: translation[m]=" << refine_translation_error
                    << " yaw[deg]=" << refine_yaw_error_deg);
  }

  if (!output_overlay_path.empty())
  {
    CloudPtr overlay_map = CropMapAroundPose(filtered_map, refine_result.pose, overlay_crop_radius_m);
    CloudPtr overlay_scan = refine_result.aligned_scan ? refine_result.aligned_scan : aligned_scan;
    ColorCloudPtr overlay = MakeOverlayCloud(overlay_map, overlay_scan);
    if (pcl::io::savePCDFileBinary(output_overlay_path, *overlay) != 0)
    {
      ROS_WARN_STREAM("Failed to save overlay cloud to: " << output_overlay_path);
    }
    else
    {
      ROS_INFO_STREAM("Saved overlay cloud to: " << output_overlay_path);
    }
  }

  if (!output_summary_path.empty())
  {
    if (!SaveSummary(output_summary_path,
                     anchor_stamp,
                     coarse_pose,
                     have_reference,
                     reference_pose,
                     coarse_translation_error,
                     coarse_yaw_error_deg,
                     bbs3d.get_elapsed_time(),
                     bbs3d.get_best_score(),
                     refine_result,
                     refine_translation_error,
                     refine_yaw_error_deg))
    {
      ROS_WARN_STREAM("Failed to save summary to: " << output_summary_path);
    }
    else
    {
      ROS_INFO_STREAM("Saved summary to: " << output_summary_path);
    }
  }

  return 0;
}
