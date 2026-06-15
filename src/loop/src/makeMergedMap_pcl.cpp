#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>

namespace fs = std::filesystem;

using PointXYZI = pcl::PointXYZRGB;
using PointXYZ = pcl::PointXYZ;
using PointXYZRGB = pcl::PointXYZRGB;

fs::path cwd, data_dir, scan_dir;
int start_idx = 0;
// int end_idx = 1088; // exclusive
bool near_remove = true;
double near_thres = 2.0;
bool use_voxel = false;
double voxel_size = 0.2;

std::vector<Eigen::Matrix4d> LoadPoses(const std::string &txt_path) {
  std::vector<Eigen::Matrix4d> poses;
  std::ifstream ifs(txt_path);
  if (!ifs.is_open()) {
    std::cerr << "Failed to open poses file: " << txt_path << std::endl;
    return poses;
  }
  std::string line;
  while (std::getline(ifs, line)) {
    if (line.empty())
      continue;
    std::istringstream iss(line);
    std::vector<double> vals;
    double v;
    while (iss >> v)
      vals.push_back(v);
    if (vals.size() != 12)
      continue;
    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 4; ++c) {
        T(r, c) = vals[r * 4 + c];
      }
    }
    poses.push_back(T);
  }
  return poses;
}

int main(int argc, char **argv) {
  // Configuration (similar to original Python)
  cwd = fs::current_path();
  data_dir = "/home/tx/slam_ros2/test_fast_livo2/src/loop/data";
  fs::create_directories(data_dir);
  scan_dir = data_dir / "Scans";

  // if (argc >= 3) {
  //   start_idx = std::atoi(argv[1]);
  //   end_idx = std::atoi(argv[2]);
  // }

  // load poses
  std::string poses_path = (data_dir / "optimized_poses.txt").string();
  auto poses = LoadPoses(poses_path);
  if (poses.empty()) {
    std::cerr << "Warning: no poses loaded from " << poses_path << std::endl;
  }

  // collect scan files
  std::vector<fs::path> scan_files;
  if (fs::exists(scan_dir) && fs::is_directory(scan_dir)) {
    for (auto &entry : fs::directory_iterator(scan_dir)) {
      if (entry.is_regular_file())
        scan_files.push_back(entry.path());
    }
    std::sort(scan_files.begin(), scan_files.end());
  } else {
    std::cerr << "Scan directory does not exist: " << scan_dir.string()
              << std::endl;
    return 1;
  }
  std::cout << "scan_files count: " << scan_files.size() << std::endl;
  pcl::PointCloud<PointXYZI>::Ptr merged(new pcl::PointCloud<PointXYZI>());

  for (int idx = 0; idx < (int)scan_files.size(); ++idx) {
    std::cout << "Processing scan " << idx << std::endl;
    std::string scan_path = scan_files[idx].string();

    // First try to load as PointXYZI
    pcl::PointCloud<PointXYZI>::Ptr cloud_i(new pcl::PointCloud<PointXYZI>());
    if (pcl::io::loadPCDFile<PointXYZI>(scan_path, *cloud_i) == 0) {
      std::cout << "cloud_i: " << cloud_i->points.size() << std::endl;
      // loaded as XYZI
      for (const auto &p : cloud_i->points) {
        double d = std::sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
        if (near_remove && d <= near_thres)
          continue;
        Eigen::Vector4d ph(p.x, p.y, p.z, 1.0);
        Eigen::Vector3d pw;
        if (idx < (int)poses.size()) {
          pw = (poses[idx] * ph).head<3>();
        } else {
          pw = ph.head<3>();
        }
        PointXYZI outp;
        outp.x = static_cast<float>(pw.x());
        outp.y = static_cast<float>(pw.y());
        outp.z = static_cast<float>(pw.z());
        // outp.intensity = p.intensity;
        outp.r = p.r;
        outp.g = p.g;
        outp.b = p.b;
        merged->points.push_back(outp);
      }
    } else {
      // try PointXYZ (no intensity)
      pcl::PointCloud<PointXYZRGB>::Ptr merged_rgb(
          new pcl::PointCloud<PointXYZRGB>());
      std::cout << "Failed to load as PointXYZI, trying PointXYZ..."
                << std::endl;
      pcl::PointCloud<PointXYZ>::Ptr cloud_xyz(new pcl::PointCloud<PointXYZ>());
      if (pcl::io::loadPCDFile<PointXYZ>(scan_path, *cloud_xyz) == 0) {
        for (const auto &p : cloud_xyz->points) {
          double d = std::sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
          if (near_remove && d <= near_thres)
            continue;
          Eigen::Vector4d ph(p.x, p.y, p.z, 1.0);
          Eigen::Vector3d pw;
          if (idx < (int)poses.size()) {
            pw = (poses[idx] * ph).head<3>();
          } else {
            pw = ph.head<3>();
          }
          PointXYZRGB outp;
          outp.x = static_cast<float>(pw.x());
          outp.y = static_cast<float>(pw.y());
          outp.z = static_cast<float>(pw.z());
          outp.r = 255;
          outp.g = 165;
          outp.b = 0; // orange
          merged_rgb->points.push_back(outp);
        }
      } else {
        std::cerr << "Failed to read point cloud: " << scan_path << std::endl;
        continue;
      }
    }
  }

  merged->width = merged->points.size();
  merged->height = 1;
  merged->is_dense = false;

  std::cout << "Total points: " << merged->points.size() << std::endl;

  // optional voxel downsample
  if (use_voxel && merged->points.size() > 0) {
    pcl::VoxelGrid<PointXYZI> sor;
    sor.setInputCloud(merged);
    sor.setLeafSize(static_cast<float>(voxel_size),
                    static_cast<float>(voxel_size),
                    static_cast<float>(voxel_size));
    pcl::PointCloud<PointXYZI>::Ptr filtered(new pcl::PointCloud<PointXYZI>());
    sor.filter(*filtered);
    merged.swap(filtered);
  }

  std::string out_path = "scans.pcd";
  if (pcl::io::savePCDFileBinary(out_path, *merged) == 0) {
    std::cout << "Saved: " << out_path << std::endl;
  } else {
    std::cerr << "Failed to save: " << out_path << std::endl;
  }

  return 0;
}
