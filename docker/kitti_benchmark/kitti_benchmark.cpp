// KITTI 10 m benchmark (Table I of the paper) for KISS-Matcher and an FPFH + TEASER++ baseline.
//
// Refine given poses with G-ICP (ground truth):
//   kitti_benchmark gt <initial transforms.txt> <scan root> <out.txt>
//
// Register pairs with one or more methods:
//   kitti_benchmark run <pairs.txt> <scan root> <out folder> <method,...> [threads]
//
// Methods:
//   kiss_<gs|raw>_<quatro|so3>[_noratio]
//   teaser_<gs|raw>_<quatro|so3>
//   gicp_after_kiss (needs kiss_gs_quatro before it), gicp_identity
// gs = ground removed with Patchwork ("geometric suppression"), raw = the scan as it is.
//
// Line of pairs.txt: seq source target
// Line of an output file: seq source target r00 r01 r02 t0 r10 ... t2 seconds inliers
//
// No error is computed here: evaluate.py does that, so the methods never see the ground truth.
#include <chrono>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

// clang-format off
// First: KISS-Matcher defines NOT_ASSIGNED as a macro, which is a constant of Patchwork.
#include "patchwork/patchwork.hpp"
// clang-format on

#include <kiss_matcher/KISSMatcher.hpp>
#include <omp.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/registration/gicp.h>
#include <tbb/global_control.h>
#include <teaser/registration.h>

#include "quatro/fpfh.h"
#include "quatro/matcher.h"

namespace {
using Vec   = std::vector<Eigen::Vector3f>;
using Cld   = pcl::PointCloud<pcl::PointXYZ>;
using Clock = std::chrono::steady_clock;

constexpr float kVoxel = 0.3F;

struct Result {
  Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
  double seconds    = 0.0;
  size_t inliers    = 0;
};

double since(const Clock::time_point &t0) {
  return std::chrono::duration<double>(Clock::now() - t0).count();
}

Vec readBin(const std::string &file) {
  std::ifstream in(file, std::ios::binary | std::ios::ate);
  if (!in) throw std::runtime_error("cannot open " + file);
  const size_t n = static_cast<size_t>(in.tellg()) / (4 * sizeof(float));
  std::vector<float> raw(4 * n);
  in.seekg(0);
  in.read(reinterpret_cast<char *>(raw.data()),
          static_cast<std::streamsize>(raw.size() * sizeof(float)));
  Vec pts;
  pts.reserve(n);
  for (size_t i = 0; i < n; ++i) {
    const Eigen::Vector3f p(raw[4 * i], raw[4 * i + 1], raw[4 * i + 2]);
    if (p.allFinite()) pts.push_back(p);
  }
  return pts;
}

Cld::Ptr toPcl(const Vec &v) {
  Cld::Ptr c(new Cld);
  c->reserve(v.size());
  for (const auto &p : v) c->push_back(pcl::PointXYZ(p.x(), p.y(), p.z()));
  return c;
}

Vec toVec(const Cld &c) {
  Vec v;
  v.reserve(c.size());
  for (const auto &p : c.points) v.emplace_back(p.x, p.y, p.z);
  return v;
}

// Ground removal with the authors' Patchwork, parameters of its config/velodyne64.yaml.
class GroundFilter {
 public:
  GroundFilter() {
    rclcpp::NodeOptions opt;
    opt.parameter_overrides({{"sensor_height", 1.723},
                             {"sensor_model", "HDL-64E"},
                             {"ATAT.ATAT_ON", false},  // the KITTI sensor height is known
                             {"th_seeds", 0.5},
                             {"th_dist", 0.125},
                             {"min_r", 2.7},
                             {"uprightness_thr", 0.707},
                             {"using_global_elevation", false},
                             {"visualize", false}});
    node_      = std::make_shared<rclcpp::Node>("kitti_benchmark", opt);
    patchwork_ = std::make_unique<PatchWork<pcl::PointXYZ>>(node_.get());
  }
  Vec operator()(const Vec &in) {
    Cld ground;
    Cld rest;
    patchwork_->estimate_ground(*toPcl(in), ground, rest);
    return toVec(rest);
  }

 private:
  std::shared_ptr<rclcpp::Node> node_;
  std::unique_ptr<PatchWork<pcl::PointXYZ>> patchwork_;
};

Result runKiss(const Vec &src, const Vec &tgt, const kiss_matcher::KISSMatcherConfig &cfg) {
  Result r;
  const auto t0 = Clock::now();
  kiss_matcher::KISSMatcher matcher(cfg);
  const auto sol        = matcher.estimate(src, tgt);
  r.seconds             = since(t0);
  r.T.block<3, 3>(0, 0) = sol.rotation;
  r.T.block<3, 1>(0, 3) = sol.translation;
  r.inliers             = matcher.getNumFinalInliers();
  return r;
}

teaser::PointCloud toTeaser(const Vec &v) {
  teaser::PointCloud c;
  c.reserve(v.size());
  for (const auto &p : v) c.push_back({p.x(), p.y(), p.z()});
  return c;
}

// PCL FPFH (OpenMP) + matcher of cpp/examples + TEASER++ (maximum clique).
Result runTeaser(const Vec &src, const Vec &tgt, const bool quatro) {
  Result r;
  const auto t0        = Clock::now();
  teaser::PointCloud s = toTeaser(kiss_matcher::VoxelgridSampling(src, kVoxel));
  teaser::PointCloud t = toTeaser(kiss_matcher::VoxelgridSampling(tgt, kVoxel));
  teaser::FPFHEstimation fpfh_s;
  teaser::FPFHEstimation fpfh_t;
  const auto fs = fpfh_s.computeFPFHFeatures(s, 3.0 * kVoxel, 5.0 * kVoxel);
  const auto ft = fpfh_t.computeFPFHFeatures(t, 3.0 * kVoxel, 5.0 * kVoxel);
  teaser::Matcher matcher;
  const auto corr = matcher.calculateCorrespondences(s, t, *fs, *ft, true, true, true, 0.95F);
  if (corr.size() >= 3) {
    Eigen::Matrix<double, 3, Eigen::Dynamic> a(3, corr.size());
    Eigen::Matrix<double, 3, Eigen::Dynamic> b(3, corr.size());
    for (size_t i = 0; i < corr.size(); ++i) {
      const auto &p = s[corr[i].first];
      const auto &q = t[corr[i].second];
      a.col(i) << p.x, p.y, p.z;
      b.col(i) << q.x, q.y, q.z;
    }
    teaser::RobustRegistrationSolver::Params prm;
    prm.noise_bound             = kVoxel;
    prm.cbar2                   = 1;
    prm.estimate_scaling        = false;
    prm.rotation_max_iterations = 100;
    prm.rotation_gnc_factor     = 1.4;
    prm.rotation_cost_threshold = 0.0002;
    prm.rotation_estimation_algorithm =
        quatro ? teaser::RobustRegistrationSolver::ROTATION_ESTIMATION_ALGORITHM::QUATRO
               : teaser::RobustRegistrationSolver::ROTATION_ESTIMATION_ALGORITHM::GNC_TLS;
    teaser::RobustRegistrationSolver solver(prm);
    solver.solve(a, b);
    const auto sol        = solver.getSolution();
    r.T.block<3, 3>(0, 0) = sol.rotation;
    r.T.block<3, 1>(0, 3) = sol.translation;
    r.inliers             = solver.getTranslationInliers().size();
  }
  r.seconds = since(t0);
  return r;
}

// PCL G-ICP on the voxelized raw scans, from an initial guess.
Result runGicp(const Vec &src, const Vec &tgt, const Eigen::Matrix4d &guess) {
  Result r;
  const auto t0 = Clock::now();
  pcl::GeneralizedIterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> icp;
  icp.setInputSource(toPcl(kiss_matcher::VoxelgridSampling(src, kVoxel)));
  icp.setInputTarget(toPcl(kiss_matcher::VoxelgridSampling(tgt, kVoxel)));
  icp.setMaxCorrespondenceDistance(1.0);
  icp.setMaximumIterations(100);
  icp.setTransformationEpsilon(1e-4);
  icp.setRotationEpsilon(1e-4);
  Cld out;
  icp.align(out, guess.cast<float>());
  r.T       = icp.getFinalTransformation().cast<double>();
  r.inliers = icp.hasConverged() ? 1 : 0;
  r.seconds = since(t0);
  return r;
}

void write(std::ofstream &out, const std::string &key, const Result &r) {
  out << key;
  char buf[32];
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 4; ++j) {
      std::snprintf(buf, sizeof(buf), " %.9g", r.T(i, j));
      out << buf;
    }
  }
  std::snprintf(buf, sizeof(buf), " %.5f %zu\n", r.seconds, r.inliers);
  out << buf << std::flush;
}

std::string scan(const std::string &root, const std::string &seq, const int k) {
  char name[32];
  std::snprintf(name, sizeof(name), "%06d.bin", k);
  return root + "/" + seq + "/" + name;
}
}  // namespace

int main(int argc, char **argv) {
  const std::vector<std::string> arg(argv + 1, argv + argc);
  if (arg.size() < 4 || (arg[0] != "gt" && arg.size() < 5)) {
    std::cerr << "usage: see the header of kitti_benchmark.cpp\n";
    return 2;
  }
  std::ifstream list(arg[1]);
  std::string line;
  if (arg[0] == "gt") {
    omp_set_num_threads(1);
    std::ofstream out(arg[3]);
    while (std::getline(list, line)) {
      std::istringstream is(line);
      std::string seq;
      int i = 0;
      int j = 0;
      is >> seq >> i >> j;
      Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
      for (int a = 0; a < 3; ++a)
        for (int b = 0; b < 4; ++b) is >> T(a, b);
      const std::string key = seq + " " + std::to_string(i) + " " + std::to_string(j);
      write(out, key, runGicp(readBin(scan(arg[2], seq, i)), readBin(scan(arg[2], seq, j)), T));
    }
    return 0;
  }

  const int threads = arg.size() > 5 ? std::stoi(arg[5]) : 2;
  omp_set_num_threads(threads);
  const tbb::global_control limit(tbb::global_control::max_allowed_parallelism, threads);
  rclcpp::init(0, nullptr);
  GroundFilter filter;
  std::filesystem::create_directories(arg[3]);

  std::vector<std::string> methods;
  std::istringstream ms(arg[4]);
  for (std::string m; std::getline(ms, m, ',');) methods.push_back(m);
  std::vector<std::ofstream> files;
  for (const auto &m : methods) files.emplace_back(arg[3] + "/" + m + ".txt");

  int count = 0;
  while (std::getline(list, line)) {
    std::istringstream is(line);
    std::string seq;
    int i = 0;
    int j = 0;
    is >> seq >> i >> j;
    const std::string key = seq + " " + std::to_string(i) + " " + std::to_string(j);
    const Vec src         = readBin(scan(arg[2], seq, i));
    const Vec tgt         = readBin(scan(arg[2], seq, j));
    const Vec src_ng      = filter(src);
    const Vec tgt_ng      = filter(tgt);
    Result kiss;  // last result of kiss_gs_quatro, start of gicp_after_kiss
    for (size_t k = 0; k < methods.size(); ++k) {
      const std::string &m = methods[k];
      Result r;
      if (m == "gicp_after_kiss") {
        r = runGicp(src, tgt, kiss.T);
      } else if (m == "gicp_identity") {
        r = runGicp(src, tgt, Eigen::Matrix4d::Identity());
      } else {
        const bool gs     = m.find("_gs_") != std::string::npos;
        const bool quatro = m.find("_quatro") != std::string::npos;
        const Vec &a      = gs ? src_ng : src;
        const Vec &b      = gs ? tgt_ng : tgt;
        if (m.rfind("teaser_", 0) == 0) {
          r = runTeaser(a, b, quatro);
        } else {
          // Defaults of the library: normal radius 3.0 v, FPFH radius 5.0 v.
          kiss_matcher::KISSMatcherConfig cfg(kVoxel, true, quatro);
          // cpp/examples/src/run_kiss_matcher.cc recommends this for single scans (faster).
          if (m.find("_noratio") != std::string::npos) cfg.use_ratio_test_ = false;
          r = runKiss(a, b, cfg);
          if (m == "kiss_gs_quatro") kiss = r;
        }
      }
      write(files[k], key, r);
    }
    if (++count % 50 == 0) std::cerr << "[benchmark] " << count << " pairs\n";
  }
  rclcpp::shutdown();
  return 0;
}
