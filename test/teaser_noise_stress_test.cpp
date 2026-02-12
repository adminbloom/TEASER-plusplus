/**
 * TEASER++ Noise Tolerance Stress Test
 *
 * Systematically tests how much noise TEASER++ can handle before
 * registration quality degrades. Tests with increasing noise levels
 * and reports the noise threshold where accuracy drops.
 *
 * Copyright (c) 2026 Bloom Technologies
 */

#define _USE_MATH_DEFINES
#include <iostream>
#include <iomanip>
#include <random>
#include <chrono>
#include <cmath>
#include <vector>
#include <algorithm>
#include <numeric>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "teaser/registration.h"

// ============================================================================
// Helpers (same as registration test)
// ============================================================================

static Eigen::Matrix3d randomRotation(std::mt19937& rng) {
  std::uniform_real_distribution<double> angle_dist(0.0, 2.0 * M_PI);
  double yaw   = angle_dist(rng);
  double pitch  = angle_dist(rng) * 0.5;
  double roll   = angle_dist(rng);
  Eigen::AngleAxisd r1(yaw,   Eigen::Vector3d::UnitZ());
  Eigen::AngleAxisd r2(pitch, Eigen::Vector3d::UnitY());
  Eigen::AngleAxisd r3(roll,  Eigen::Vector3d::UnitX());
  return (r1 * r2 * r3).toRotationMatrix();
}

static Eigen::Vector3d randomTranslation(std::mt19937& rng, double range = 10.0) {
  std::uniform_real_distribution<double> dist(-range, range);
  return Eigen::Vector3d(dist(rng), dist(rng), dist(rng));
}

static Eigen::Matrix<double, 3, Eigen::Dynamic>
generateRandomCloud(std::mt19937& rng, int N, double spread = 50.0) {
  std::uniform_real_distribution<double> dist(-spread, spread);
  Eigen::Matrix<double, 3, Eigen::Dynamic> cloud(3, N);
  for (int i = 0; i < N; ++i) {
    cloud(0, i) = dist(rng);
    cloud(1, i) = dist(rng);
    cloud(2, i) = dist(rng);
  }
  return cloud;
}

static void addGaussianNoise(Eigen::Matrix<double, 3, Eigen::Dynamic>& cloud,
                             std::mt19937& rng, double sigma) {
  std::normal_distribution<double> noise(0.0, sigma);
  for (int i = 0; i < cloud.cols(); ++i) {
    cloud(0, i) += noise(rng);
    cloud(1, i) += noise(rng);
    cloud(2, i) += noise(rng);
  }
}

static void addOutliers(Eigen::Matrix<double, 3, Eigen::Dynamic>& cloud,
                        std::mt19937& rng, int num_outliers, double range = 100.0) {
  std::uniform_real_distribution<double> dist(-range, range);
  std::uniform_int_distribution<int> idx_dist(0, static_cast<int>(cloud.cols()) - 1);
  for (int i = 0; i < num_outliers; ++i) {
    int idx = idx_dist(rng);
    cloud(0, idx) = dist(rng);
    cloud(1, idx) = dist(rng);
    cloud(2, idx) = dist(rng);
  }
}

static double rotationError(const Eigen::Matrix3d& R_est, const Eigen::Matrix3d& R_gt) {
  Eigen::Matrix3d R_diff = R_est.transpose() * R_gt;
  double trace = R_diff.trace();
  trace = std::min(3.0, std::max(-1.0, trace));
  return std::acos((trace - 1.0) / 2.0) * 180.0 / M_PI;
}

static double translationError(const Eigen::Vector3d& t_est, const Eigen::Vector3d& t_gt) {
  return (t_est - t_gt).norm();
}

// ============================================================================
// Run a batch of tests at a given noise level
// ============================================================================
struct NoiseTestResult {
  double noise_sigma;
  int num_runs;
  int num_passed;
  double avg_rot_err;
  double max_rot_err;
  double avg_trans_err;
  double max_trans_err;
  double avg_time_ms;
};

static NoiseTestResult testNoiseLevel(double noise_sigma, int N, int num_runs,
                                      int num_outliers, std::mt19937& master_rng) {
  NoiseTestResult result;
  result.noise_sigma = noise_sigma;
  result.num_runs = num_runs;
  result.num_passed = 0;
  result.avg_rot_err = 0;
  result.max_rot_err = 0;
  result.avg_trans_err = 0;
  result.max_trans_err = 0;
  result.avg_time_ms = 0;

  for (int run = 0; run < num_runs; ++run) {
    std::mt19937 rng(master_rng());

    Eigen::Matrix3d R_gt = randomRotation(rng);
    Eigen::Vector3d t_gt = randomTranslation(rng);
    auto src = generateRandomCloud(rng, N);

    Eigen::Matrix<double, 3, Eigen::Dynamic> dst = R_gt * src;
    dst.colwise() += t_gt;

    if (noise_sigma > 0) {
      addGaussianNoise(dst, rng, noise_sigma);
    }
    if (num_outliers > 0) {
      addOutliers(dst, rng, num_outliers);
    }

    // noise_bound should be ~3x the noise sigma for TEASER++ to work well
    double noise_bound = std::max(0.01, noise_sigma * 3.0);

    teaser::RobustRegistrationSolver::Params params;
    params.noise_bound = noise_bound;
    params.cbar2 = 1.0;
    params.estimate_scaling = false;
    params.rotation_estimation_algorithm =
        teaser::RobustRegistrationSolver::ROTATION_ESTIMATION_ALGORITHM::GNC_TLS;
    params.rotation_gnc_factor = 1.4;
    params.rotation_max_iterations = 100;
    params.rotation_cost_threshold = 1e-12;
    params.inlier_selection_mode =
        teaser::RobustRegistrationSolver::INLIER_SELECTION_MODE::PMC_EXACT;
    params.max_clique_time_limit = 10.0;

    teaser::RobustRegistrationSolver solver(params);

    auto t_start = std::chrono::high_resolution_clock::now();
    auto solution = solver.solve(src, dst);
    auto t_end = std::chrono::high_resolution_clock::now();
    double ms = std::chrono::duration<double, std::milli>(t_end - t_start).count();

    double rot_err = rotationError(solution.rotation, R_gt);
    double trans_err = translationError(solution.translation, t_gt);

    result.avg_rot_err += rot_err;
    result.max_rot_err = std::max(result.max_rot_err, rot_err);
    result.avg_trans_err += trans_err;
    result.max_trans_err = std::max(result.max_trans_err, trans_err);
    result.avg_time_ms += ms;

    // Pass: rotation < 5 deg, translation < noise_bound * 5
    double trans_threshold = std::max(0.5, noise_bound * 5.0);
    if (solution.valid && rot_err < 5.0 && trans_err < trans_threshold) {
      result.num_passed++;
    }
  }

  result.avg_rot_err /= num_runs;
  result.avg_trans_err /= num_runs;
  result.avg_time_ms /= num_runs;

  return result;
}

// ============================================================================
// Main
// ============================================================================
int main() {
  std::mt19937 master_rng(99999);
  const int NUM_RUNS = 10;

  // =========================================================================
  // TEST 1: Noise sweep — how much Gaussian noise can TEASER++ handle?
  // Points spread over [-50, 50] range, so noise is relative to that.
  // =========================================================================
  std::cout << "================================================================\n";
  std::cout << "  TEST 1: Noise Tolerance Sweep (N=50, no outliers)\n";
  std::cout << "  Points spread: [-50, 50], 10 runs per noise level\n";
  std::cout << "================================================================\n\n";

  std::vector<double> noise_levels = {0.0, 0.01, 0.05, 0.1, 0.2, 0.5, 1.0, 2.0, 5.0};

  std::cout << std::setw(12) << "Noise(σ)"
            << std::setw(10) << "Pass"
            << std::setw(14) << "Avg RotErr"
            << std::setw(14) << "Max RotErr"
            << std::setw(14) << "Avg TrErr"
            << std::setw(14) << "Max TrErr"
            << std::setw(12) << "Avg Time"
            << "\n";
  std::cout << std::string(90, '-') << "\n";

  for (double sigma : noise_levels) {
    auto r = testNoiseLevel(sigma, 50, NUM_RUNS, 0, master_rng);
    std::cout << std::setw(12) << std::fixed << std::setprecision(3) << r.noise_sigma
              << std::setw(7) << r.num_passed << "/" << r.num_runs
              << std::setw(12) << std::setprecision(4) << r.avg_rot_err << " deg"
              << std::setw(12) << std::setprecision(4) << r.max_rot_err << " deg"
              << std::setw(12) << std::setprecision(4) << r.avg_trans_err
              << std::setw(12) << std::setprecision(4) << r.max_trans_err
              << std::setw(10) << std::setprecision(1) << r.avg_time_ms << " ms"
              << "\n";
  }

  // =========================================================================
  // TEST 2: Noise + outliers combined
  // =========================================================================
  std::cout << "\n================================================================\n";
  std::cout << "  TEST 2: Noise + Outliers (N=50, 10 runs per config)\n";
  std::cout << "================================================================\n\n";

  struct Config { double noise; int outliers; };
  std::vector<Config> configs = {
    {0.1,  0},
    {0.1,  5},   // 10% outliers
    {0.1,  10},  // 20% outliers
    {0.1,  15},  // 30% outliers
    {0.5,  0},
    {0.5,  5},
    {0.5,  10},
    {1.0,  0},
    {1.0,  5},
    {1.0,  10},
  };

  std::cout << std::setw(10) << "Noise(σ)"
            << std::setw(10) << "Outliers"
            << std::setw(10) << "Pass"
            << std::setw(14) << "Avg RotErr"
            << std::setw(14) << "Max RotErr"
            << std::setw(14) << "Avg TrErr"
            << std::setw(14) << "Max TrErr"
            << "\n";
  std::cout << std::string(86, '-') << "\n";

  for (const auto& c : configs) {
    auto r = testNoiseLevel(c.noise, 50, NUM_RUNS, c.outliers, master_rng);
    std::cout << std::setw(10) << std::fixed << std::setprecision(3) << r.noise_sigma
              << std::setw(10) << c.outliers
              << std::setw(7) << r.num_passed << "/" << r.num_runs
              << std::setw(12) << std::setprecision(4) << r.avg_rot_err << " deg"
              << std::setw(12) << std::setprecision(4) << r.max_rot_err << " deg"
              << std::setw(12) << std::setprecision(4) << r.avg_trans_err
              << std::setw(12) << std::setprecision(4) << r.max_trans_err
              << "\n";
  }

  // =========================================================================
  // TEST 3: Larger point clouds with noise
  // =========================================================================
  std::cout << "\n================================================================\n";
  std::cout << "  TEST 3: Scaling — Larger Clouds (noise=0.1, 10 runs each)\n";
  std::cout << "================================================================\n\n";

  std::vector<int> point_counts = {20, 50, 100, 200, 500};

  std::cout << std::setw(10) << "N"
            << std::setw(10) << "Pass"
            << std::setw(14) << "Avg RotErr"
            << std::setw(14) << "Max RotErr"
            << std::setw(14) << "Avg TrErr"
            << std::setw(12) << "Avg Time"
            << "\n";
  std::cout << std::string(74, '-') << "\n";

  for (int N : point_counts) {
    auto r = testNoiseLevel(0.1, N, NUM_RUNS, 0, master_rng);
    std::cout << std::setw(10) << N
              << std::setw(7) << r.num_passed << "/" << r.num_runs
              << std::setw(12) << std::fixed << std::setprecision(4) << r.avg_rot_err << " deg"
              << std::setw(12) << std::setprecision(4) << r.max_rot_err << " deg"
              << std::setw(12) << std::setprecision(4) << r.avg_trans_err
              << std::setw(10) << std::setprecision(1) << r.avg_time_ms << " ms"
              << "\n";
  }

  // =========================================================================
  // TEST 4: Repeated runs with same seed to verify determinism
  // =========================================================================
  std::cout << "\n================================================================\n";
  std::cout << "  TEST 4: Determinism Check (same seed, 5 runs)\n";
  std::cout << "================================================================\n\n";

  std::vector<double> rot_errors;
  std::vector<double> trans_errors;
  for (int i = 0; i < 5; ++i) {
    std::mt19937 det_rng(42);
    auto r = testNoiseLevel(0.1, 50, 1, 0, det_rng);
    rot_errors.push_back(r.avg_rot_err);
    trans_errors.push_back(r.avg_trans_err);
    std::cout << "  Run " << (i+1) << ": rot_err=" << std::fixed << std::setprecision(6)
              << r.avg_rot_err << " deg  trans_err=" << r.avg_trans_err << "\n";
  }

  bool deterministic = true;
  for (int i = 1; i < 5; ++i) {
    if (std::abs(rot_errors[i] - rot_errors[0]) > 1e-10 ||
        std::abs(trans_errors[i] - trans_errors[0]) > 1e-10) {
      deterministic = false;
    }
  }
  std::cout << "  Deterministic: " << (deterministic ? "YES" : "NO") << "\n";

  std::cout << "\n================================================================\n";
  std::cout << "  ALL TESTS COMPLETE\n";
  std::cout << "================================================================\n";

  return 0;
}
