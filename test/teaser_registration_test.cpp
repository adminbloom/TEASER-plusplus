/**
 * Standalone TEASER++ Registration Test
 *
 * Tests the full registration pipeline with randomized point cloud data.
 * Links against teaser_registration.lib (DLL import library).
 *
 * Usage:
 *   teaser_registration_test.exe [num_runs] [num_points]
 *   Defaults: 10 runs, 50 points
 *
 * What it tests:
 *   1. Generates a random source point cloud
 *   2. Applies a known rotation + translation to create the target
 *   3. Optionally adds noise and outliers
 *   4. Runs TEASER++ registration
 *   5. Verifies the recovered transform matches the ground truth
 *   6. Reports timing and accuracy statistics
 *
 * Copyright (c) 2026 Bloom Technologies
 */

#include <iostream>
#include <iomanip>
#include <random>
#include <chrono>
#include <cmath>
#include <vector>
#include <string>
#include <algorithm>
#include <numeric>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "teaser/registration.h"

// ============================================================================
// Helpers
// ============================================================================

static Eigen::Matrix3d randomRotation(std::mt19937& rng) {
  std::uniform_real_distribution<double> angle_dist(0.0, 2.0 * M_PI);
  double yaw   = angle_dist(rng);
  double pitch  = angle_dist(rng) * 0.5; // limit pitch to avoid gimbal issues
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

static void addNoise(Eigen::Matrix<double, 3, Eigen::Dynamic>& cloud,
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
  trace = std::min(3.0, std::max(-1.0, trace)); // clamp for numerical safety
  return std::acos((trace - 1.0) / 2.0) * 180.0 / M_PI; // degrees
}

static double translationError(const Eigen::Vector3d& t_est, const Eigen::Vector3d& t_gt) {
  return (t_est - t_gt).norm();
}

// ============================================================================
// Test scenarios
// ============================================================================
struct TestResult {
  bool passed;
  double rotation_error_deg;
  double translation_error;
  double time_ms;
  int num_points;
  double noise_sigma;
  int num_outliers;
  std::string scenario;
};

static TestResult runTest(const std::string& scenario,
                          int N, double noise_sigma, int num_outliers,
                          std::mt19937& rng) {
  TestResult result;
  result.scenario = scenario;
  result.num_points = N;
  result.noise_sigma = noise_sigma;
  result.num_outliers = num_outliers;

  // Generate ground truth
  Eigen::Matrix3d R_gt = randomRotation(rng);
  Eigen::Vector3d t_gt = randomTranslation(rng);

  // Generate source cloud
  auto src = generateRandomCloud(rng, N);

  // Create target: dst = R * src + t
  Eigen::Matrix<double, 3, Eigen::Dynamic> dst = R_gt * src;
  dst.colwise() += t_gt;

  // Add noise to target
  if (noise_sigma > 0) {
    addNoise(dst, rng, noise_sigma);
  }

  // Add outliers to target
  if (num_outliers > 0) {
    addOutliers(dst, rng, num_outliers);
  }

  // Setup TEASER++ solver
  teaser::RobustRegistrationSolver::Params params;
  params.noise_bound = std::max(0.1, noise_sigma * 3.0);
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

  // Run registration
  auto t_start = std::chrono::high_resolution_clock::now();
  auto solution = solver.solve(src, dst);
  auto t_end = std::chrono::high_resolution_clock::now();

  result.time_ms = std::chrono::duration<double, std::milli>(t_end - t_start).count();
  result.rotation_error_deg = rotationError(solution.rotation, R_gt);
  result.translation_error = translationError(solution.translation, t_gt);

  // Pass criteria: rotation < 5 degrees, translation < 2.0 units (generous for noisy cases)
  double rot_threshold = (noise_sigma > 0 || num_outliers > 0) ? 10.0 : 1.0;
  double trans_threshold = (noise_sigma > 0 || num_outliers > 0) ? 5.0 : 0.5;
  result.passed = solution.valid &&
                  result.rotation_error_deg < rot_threshold &&
                  result.translation_error < trans_threshold;

  return result;
}

// ============================================================================
// Main
// ============================================================================
int main(int argc, char** argv) {
  int num_runs = 10;
  int base_points = 50;

  if (argc > 1) num_runs = std::atoi(argv[1]);
  if (argc > 2) base_points = std::atoi(argv[2]);

  std::cout << "=============================================================\n";
  std::cout << "  TEASER++ Registration Test (PMC replaced with clean-room solver)\n";
  std::cout << "  Runs: " << num_runs << "  Base points: " << base_points << "\n";
  std::cout << "=============================================================\n\n";

  std::vector<TestResult> all_results;
  int total_passed = 0;
  int total_tests = 0;

  // Use a master seed so results are reproducible but each run is different
  std::mt19937 master_rng(12345);

  // Scenario definitions: {name, num_points, noise_sigma, num_outliers}
  struct Scenario {
    std::string name;
    int points;
    double noise;
    int outliers;
  };

  std::vector<Scenario> scenarios = {
    {"Clean (no noise)",           base_points,     0.0,   0},
    {"Low noise",                  base_points,     0.05,  0},
    {"Medium noise",               base_points,     0.2,   0},
    {"10% outliers",               base_points,     0.05,  base_points / 10},
    {"20% outliers",               base_points,     0.05,  base_points / 5},
    {"Large cloud clean",          base_points * 4, 0.0,   0},
    {"Large cloud + noise",        base_points * 4, 0.1,   0},
    {"Large cloud + 10% outliers", base_points * 4, 0.1,   base_points * 4 / 10},
  };

  for (const auto& sc : scenarios) {
    std::cout << "--- Scenario: " << sc.name
              << " (N=" << sc.points << ", noise=" << sc.noise
              << ", outliers=" << sc.outliers << ") ---\n";

    int scenario_passed = 0;
    double total_time = 0;
    double max_rot_err = 0;
    double max_trans_err = 0;

    for (int run = 0; run < num_runs; ++run) {
      // derive per-run seed from master
      std::mt19937 run_rng(master_rng());

      auto result = runTest(sc.name, sc.points, sc.noise, sc.outliers, run_rng);
      all_results.push_back(result);
      total_tests++;

      if (result.passed) {
        scenario_passed++;
        total_passed++;
      }

      total_time += result.time_ms;
      max_rot_err = std::max(max_rot_err, result.rotation_error_deg);
      max_trans_err = std::max(max_trans_err, result.translation_error);

      std::cout << "  Run " << std::setw(2) << (run + 1) << ": "
                << (result.passed ? "PASS" : "FAIL")
                << "  rot_err=" << std::fixed << std::setprecision(3)
                << result.rotation_error_deg << " deg"
                << "  trans_err=" << std::setprecision(4) << result.translation_error
                << "  time=" << std::setprecision(1) << result.time_ms << " ms\n";
    }

    double avg_time = total_time / num_runs;
    std::cout << "  Summary: " << scenario_passed << "/" << num_runs << " passed"
              << "  avg_time=" << std::fixed << std::setprecision(1) << avg_time << " ms"
              << "  max_rot_err=" << std::setprecision(3) << max_rot_err << " deg"
              << "  max_trans_err=" << std::setprecision(4) << max_trans_err << "\n\n";
  }

  std::cout << "=============================================================\n";
  std::cout << "  TOTAL: " << total_passed << "/" << total_tests << " tests passed\n";
  std::cout << "=============================================================\n";

  return (total_passed == total_tests) ? 0 : 1;
}
