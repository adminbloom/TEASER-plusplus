/**
 * TEASER++ Wrapper for OpenSceneGraph (OSG) Types
 * 
 * Provides a convenient interface for rigid point cloud registration
 * using TEASER++ with OSG Vec3d and Matrixd types.
 */

#pragma once

#include <vector>
#include <osg/Vec3d>
#include <osg/Matrixd>
#include <Eigen/Core>
#include <teaser/registration.h>

namespace teaser {
namespace osg_wrapper {

/**
 * Parameters for TEASER++ registration
 */
struct RegistrationParams {
    // Noise bound for the measurements (in meters)
    double noise_bound = 0.01;
    
    // Control parameter for graduated non-convexity
    double cbar2 = 1.0;
    
    // Whether to estimate scaling between point clouds
    bool estimate_scaling = false;
    
    // Maximum iterations for rotation estimation
    size_t rotation_max_iterations = 100;
    
    // GNC factor for rotation estimation
    double rotation_gnc_factor = 1.4;
    
    // Cost threshold for rotation estimation
    double rotation_cost_threshold = 0.005;
    
    // Algorithm for rotation estimation
    teaser::RobustRegistrationSolver::ROTATION_ESTIMATION_ALGORITHM 
        rotation_algorithm = teaser::RobustRegistrationSolver::ROTATION_ESTIMATION_ALGORITHM::GNC_TLS;
    
    // Maximum clique solver mode
    CLIQUE_SOLVER_MODE clique_solver_mode = CLIQUE_SOLVER_MODE::PMC_EXACT;
    
    // K-core heuristic threshold (ratio of max core to number of vertices)
    double kcore_heuristic_threshold = 0.5;
};

/**
 * Result of TEASER++ registration
 */
struct RegistrationResult {
    // Transformation matrix (4x4) that transforms source to target
    ::osg::Matrixd transformation;
    
    // Rotation matrix (3x3)
    ::osg::Matrix3d rotation;
    
    // Translation vector
    ::osg::Vec3d translation;
    
    // Estimated scale (1.0 if scaling not estimated)
    double scale;
    
    // Whether the registration was successful
    bool valid;
    
    // Number of inliers found
    size_t num_inliers;
    
    // GNC rotation cost at termination (lower is better)
    double rotation_cost;
};

/**
 * Perform rigid registration between two unordered 3D point clouds
 * with unknown correspondences using TEASER++.
 * 
 * This function:
 * - Handles point clouds with different numbers of points
 * - Does not require explicit correspondence information
 * - Is robust to noise and outliers
 * - Solves for rotation and translation (optionally scale)
 * 
 * @param source_points Source point cloud (to be transformed)
 * @param target_points Target point cloud (reference)
 * @param params Registration parameters (optional, uses defaults if not provided)
 * @return RegistrationResult containing the transformation and additional info
 * 
 * Example usage:
 * @code
 *   std::vector<osg::Vec3d> source = {...};
 *   std::vector<osg::Vec3d> target = {...};
 *   
 *   auto result = teaser::osg_wrapper::registerPointClouds(source, target);
 *   
 *   if (result.valid) {
 *       // Apply transformation to source points
 *       osg::Matrixd transform = result.transformation;
 *       // Use transform...
 *   }
 * @endcode
 */
RegistrationResult registerPointClouds(
    const std::vector<::osg::Vec3d>& source_points,
    const std::vector<::osg::Vec3d>& target_points,
    const RegistrationParams& params = RegistrationParams()
);

/**
 * Convert OSG Vec3d vector to Eigen matrix (3xN)
 */
inline Eigen::Matrix<double, 3, Eigen::Dynamic> osgToEigen(
    const std::vector<::osg::Vec3d>& points
) {
    Eigen::Matrix<double, 3, Eigen::Dynamic> eigen_points(3, points.size());
    for (size_t i = 0; i < points.size(); ++i) {
        eigen_points(0, i) = points[i].x();
        eigen_points(1, i) = points[i].y();
        eigen_points(2, i) = points[i].z();
    }
    return eigen_points;
}

/**
 * Convert Eigen matrix (3xN) to OSG Vec3d vector
 */
inline std::vector<::osg::Vec3d> eigenToOsg(
    const Eigen::Matrix<double, 3, Eigen::Dynamic>& eigen_points
) {
    std::vector<::osg::Vec3d> points;
    points.reserve(eigen_points.cols());
    for (int i = 0; i < eigen_points.cols(); ++i) {
        points.emplace_back(
            eigen_points(0, i),
            eigen_points(1, i),
            eigen_points(2, i)
        );
    }
    return points;
}

/**
 * Convert TEASER++ solution to OSG Matrixd (4x4 transformation matrix)
 */
inline ::osg::Matrixd solutionToMatrix(const teaser::RegistrationSolution& solution) {
    ::osg::Matrixd matrix;
    
    // Set rotation (top-left 3x3)
    for (int row = 0; row < 3; ++row) {
        for (int col = 0; col < 3; ++col) {
            matrix(row, col) = solution.rotation(row, col) * solution.scale;
        }
    }
    
    // Set translation (top-right 3x1)
    matrix(0, 3) = solution.translation(0);
    matrix(1, 3) = solution.translation(1);
    matrix(2, 3) = solution.translation(2);
    
    // Set bottom row (homogeneous coordinates)
    matrix(3, 0) = 0.0;
    matrix(3, 1) = 0.0;
    matrix(3, 2) = 0.0;
    matrix(3, 3) = 1.0;
    
    return matrix;
}

} // namespace osg_wrapper
} // namespace teaser
