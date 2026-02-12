/**
 * TEASER++ Wrapper for OpenSceneGraph (OSG) Types - Implementation
 */

#include "teaser_osg_wrapper.h"
#include <iostream>

namespace teaser {
namespace osg_wrapper {

RegistrationResult registerPointClouds(
    const std::vector<::osg::Vec3d>& source_points,
    const std::vector<::osg::Vec3d>& target_points,
    const RegistrationParams& params
) {
    RegistrationResult result;
    result.valid = false;
    result.scale = 1.0;
    result.num_inliers = 0;
    result.rotation_cost = 0.0;
    
    // Validate input
    if (source_points.empty() || target_points.empty()) {
        std::cerr << "TEASER++ Error: Empty point clouds provided" << std::endl;
        return result;
    }
    
    // Convert OSG points to Eigen matrices
    Eigen::Matrix<double, 3, Eigen::Dynamic> src = osgToEigen(source_points);
    Eigen::Matrix<double, 3, Eigen::Dynamic> tgt = osgToEigen(target_points);
    
    // Setup TEASER++ solver parameters
    teaser::RobustRegistrationSolver::Params solver_params;
    solver_params.noise_bound = params.noise_bound;
    solver_params.cbar2 = params.cbar2;
    solver_params.estimate_scaling = params.estimate_scaling;
    solver_params.rotation_max_iterations = params.rotation_max_iterations;
    solver_params.rotation_gnc_factor = params.rotation_gnc_factor;
    solver_params.rotation_estimation_algorithm = params.rotation_algorithm;
    solver_params.rotation_cost_threshold = params.rotation_cost_threshold;
    
    // Max clique solver parameters
    solver_params.max_clique_time_limit = 3600; // 1 hour timeout
    solver_params.kcore_heuristic_threshold = params.kcore_heuristic_threshold;
    solver_params.rotation_tim_graph = teaser::RobustRegistrationSolver::INLIER_GRAPH_FORMULATION::CHAIN;
    solver_params.inlier_selection_mode = teaser::RobustRegistrationSolver::INLIER_SELECTION_MODE::PMC_EXACT;
    
    try {
        // Create and run TEASER++ solver
        teaser::RobustRegistrationSolver solver(solver_params);
        
        // Solve the registration problem
        // TEASER++ will automatically find correspondences between the point clouds
        solver.solve(src, tgt);
        
        // Get the solution
        teaser::RegistrationSolution solution = solver.getSolution();
        
        // Check if solution is valid
        if (!solution.valid) {
            std::cerr << "TEASER++ Warning: Registration solution marked as invalid" << std::endl;
            return result;
        }
        
        // Fill in the result
        result.valid = true;
        result.scale = solution.scale;
        
        // Convert rotation to OSG Matrix3d
        for (int row = 0; row < 3; ++row) {
            for (int col = 0; col < 3; ++col) {
                result.rotation(row, col) = solution.rotation(row, col);
            }
        }
        
        // Convert translation to OSG Vec3d
        result.translation.set(
            solution.translation(0),
            solution.translation(1),
            solution.translation(2)
        );
        
        // Create 4x4 transformation matrix
        result.transformation = solutionToMatrix(solution);
        
        // Get inlier information
        auto scale_inliers = solver.getScaleInliersMask();
        auto rotation_inliers = solver.getRotationInliersMask();
        auto translation_inliers = solver.getTranslationInliersMask();
        
        // Count total inliers (using rotation inliers as representative)
        result.num_inliers = 0;
        for (int i = 0; i < rotation_inliers.cols(); ++i) {
            if (rotation_inliers(0, i)) {
                result.num_inliers++;
            }
        }
        
        // Get rotation cost at termination
        result.rotation_cost = solver.getGNCRotationCostAtTermination();
        
    } catch (const std::exception& e) {
        std::cerr << "TEASER++ Exception: " << e.what() << std::endl;
        result.valid = false;
        return result;
    }
    
    return result;
}

} // namespace osg_wrapper
} // namespace teaser
