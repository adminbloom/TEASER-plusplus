/**
 * Example: Using TEASER++ with OpenSceneGraph (OSG) Types
 * 
 * This example demonstrates how to use the TEASER++ OSG wrapper
 * for rigid point cloud registration with unknown correspondences.
 */

#include "teaser_osg_wrapper.h"
#include <iostream>
#include <random>

// Helper function to generate a random point cloud
std::vector<osg::Vec3d> generateRandomPointCloud(size_t num_points, double range = 10.0) {
    std::vector<osg::Vec3d> points;
    points.reserve(num_points);
    
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_real_distribution<> dis(-range, range);
    
    for (size_t i = 0; i < num_points; ++i) {
        points.emplace_back(dis(gen), dis(gen), dis(gen));
    }
    
    return points;
}

// Helper function to transform points using a matrix
std::vector<osg::Vec3d> transformPoints(
    const std::vector<osg::Vec3d>& points,
    const osg::Matrixd& transform
) {
    std::vector<osg::Vec3d> transformed;
    transformed.reserve(points.size());
    
    for (const auto& pt : points) {
        osg::Vec3d transformed_pt = pt * transform;
        transformed.push_back(transformed_pt);
    }
    
    return transformed;
}

// Helper function to add noise to points
void addNoise(std::vector<osg::Vec3d>& points, double noise_level) {
    std::random_device rd;
    std::mt19937 gen(rd());
    std::normal_distribution<> dis(0.0, noise_level);
    
    for (auto& pt : points) {
        pt.x() += dis(gen);
        pt.y() += dis(gen);
        pt.z() += dis(gen);
    }
}

int main() {
    std::cout << "========================================" << std::endl;
    std::cout << "  TEASER++ OSG Wrapper Example" << std::endl;
    std::cout << "========================================" << std::endl;
    std::cout << std::endl;
    
    // 1. Generate source point cloud
    const size_t num_points = 500;
    std::vector<osg::Vec3d> source_points = generateRandomPointCloud(num_points, 5.0);
    std::cout << "Generated source point cloud with " << source_points.size() << " points" << std::endl;
    
    // 2. Create a known transformation
    osg::Matrixd ground_truth_transform;
    
    // Rotation: 30 degrees around Z-axis
    double angle = osg::DegreesToRadians(30.0);
    osg::Quat rotation(angle, osg::Vec3d(0, 0, 1));
    
    // Translation
    osg::Vec3d translation(2.0, 3.0, 1.5);
    
    ground_truth_transform.makeRotate(rotation);
    ground_truth_transform.setTrans(translation);
    
    std::cout << "Ground truth transformation:" << std::endl;
    std::cout << "  Translation: " << translation.x() << ", " 
              << translation.y() << ", " << translation.z() << std::endl;
    std::cout << "  Rotation: 30 degrees around Z-axis" << std::endl;
    std::cout << std::endl;
    
    // 3. Transform source to create target
    std::vector<osg::Vec3d> target_points = transformPoints(source_points, ground_truth_transform);
    
    // 4. Add some noise to target points (simulating real-world measurements)
    const double noise_level = 0.01; // 1cm noise
    addNoise(target_points, noise_level);
    std::cout << "Added Gaussian noise (sigma=" << noise_level << "m) to target points" << std::endl;
    std::cout << std::endl;
    
    // 5. Run TEASER++ registration
    std::cout << "Running TEASER++ registration..." << std::endl;
    
    teaser::osg_wrapper::RegistrationParams params;
    params.noise_bound = noise_level * 3.0; // 3-sigma bound
    params.estimate_scaling = false;
    params.rotation_max_iterations = 100;
    
    auto result = teaser::osg_wrapper::registerPointClouds(source_points, target_points, params);
    
    // 6. Display results
    std::cout << std::endl;
    std::cout << "========================================" << std::endl;
    std::cout << "  Registration Results" << std::endl;
    std::cout << "========================================" << std::endl;
    
    if (result.valid) {
        std::cout << "Status: SUCCESS" << std::endl;
        std::cout << std::endl;
        
        std::cout << "Estimated Translation:" << std::endl;
        std::cout << "  [" << result.translation.x() << ", " 
                  << result.translation.y() << ", " 
                  << result.translation.z() << "]" << std::endl;
        
        std::cout << "Ground Truth Translation:" << std::endl;
        std::cout << "  [" << translation.x() << ", " 
                  << translation.y() << ", " 
                  << translation.z() << "]" << std::endl;
        
        osg::Vec3d translation_error = result.translation - translation;
        std::cout << "Translation Error (m): " << translation_error.length() << std::endl;
        std::cout << std::endl;
        
        std::cout << "Estimated Rotation Matrix:" << std::endl;
        for (int i = 0; i < 3; ++i) {
            std::cout << "  [";
            for (int j = 0; j < 3; ++j) {
                std::cout << result.rotation(i, j);
                if (j < 2) std::cout << ", ";
            }
            std::cout << "]" << std::endl;
        }
        std::cout << std::endl;
        
        std::cout << "Scale: " << result.scale << std::endl;
        std::cout << "Number of Inliers: " << result.num_inliers << std::endl;
        std::cout << "Rotation Cost: " << result.rotation_cost << std::endl;
        std::cout << std::endl;
        
        std::cout << "4x4 Transformation Matrix:" << std::endl;
        for (int i = 0; i < 4; ++i) {
            std::cout << "  [";
            for (int j = 0; j < 4; ++j) {
                std::cout << result.transformation(i, j);
                if (j < 3) std::cout << ", ";
            }
            std::cout << "]" << std::endl;
        }
        
    } else {
        std::cout << "Status: FAILED" << std::endl;
        std::cout << "Registration was not successful." << std::endl;
    }
    
    std::cout << std::endl;
    std::cout << "========================================" << std::endl;
    
    return result.valid ? 0 : 1;
}
