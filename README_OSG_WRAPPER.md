# TEASER++ OSG Wrapper

A convenient C++ wrapper for using TEASER++ (Fast and Certifiable Point Cloud Registration) with OpenSceneGraph (OSG) data types.

## Overview

This wrapper provides a simple interface for rigid point cloud registration using TEASER++ with `osg::Vec3d` point clouds and `osg::Matrixd` transformation matrices.

### Key Features

- ✅ **No correspondence required**: Automatically finds matches between point clouds
- ✅ **Handles different point counts**: Source and target can have different numbers of points
- ✅ **Robust to outliers**: Works even with high outlier ratios (>90%)
- ✅ **Certifiably optimal**: Provides guarantees on solution quality
- ✅ **OSG-native types**: Direct support for `osg::Vec3d` and `osg::Matrixd`

## Files

- `teaser_osg_wrapper.h` - Header with interface and inline utilities
- `teaser_osg_wrapper.cpp` - Implementation
- `teaser_osg_example.cpp` - Complete usage example

## Basic Usage

```cpp
#include "teaser_osg_wrapper.h"

// Your point clouds (unordered, no correspondence needed)
std::vector<osg::Vec3d> source_points = {...};
std::vector<osg::Vec3d> target_points = {...};

// Register the point clouds
auto result = teaser::osg_wrapper::registerPointClouds(source_points, target_points);

if (result.valid) {
    // Use the transformation matrix
    osg::Matrixd transform = result.transformation;
    
    // Apply to your geometry
    osg::MatrixTransform* mt = new osg::MatrixTransform(transform);
    // ...
}
```

## Advanced Usage

### Custom Parameters

```cpp
teaser::osg_wrapper::RegistrationParams params;
params.noise_bound = 0.02;              // Expected noise level (meters)
params.estimate_scaling = false;         // Set true if scale differs
params.rotation_max_iterations = 100;    // Max GNC iterations
params.rotation_gnc_factor = 1.4;        // GNC convergence rate

auto result = teaser::osg_wrapper::registerPointClouds(
    source_points, 
    target_points, 
    params
);
```

### Accessing Detailed Results

```cpp
auto result = teaser::osg_wrapper::registerPointClouds(source, target);

if (result.valid) {
    // 4x4 transformation matrix
    osg::Matrixd T = result.transformation;
    
    // Individual components
    osg::Vec3d translation = result.translation;
    osg::Matrix3d rotation = result.rotation;
    double scale = result.scale;
    
    // Quality metrics
    size_t num_inliers = result.num_inliers;
    double cost = result.rotation_cost;  // Lower is better
}
```

## API Reference

### Main Function

```cpp
RegistrationResult registerPointClouds(
    const std::vector<osg::Vec3d>& source_points,
    const std::vector<osg::Vec3d>& target_points,
    const RegistrationParams& params = RegistrationParams()
);
```

**Parameters:**
- `source_points`: Source point cloud (to be transformed)
- `target_points`: Target point cloud (reference frame)
- `params`: Optional registration parameters

**Returns:** `RegistrationResult` containing:
- `transformation`: 4x4 transformation matrix (osg::Matrixd)
- `rotation`: 3x3 rotation matrix (osg::Matrix3d)
- `translation`: Translation vector (osg::Vec3d)
- `scale`: Estimated scale factor (1.0 if not estimated)
- `valid`: Whether registration succeeded
- `num_inliers`: Number of inlier correspondences found
- `rotation_cost`: Final GNC cost (quality metric)

### Parameters Structure

```cpp
struct RegistrationParams {
    double noise_bound = 0.01;                    // Noise bound (meters)
    double cbar2 = 1.0;                           // GNC control parameter
    bool estimate_scaling = false;                // Estimate scale?
    size_t rotation_max_iterations = 100;         // Max iterations
    double rotation_gnc_factor = 1.4;             // GNC factor
    double rotation_cost_threshold = 0.005;       // Convergence threshold
    double kcore_heuristic_threshold = 0.5;       // Max clique threshold
    
    // Algorithm selection
    ROTATION_ESTIMATION_ALGORITHM rotation_algorithm = GNC_TLS;
    CLIQUE_SOLVER_MODE clique_solver_mode = PMC_EXACT;
};
```

### Utility Functions

```cpp
// Convert OSG points to Eigen matrix (3xN)
Eigen::Matrix<double, 3, Eigen::Dynamic> osgToEigen(
    const std::vector<osg::Vec3d>& points
);

// Convert Eigen matrix to OSG points
std::vector<osg::Vec3d> eigenToOsg(
    const Eigen::Matrix<double, 3, Eigen::Dynamic>& eigen_points
);

// Convert TEASER++ solution to OSG 4x4 matrix
osg::Matrixd solutionToMatrix(
    const teaser::RegistrationSolution& solution
);
```

## Parameter Tuning Guide

### `noise_bound`
- **What it is**: Expected measurement noise level (in meters)
- **How to set**: 
  - Use 3× standard deviation of your sensor noise
  - LiDAR: typically 0.01 - 0.05m
  - Depth camera: typically 0.02 - 0.10m
  - Too small: may reject good correspondences
  - Too large: may accept bad correspondences

### `estimate_scaling`
- **When to use**: Set `true` if point clouds have different scales
- **Default**: `false` (assumes same scale)

### `rotation_gnc_factor`
- **What it is**: Controls GNC convergence speed
- **Range**: 1.1 - 2.0
- **Default**: 1.4
- Higher = faster but less robust
- Lower = slower but more robust

### `kcore_heuristic_threshold`
- **What it is**: Threshold for using k-core heuristic vs exact max clique
- **Range**: 0.0 - 1.0
- **Default**: 0.5
- Lower = faster but may be less accurate
- Higher = more accurate but slower

## Performance Tips

1. **Downsample large point clouds**: TEASER++ complexity is O(N²) for N points
   - Recommended: 500-2000 points
   - Use voxel grid filtering or random sampling

2. **Remove ground plane**: If registering objects, remove ground points first

3. **Normalize point clouds**: Center around origin for numerical stability

4. **Adjust noise_bound**: Start conservative (larger), then refine

## Example: Complete Workflow

```cpp
#include "teaser_osg_wrapper.h"
#include <osg/io_utils>

int main() {
    // 1. Load or generate point clouds
    std::vector<osg::Vec3d> source = loadPointCloud("source.xyz");
    std::vector<osg::Vec3d> target = loadPointCloud("target.xyz");
    
    // 2. Optional: Downsample if too large
    if (source.size() > 2000) {
        source = downsample(source, 2000);
    }
    if (target.size() > 2000) {
        target = downsample(target, 2000);
    }
    
    // 3. Configure parameters
    teaser::osg_wrapper::RegistrationParams params;
    params.noise_bound = 0.02;  // 2cm noise
    params.estimate_scaling = false;
    
    // 4. Run registration
    auto result = teaser::osg_wrapper::registerPointClouds(
        source, target, params
    );
    
    // 5. Check result
    if (!result.valid) {
        std::cerr << "Registration failed!" << std::endl;
        return 1;
    }
    
    // 6. Use transformation
    std::cout << "Translation: " << result.translation << std::endl;
    std::cout << "Inliers: " << result.num_inliers << std::endl;
    
    // Apply to OSG scene graph
    osg::ref_ptr<osg::MatrixTransform> transform = 
        new osg::MatrixTransform(result.transformation);
    
    return 0;
}
```

## Building

Add to your CMakeLists.txt:

```cmake
# Find TEASER++
find_package(teaserpp REQUIRED)

# Find OpenSceneGraph
find_package(OpenSceneGraph REQUIRED COMPONENTS osg osgDB osgUtil)

# Add your executable
add_executable(my_app 
    main.cpp
    teaser_osg_wrapper.cpp
)

target_link_libraries(my_app
    teaserpp::teaser_registration
    ${OPENSCENEGRAPH_LIBRARIES}
)

target_include_directories(my_app PRIVATE
    ${OPENSCENEGRAPH_INCLUDE_DIRS}
)
```

## Troubleshooting

### Registration fails (result.valid = false)
- Check that point clouds overlap spatially
- Increase `noise_bound`
- Ensure sufficient points (>50 recommended)
- Check for degenerate configurations (coplanar points)

### Poor accuracy
- Decrease `noise_bound` if too large
- Increase `rotation_max_iterations`
- Try different `rotation_gnc_factor` values
- Ensure point clouds have good geometric features

### Slow performance
- Downsample point clouds
- Increase `kcore_heuristic_threshold`
- Use `CLIQUE_SOLVER_MODE::KCORE_HEU` for faster (approximate) solution

## References

- TEASER++ Paper: [arXiv:2001.07715](https://arxiv.org/abs/2001.07715)
- TEASER++ GitHub: [https://github.com/MIT-SPARK/TEASER-plusplus](https://github.com/MIT-SPARK/TEASER-plusplus)
- OpenSceneGraph: [http://www.openscenegraph.org/](http://www.openscenegraph.org/)

## License

This wrapper follows the same MIT license as TEASER++.
