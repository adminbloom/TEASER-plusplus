project(teaser_all_test)

include(FetchContent)
FetchContent_Declare(googletest
    GIT_REPOSITORY https://github.com/google/googletest.git
    GIT_TAG main
)
if (NOT googletest_POPULATED)
  set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
  FetchContent_Populate(googletest)
  add_subdirectory(${googletest_SOURCE_DIR} ${googletest_BINARY_DIR} EXCLUDE_FROM_ALL)
endif()

include(GoogleTest)

add_subdirectory(test-tools)
add_subdirectory(teaser)
add_subdirectory(benchmark)

# Standalone registration test (no gtest dependency)
add_executable(teaser_registration_test teaser_registration_test.cpp)
target_link_libraries(teaser_registration_test
    PRIVATE
        teaser_registration
        Eigen3::Eigen
)
target_include_directories(teaser_registration_test
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/../teaser/include
)
find_package(OpenMP)
if(OpenMP_CXX_FOUND)
    target_link_libraries(teaser_registration_test PRIVATE OpenMP::OpenMP_CXX)
endif()
if(MSVC)
    target_compile_options(teaser_registration_test PRIVATE /bigobj)
    target_compile_definitions(teaser_registration_test PRIVATE _USE_MATH_DEFINES)
endif()

# Noise stress test
add_executable(teaser_noise_stress_test teaser_noise_stress_test.cpp)
target_link_libraries(teaser_noise_stress_test
    PRIVATE
        teaser_registration
        Eigen3::Eigen
)
target_include_directories(teaser_noise_stress_test
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/../teaser/include
)
find_package(OpenMP)
if(OpenMP_CXX_FOUND)
    target_link_libraries(teaser_noise_stress_test PRIVATE OpenMP::OpenMP_CXX)
endif()
if(MSVC)
    target_compile_options(teaser_noise_stress_test PRIVATE /bigobj)
    target_compile_definitions(teaser_noise_stress_test PRIVATE _USE_MATH_DEFINES)
endif()

# Copy test data files to binary directory
file(COPY .
        DESTINATION .
        FILES_MATCHING
        PATTERN *.ply
        PATTERN *.label
        PATTERN *.pcd
        PATTERN *.csv
        PATTERN *.txt)
