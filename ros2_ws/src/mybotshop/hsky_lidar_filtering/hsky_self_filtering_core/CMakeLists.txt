cmake_minimum_required(VERSION 3.22)
project(hsky_self_filtering_core)

# Runtime point-cloud and navigation work should not default to an unoptimized build.
# An explicitly selected Debug/RelWithDebInfo configuration is still respected.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

if(POLICY CMP0144)
  cmake_policy(SET CMP0144 NEW)
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(assimp QUIET)
find_package(Boost REQUIRED COMPONENTS filesystem system)
find_package(Bullet REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenMP QUIET COMPONENTS CXX)
find_package(PCL REQUIRED COMPONENTS common)
find_package(resource_retriever REQUIRED)
find_package(tf2 REQUIRED)
find_package(tinyxml2_vendor REQUIRED)
find_package(TinyXML2 REQUIRED)
find_package(urdf REQUIRED)

if(TARGET assimp::assimp)
  set(HSKY_SELF_FILTER_ASSIMP_TARGET assimp::assimp)
else()
  find_package(PkgConfig REQUIRED)
  pkg_check_modules(ASSIMP REQUIRED IMPORTED_TARGET assimp)
  set(HSKY_SELF_FILTER_ASSIMP_TARGET PkgConfig::ASSIMP)
endif()

add_definitions(${PCL_DEFINITIONS})

add_library(hsky_self_filtering_core_geometry SHARED
  src/geometry/body.cpp
  src/geometry/body_factory.cpp
  src/geometry/convex_mesh_body.cpp
  src/geometry/shape.cpp
)
set_target_properties(hsky_self_filtering_core_geometry PROPERTIES EXPORT_NAME geometry)
target_include_directories(hsky_self_filtering_core_geometry
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  PRIVATE ${BULLET_INCLUDE_DIRS}
)
target_link_libraries(hsky_self_filtering_core_geometry
  PUBLIC Eigen3::Eigen
  PRIVATE ${BULLET_LIBRARIES}
)
ament_target_dependencies(hsky_self_filtering_core_geometry PUBLIC tf2)

add_library(hsky_self_filtering_core_model SHARED
  src/model/collision_body.cpp
  src/model/mesh_loader.cpp
  src/model/visual_ray_model.cpp
)
set_target_properties(hsky_self_filtering_core_model PROPERTIES EXPORT_NAME model)
target_include_directories(hsky_self_filtering_core_model PRIVATE ${BULLET_INCLUDE_DIRS})
target_link_libraries(hsky_self_filtering_core_model
  PUBLIC hsky_self_filtering_core_geometry Boost::boost
  PRIVATE
    Boost::filesystem
    Boost::system
    ${HSKY_SELF_FILTER_ASSIMP_TARGET}
    ${BULLET_LIBRARIES}
    resource_retriever::resource_retriever
    tinyxml2::tinyxml2
    urdf::urdf
)

add_library(hsky_self_filtering_core_pipeline SHARED
  src/algorithms/check_group.cpp
)
set_target_properties(hsky_self_filtering_core_pipeline PROPERTIES EXPORT_NAME pipeline)
target_include_directories(hsky_self_filtering_core_pipeline PUBLIC ${PCL_INCLUDE_DIRS})
target_link_libraries(hsky_self_filtering_core_pipeline
  PUBLIC hsky_self_filtering_core_model ${PCL_LIBRARIES}
)
if(OpenMP_CXX_FOUND)
  target_link_libraries(hsky_self_filtering_core_pipeline PUBLIC OpenMP::OpenMP_CXX)
  target_compile_definitions(hsky_self_filtering_core_pipeline
    PUBLIC ROBOT_SELF_FILTER_USE_OPENMP=1)
endif()

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  foreach(test_name IN ITEMS test_geometry_modernization test_body_factory)
    ament_add_gtest(${test_name} test/geometry/${test_name}.cpp)
    target_link_libraries(${test_name} hsky_self_filtering_core_geometry)
  endforeach()

  foreach(test_name IN ITEMS test_model_build test_mesh_loading test_visual_ray_model)
    ament_add_gtest(${test_name} test/model/${test_name}.cpp)
    target_link_libraries(${test_name} hsky_self_filtering_core_model)
  endforeach()
  target_link_libraries(test_mesh_loading Boost::filesystem Boost::system)

  ament_add_gtest(test_mask_filter test/algorithms/test_mask_filter.cpp)
  target_link_libraries(test_mask_filter hsky_self_filtering_core_pipeline)

  ament_add_gtest(test_self_filter_frame_pipeline test/pipeline/test_self_filter_frame_pipeline.cpp)
  target_link_libraries(test_self_filter_frame_pipeline hsky_self_filtering_core_pipeline)

  ament_add_gtest(test_first_point_voxel_downsampler test/algorithms/test_first_point_voxel_downsampler.cpp)
  target_link_libraries(test_first_point_voxel_downsampler hsky_self_filtering_core_pipeline)

  add_executable(benchmark_self_filter tools/benchmark/benchmark_filter_engine.cpp)
  target_link_libraries(benchmark_self_filter hsky_self_filtering_core_pipeline)
  add_executable(mesh_scale_sanity tools/sanity/sanity_mesh_scale.cpp)
  target_link_libraries(mesh_scale_sanity hsky_self_filtering_core_model)
  install(TARGETS benchmark_self_filter mesh_scale_sanity
    DESTINATION lib/${PROJECT_NAME})
endif()

install(DIRECTORY include/ DESTINATION include)
install(TARGETS
  hsky_self_filtering_core_geometry
  hsky_self_filtering_core_model
  hsky_self_filtering_core_pipeline
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
  INCLUDES DESTINATION include
)
install(FILES README.md ../LICENSE ../NOTICE DESTINATION share/${PROJECT_NAME})

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(Boost Eigen3 PCL tf2)
if(OpenMP_CXX_FOUND)
  ament_export_dependencies(OpenMP)
endif()
ament_package()
