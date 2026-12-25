cmake_minimum_required(VERSION 3.16)
project(mmp_algorithm LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(path_manager REQUIRED)

add_library(mmp_algorithm src/mmp_algorithm.cpp src/hosted_planner.cpp)
set_target_properties(mmp_algorithm PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_features(mmp_algorithm PUBLIC cxx_std_17)
target_include_directories(mmp_algorithm PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(mmp_algorithm PRIVATE path_manager::path_manager_lib)

if(BUILD_TESTING)
  find_package(ament_cmake_test REQUIRED)
  add_executable(mmp_algorithm_reference_test test/reference_test.cpp)
  target_link_libraries(mmp_algorithm_reference_test PRIVATE
    mmp_algorithm path_manager::path_manager_lib)
  ament_add_test(mmp_algorithm_reference_test
    COMMAND "$<TARGET_FILE:mmp_algorithm_reference_test>"
      "${path_manager_DIR}/../config/optimizer_params.yaml"
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
    ENV "PP_FM2_FORCE_CPU=1" "SWARM_DISABLE_FILE_LOGGING=1"
    TIMEOUT 180)
endif()

install(DIRECTORY include/ DESTINATION include)
install(TARGETS mmp_algorithm EXPORT export_mmp_algorithm
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
ament_export_targets(export_mmp_algorithm HAS_LIBRARY_TARGET)
ament_export_dependencies(path_manager)
ament_package()
