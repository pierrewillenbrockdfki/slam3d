cmake_minimum_required(VERSION 3.1)

project(SLAM3D VERSION "3.0.0")
enable_testing()

include(slam3d-dependencies.cmake)
add_subdirectory(slam3d)

# Export the library interface
install(EXPORT slam3d-targets
	NAMESPACE slam3d::
	DESTINATION lib/cmake/slam3d
)

# Create and install the version file
include(CMakePackageConfigHelpers)
write_basic_package_version_file("slam3d-config-version.cmake"
	VERSION ${SLAM3D_VERSION}
	COMPATIBILITY SameMajorVersion
)

install(
	FILES
		slam3d-config.cmake
		slam3d-dependencies.cmake
		${PROJECT_BINARY_DIR}/slam3d-config-version.cmake
	DESTINATION
		lib/cmake/slam3d
)

# Install catkin package-manifest
install(
	FILES package.xml
	DESTINATION share/slam3d
)

# Generate test cases
enable_testing()
find_package(Boost COMPONENTS unit_test_framework REQUIRED)
include_directories (${Boost_INCLUDE_DIRS})

file(GLOB TEST_SRCS RELATIVE ${CMAKE_CURRENT_SOURCE_DIR} test/*.cpp)
foreach(testSrc ${TEST_SRCS})
	get_filename_component(testName ${testSrc} NAME_WE)
	add_executable(test_${testName} ${testSrc})
	target_link_libraries(test_${testName} ${Boost_LIBRARIES} core graph-boost sensor-pcl solver-g2o)
	target_compile_definitions(test_${testName} PRIVATE -DBOOST_TEST_DYN_LINK)
	add_test(${testName} test_${testName})
endforeach(testSrc)
