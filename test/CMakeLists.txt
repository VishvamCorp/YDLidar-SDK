include_directories(..)
include_directories(.)

find_package(Threads REQUIRED)

set(PROJECT_TEST_NAME "lidar_test")
include_directories(${GTEST_INCLUDE_DIRS} ${COMMON_INCLUDES})

add_executable(${PROJECT_TEST_NAME} lidar_test.cpp lidar_test.h)
target_link_libraries(${PROJECT_TEST_NAME} ydlidar_sdk fmt::fmt ${GTEST_BOTH_LIBRARIES} Threads::Threads)

add_test(${PROJECT_TEST_NAME} ${PROJECT_TEST_NAME})

#############################################################################
# Replay: a recorded lidar stream played through a pseudo-terminal into CYdLidar.
add_library(ydlidar_replay_lib STATIC
    replay/Recording.cpp
    replay/PtyLidar.cpp
    replay/Replay.cpp)
target_include_directories(ydlidar_replay_lib PUBLIC replay)
target_compile_features(ydlidar_replay_lib PUBLIC cxx_std_20)
target_link_libraries(ydlidar_replay_lib PUBLIC ydlidar_sdk fmt::fmt Threads::Threads)

add_executable(ydlidar_replay replay/replay_main.cpp)
target_link_libraries(ydlidar_replay PRIVATE ydlidar_replay_lib)

add_executable(replay_test replay/test_replay.cpp)
target_compile_definitions(replay_test PRIVATE
    YDLIDAR_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/data"
    YDLIDAR_TEST_GOLDEN_DIR="${CMAKE_CURRENT_SOURCE_DIR}/golden")
target_link_libraries(replay_test PRIVATE ydlidar_replay_lib ${GTEST_BOTH_LIBRARIES})

add_test(NAME replay_test COMMAND replay_test)
set_tests_properties(replay_test PROPERTIES TIMEOUT 120)

#############################################################################
# TriangleFrameParser on byte arrays (and on the recorded X2 stream).
add_executable(triangle_parser_test parser/test_triangle_frame_parser.cpp)
target_compile_definitions(triangle_parser_test PRIVATE YDLIDAR_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/data")
target_link_libraries(triangle_parser_test PRIVATE ydlidar_replay_lib ${GTEST_BOTH_LIBRARIES})

add_test(NAME triangle_parser_test COMMAND triangle_parser_test)
