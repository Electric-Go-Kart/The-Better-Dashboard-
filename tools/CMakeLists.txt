# Standalone build of the lidar driver and sensor/page tests (Qt Core, SerialPort, Network and Quick).
#   cmake -S tools -B build/lidar_harness -G Ninja -DCMAKE_PREFIX_PATH=<Qt>/gcc_64
#   cmake --build build/lidar_harness
cmake_minimum_required(VERSION 3.16)
project(LidarHarness LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(Qt6 REQUIRED COMPONENTS Core SerialPort Network Quick Test)

set(BACKEND ${CMAKE_CURRENT_SOURCE_DIR}/../Backend)
add_executable(lidarHarnessCli
    lidar_harness_cli.cpp
    ${BACKEND}/stl27lreader.cpp
    ${BACKEND}/lidarpipeline.cpp
)
target_include_directories(lidarHarnessCli PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/..)
target_compile_options(lidarHarnessCli PRIVATE -Wall -Wextra)
target_link_libraries(lidarHarnessCli PRIVATE Qt6::Core Qt6::SerialPort)
set_target_properties(lidarHarnessCli PROPERTIES AUTOMOC ON)

add_executable(sensorFeedTest sensor_feed_test.cpp
    ${BACKEND}/lidarfeed.cpp ${BACKEND}/lidarfeed.h
    ${BACKEND}/plannerfeed.cpp ${BACKEND}/plannerfeed.h)
target_include_directories(sensorFeedTest PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/..)
target_link_libraries(sensorFeedTest PRIVATE Qt6::Core Qt6::Network)
set_target_properties(sensorFeedTest PROPERTIES AUTOMOC ON)
enable_testing()
add_test(NAME sensorFeedTest COMMAND sensorFeedTest)

add_executable(plannerPageTest planner_page_test.cpp
    ${BACKEND}/lidarfeed.cpp ${BACKEND}/lidarfeed.h
    ${BACKEND}/plannerfeed.cpp ${BACKEND}/plannerfeed.h)
target_include_directories(plannerPageTest PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/..)
target_compile_definitions(plannerPageTest PRIVATE
    PAGE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../UI/Dashboard/WhatTheKartSeesPage.qml")
target_link_libraries(plannerPageTest PRIVATE Qt6::Quick Qt6::Network)
set_target_properties(plannerPageTest PROPERTIES AUTOMOC ON)
add_test(NAME plannerPageTest COMMAND plannerPageTest)
set_tests_properties(plannerPageTest PROPERTIES ENVIRONMENT "QT_QPA_PLATFORM=offscreen;QT_QUICK_BACKEND=software")

add_executable(dashboardDrawerTest dashboard_drawer_test.cpp
    ${BACKEND}/dashboardcontroller.cpp ${BACKEND}/dashboardcontroller.h
    ${BACKEND}/drivestatemanager.cpp ${BACKEND}/drivestatemanager.h
    ${BACKEND}/lidarfeed.cpp ${BACKEND}/lidarfeed.h
    ${BACKEND}/plannerfeed.cpp ${BACKEND}/plannerfeed.h)
target_include_directories(dashboardDrawerTest PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/..)
target_compile_definitions(dashboardDrawerTest PRIVATE
    APP_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../UI/Dashboard/App.qml")
target_link_libraries(dashboardDrawerTest PRIVATE Qt6::Quick Qt6::Network Qt6::Test)
set_target_properties(dashboardDrawerTest PROPERTIES AUTOMOC ON)
add_test(NAME dashboardDrawerTest COMMAND dashboardDrawerTest)
set_tests_properties(dashboardDrawerTest PROPERTIES ENVIRONMENT "QT_QPA_PLATFORM=offscreen;QT_QUICK_BACKEND=software")

add_executable(mlDebugWindowTest ml_debug_window_test.cpp
    ${BACKEND}/ml_debug_feed.cpp ${BACKEND}/ml_debug_feed.h
    ${BACKEND}/lidarfeed.cpp ${BACKEND}/lidarfeed.h
    ${BACKEND}/plannerfeed.cpp ${BACKEND}/plannerfeed.h)
target_include_directories(mlDebugWindowTest PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/..)
target_compile_definitions(mlDebugWindowTest PRIVATE
    DEBUG_PAGE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../UI/Dashboard/MlDebugWindow.qml"
    SETTINGS_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../UI/Dashboard/SettingsPage.qml")
target_link_libraries(mlDebugWindowTest PRIVATE Qt6::Quick Qt6::Network)
set_target_properties(mlDebugWindowTest PROPERTIES AUTOMOC ON)
add_test(NAME mlDebugWindowTest COMMAND mlDebugWindowTest)
set_tests_properties(mlDebugWindowTest PROPERTIES ENVIRONMENT "QT_QPA_PLATFORM=offscreen;QT_QUICK_BACKEND=software")
