cmake_minimum_required(VERSION 3.16)
project(DashboardTests LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(Qt6 REQUIRED COMPONENTS Core Network Quick Test)

set(REPO_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/..)
set(BACKEND ${REPO_ROOT}/Backend)
enable_testing()

add_executable(sensorFeedTest backend/sensor_feed_test.cpp
    ${BACKEND}/lidarfeed.cpp ${BACKEND}/lidarfeed.h
    ${BACKEND}/plannerfeed.cpp ${BACKEND}/plannerfeed.h)
target_include_directories(sensorFeedTest PRIVATE ${REPO_ROOT})
target_link_libraries(sensorFeedTest PRIVATE Qt6::Core Qt6::Network)
set_target_properties(sensorFeedTest PROPERTIES AUTOMOC ON)
add_test(NAME sensorFeedTest COMMAND sensorFeedTest)

add_executable(latencyFeedTest backend/latency_feed_test.cpp
    ${BACKEND}/latencyfeed.cpp ${BACKEND}/latencyfeed.h ${BACKEND}/latencyprotocol.h
    ${BACKEND}/detectionfeed.cpp ${BACKEND}/detectionfeed.h
    ${BACKEND}/detectionmodel.cpp ${BACKEND}/detectionmodel.h)
target_include_directories(latencyFeedTest PRIVATE ${REPO_ROOT})
target_link_libraries(latencyFeedTest PRIVATE Qt6::Core Qt6::Network Qt6::Test)
set_target_properties(latencyFeedTest PROPERTIES AUTOMOC ON)
add_test(NAME latencyFeedTest COMMAND latencyFeedTest)

add_executable(plannerPageTest ui/planner_page_test.cpp
    ${BACKEND}/lidarfeed.cpp ${BACKEND}/lidarfeed.h
    ${BACKEND}/plannerfeed.cpp ${BACKEND}/plannerfeed.h)
target_include_directories(plannerPageTest PRIVATE ${REPO_ROOT})
target_compile_definitions(plannerPageTest PRIVATE
    PAGE_PATH="${REPO_ROOT}/UI/Dashboard/WhatTheKartSeesPage.qml")
target_link_libraries(plannerPageTest PRIVATE Qt6::Quick Qt6::Network)
set_target_properties(plannerPageTest PROPERTIES AUTOMOC ON)
add_test(NAME plannerPageTest COMMAND plannerPageTest)
set_tests_properties(plannerPageTest PROPERTIES ENVIRONMENT "QT_QPA_PLATFORM=offscreen;QT_QUICK_BACKEND=software")

add_executable(dashboardDrawerTest ui/dashboard_drawer_test.cpp
    ${BACKEND}/dashboardcontroller.cpp ${BACKEND}/dashboardcontroller.h
    ${BACKEND}/drivestatemanager.cpp ${BACKEND}/drivestatemanager.h
    ${BACKEND}/lidarfeed.cpp ${BACKEND}/lidarfeed.h
    ${BACKEND}/plannerfeed.cpp ${BACKEND}/plannerfeed.h
    ${BACKEND}/latencyfeed.cpp ${BACKEND}/latencyfeed.h)
target_include_directories(dashboardDrawerTest PRIVATE ${REPO_ROOT})
target_compile_definitions(dashboardDrawerTest PRIVATE
    APP_PATH="${REPO_ROOT}/UI/Dashboard/App.qml")
target_link_libraries(dashboardDrawerTest PRIVATE Qt6::Quick Qt6::Network Qt6::Test)
set_target_properties(dashboardDrawerTest PROPERTIES AUTOMOC ON)
add_test(NAME dashboardDrawerTest COMMAND dashboardDrawerTest)
set_tests_properties(dashboardDrawerTest PROPERTIES ENVIRONMENT "QT_QPA_PLATFORM=offscreen;QT_QUICK_BACKEND=software")

add_executable(mlDebugWindowTest ui/ml_debug_window_test.cpp
    ${BACKEND}/ml_debug_feed.cpp ${BACKEND}/ml_debug_feed.h
    ${BACKEND}/lidarfeed.cpp ${BACKEND}/lidarfeed.h
    ${BACKEND}/plannerfeed.cpp ${BACKEND}/plannerfeed.h
    ${BACKEND}/latencyfeed.cpp ${BACKEND}/latencyfeed.h)
target_include_directories(mlDebugWindowTest PRIVATE ${REPO_ROOT})
target_compile_definitions(mlDebugWindowTest PRIVATE
    DEBUG_PAGE_PATH="${REPO_ROOT}/UI/Dashboard/MlDebugWindow.qml"
    SETTINGS_PATH="${REPO_ROOT}/UI/Dashboard/SettingsPage.qml")
target_link_libraries(mlDebugWindowTest PRIVATE Qt6::Quick Qt6::Network)
set_target_properties(mlDebugWindowTest PROPERTIES AUTOMOC ON)
add_test(NAME mlDebugWindowTest COMMAND mlDebugWindowTest)
set_tests_properties(mlDebugWindowTest PROPERTIES ENVIRONMENT "QT_QPA_PLATFORM=offscreen;QT_QUICK_BACKEND=software")
