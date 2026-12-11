cmake_minimum_required(VERSION 3.16)

project(QMLCDash VERSION 0.1 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Qt6 REQUIRED COMPONENTS Quick SerialBus SerialPort Network)

qt_standard_project_setup(REQUIRES 6.8)

qt_add_executable(appQMLCDash
    main.cpp
)

qt_add_executable(vescCanSim
    tools/vesc_can_sim.cpp
)

qt_add_qml_module(appQMLCDash
    URI QMLCDash
    VERSION 1.0
    QML_FILES
    Main.qml
        SOURCES
            Backend/cancontroller.h Backend/cancontroller.cpp
            Backend/camerafeed.h Backend/camerafeed.cpp
            Backend/ml_debug_feed.h Backend/ml_debug_feed.cpp
            Backend/lidarfeed.h Backend/lidarfeed.cpp
            Backend/plannerfeed.h Backend/plannerfeed.cpp
            Backend/stl27lreader.h Backend/stl27lreader.cpp
            Backend/detectionmodel.h Backend/detectionmodel.cpp
            Backend/detectionfeed.h Backend/detectionfeed.cpp
            Backend/latencyprotocol.h
            Backend/latencyfeed.h Backend/latencyfeed.cpp
            Backend/dashboardcontroller.h Backend/dashboardcontroller.cpp
            Backend/drivestatemanager.h Backend/drivestatemanager.cpp
            Backend/motordataprocessor.h Backend/motordataprocessor.cpp

        QML_FILES
            UI/Dashboard/App.qml
            UI/Dashboard/SettingsPage.qml
            UI/Dashboard/MlDebugWindow.qml
            UI/Dashboard/VehicleExplorerPage.qml
            UI/Dashboard/WhatTheKartSeesPage.qml
            UI/Dashboard/LatencyPanel.qml
            UI/Dashboard/DetectionIcon.qml
            UI/Dashboard/dashboard/BatteryGauge.ui.qml
            UI/Dashboard/dashboard/CurrentDraw.ui.qml
            UI/Dashboard/dashboard/Dashboard.ui.qml
            UI/Dashboard/dashboard/DirectionButton.ui.qml
            UI/Dashboard/dashboard/Lights.ui.qml
            UI/Dashboard/dashboard/Lock.ui.qml
            UI/Dashboard/dashboard/Park.ui.qml
            UI/Dashboard/dashboard/Settings.ui.qml
            UI/Dashboard/dashboard/ShutDown.ui.qml
            UI/Dashboard/dashboard/Speedometer.ui.qml

        RESOURCES UI/Dashboard/images/CSU-Ram-Rev.png
                  UI/Dashboard/dashboard/Theme.js
                  UI/Dashboard/dashboard/KartGeometry.js
)

target_include_directories(appQMLCDash PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/Backend)


# Qt for iOS sets MACOSX_BUNDLE_GUI_IDENTIFIER automatically since Qt 6.1.
# If you are developing for iOS or macOS you should consider setting an
# explicit, fixed bundle identifier manually though.
set_target_properties(appQMLCDash PROPERTIES
#    MACOSX_BUNDLE_GUI_IDENTIFIER com.example.appQMLCDash
    MACOSX_BUNDLE_BUNDLE_VERSION ${PROJECT_VERSION}
    MACOSX_BUNDLE_SHORT_VERSION_STRING ${PROJECT_VERSION_MAJOR}.${PROJECT_VERSION_MINOR}
    MACOSX_BUNDLE TRUE
    WIN32_EXECUTABLE TRUE
)

target_link_libraries(appQMLCDash
    PRIVATE Qt6::Quick Qt${QT_VERSION_MAJOR}::SerialBus Qt6::Network Qt6::SerialPort
)

target_link_libraries(vescCanSim
    PRIVATE Qt6::Core Qt${QT_VERSION_MAJOR}::SerialBus
)

include(GNUInstallDirs)
install(TARGETS appQMLCDash
    BUNDLE DESTINATION .
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)

install(TARGETS vescCanSim
    BUNDLE DESTINATION .
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)
