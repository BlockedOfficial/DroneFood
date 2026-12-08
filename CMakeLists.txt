cmake_minimum_required(VERSION 3.5)

project(DroneFood VERSION 0.1 LANGUAGES CXX)

set(CMAKE_INCLUDE_CURRENT_DIR ON)

set(CMAKE_AUTOUIC ON)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(QT NAMES Qt6 Qt5 REQUIRED COMPONENTS Widgets Sql)
find_package(Qt${QT_VERSION_MAJOR} REQUIRED COMPONENTS Widgets Sql)

set(MODEL_SOURCES
        core/Graph3D.cpp
        core/Graph3D.h
        core/Point3D.h
        core/Dijkstra.h
        core/Dijkstra.cpp
        core/Route.h
        core/Astar.h
        core/Astar.cpp
        core/Edge.h
        core/Vector3D.h
        core/DroneParameters.h
        core/Environment.h
        core/FlightSegment.h
        core/FlightModel.h
        core/FlightModel.cpp
        core/RouteMetrics.h
        core/RouteEvaluator.h
        core/RouteEvaluator.cpp
        core/OptimizationCriterion.h
        core/RoutingCost.h
        core/RoutingCost.cpp
        core/WeightedDijkstra.h
        core/WeightedDijkstra.cpp
        core/WeightedAstar.h
        core/WeightedAstar.cpp
        domain/DroneStatus.h
        domain/Drone.h
        domain/Restaurant.h
        domain/Customer.h
        domain/OrderStatus.h
        domain/Order.h
        domain/MissionLeg.h
        domain/DeliveryMission.h
        domain/MissionPlanner.h
        domain/MissionPlanner.cpp
        domain/DroneDispatcher.h
        domain/DroneDispatcher.cpp
        domain/MissionPhase.h
)

set(STORAGE_SOURCES
        storage/SqliteDispatchRepository.h
        storage/SqliteDispatchRepository.cpp
        storage/PersistentDispatcher.h
        storage/PersistentDispatcher.cpp
        storage/MissionLifecycle.h
        storage/MissionLifecycle.cpp
)

set(SIMULATION_SOURCES
        simulation/DeliverySimulator.h
        simulation/DeliverySimulator.cpp

)

set(PROJECT_SOURCES
        main.cpp
        mainwindow.cpp
        mainwindow.h
        mainwindow.ui
        ${MODEL_SOURCES}
        ${STORAGE_SOURCES}
        ${SIMULATION_SOURCES}
        tests/Experiments/Experiments.h
        tests/Experiments/Experiments.cpp
        tests/Tests/tests.h
        tests/Tests/tests.cpp
)

if(${QT_VERSION_MAJOR} GREATER_EQUAL 6)
    qt_add_executable(DroneFood
        MANUAL_FINALIZATION
        ${PROJECT_SOURCES}
    )
# Define target properties for Android with Qt 6 as:
#    set_property(TARGET DroneFood APPEND PROPERTY QT_ANDROID_PACKAGE_SOURCE_DIR
#                 ${CMAKE_CURRENT_SOURCE_DIR}/android)
# For more information, see https://doc.qt.io/qt-6/qt-add-executable.html#target-creation
else()
    if(ANDROID)
        add_library(DroneFood SHARED
            ${PROJECT_SOURCES}
        )
# Define properties for Android with Qt 5 after find_package() calls as:
#    set(ANDROID_PACKAGE_SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/android")
    else()
        add_executable(DroneFood
            ${PROJECT_SOURCES}
        )
    endif()
endif()

target_link_libraries(DroneFood PRIVATE Qt${QT_VERSION_MAJOR}::Widgets Qt${QT_VERSION_MAJOR}::Sql)

set_target_properties(DroneFood PROPERTIES
    MACOSX_BUNDLE_GUI_IDENTIFIER my.example.com
    MACOSX_BUNDLE_BUNDLE_VERSION ${PROJECT_VERSION}
    MACOSX_BUNDLE_SHORT_VERSION_STRING ${PROJECT_VERSION_MAJOR}.${PROJECT_VERSION_MINOR}
    MACOSX_BUNDLE TRUE
    WIN32_EXECUTABLE TRUE
)

install(TARGETS DroneFood
    BUNDLE DESTINATION .
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR})

if(QT_VERSION_MAJOR EQUAL 6)
    qt_finalize_executable(DroneFood)
endif()
