#include "mainwindow.h"

#include <QApplication>
#include <QDebug>
#include <cmath>

#include "core/Graph3D.h"
#include "core/AStar.h"
#include "core/DroneParameters.h"
#include "core/Environment.h"
#include "core/FlightModel.h"
#include "core/RouteEvaluator.h"

bool almostEqual(double actual,
                 double expected,
                 double epsilon = 1e-6)
{
    return std::abs(actual - expected) < epsilon;
}

void printTest(const char* name, bool passed)
{
    qDebug() << name
             << (passed ? "PASSED" : "FAILED");
}
void runFlightTests()
{
    DroneParameters drone;
    Environment environment;

    {
        environment.wind = {0.0, 0.0, 0.0};

        FlightModel model(drone, environment);

        FlightSegment segment =
            model.calculateSegment(
                {0, 0, 0},
                {1, 0, 0}
            );

        printTest("Test 1: No wind",
            segment.feasible &&
            almostEqual(segment.distanceMeters, 10.0) &&
            almostEqual(segment.groundSpeed, 10.0) &&
            almostEqual(segment.timeSeconds, 1.0) &&
            almostEqual(segment.energyWh, 200.0 / 3600.0)
        );
    }
    {
        environment.wind = {2.0, 0.0, 0.0};

        FlightModel model(drone, environment);

        FlightSegment segment =
            model.calculateSegment(
                {0, 0, 0},
                {1, 0, 0}
            );

        printTest("Test 2: Tailwind",
            segment.feasible &&
            almostEqual(segment.groundSpeed, 12.0) &&
            almostEqual(segment.timeSeconds, 10.0 / 12.0) &&
            almostEqual(segment.energyWh, 0.0462962963)
        );
    }
    {
        environment.wind = {2.0, 0.0, 0.0};

        FlightModel model(drone, environment);

        FlightSegment segment =
            model.calculateSegment(
                {1, 0, 0},
                {0, 0, 0}
            );

        printTest("Test 3: Headwind",
            segment.feasible &&
            almostEqual(segment.groundSpeed, 8.0) &&
            almostEqual(segment.timeSeconds, 1.25) &&
            almostEqual(segment.energyWh, 0.0694444444)
        );
    }
    {
        environment.wind = {2.0, 0.0, 0.0};

        FlightModel model(drone, environment);

        FlightSegment segment =
            model.calculateSegment(
                {0, 0, 0},
                {0, 1, 0}
            );

        printTest("Test 4: Crosswind",
            segment.feasible &&
            almostEqual(segment.groundSpeed, std::sqrt(96.0)) &&
            almostEqual(segment.timeSeconds, 10.0 / std::sqrt(96.0)) &&
            almostEqual(segment.energyWh, 0.0567011515)
        );
    }
    {
        environment.wind = {0.0, 15.0, 0.0};

        FlightModel model(drone, environment);

        FlightSegment segment =
            model.calculateSegment(
                {0, 0, 0},
                {1, 0, 0}
            );

        printTest("Test 5: Strong crosswind",
            !segment.feasible
        );
    }
    {
        environment.wind = {0.0, 0.0, 0.0};

        FlightModel model(drone, environment);

        FlightSegment segment =
            model.calculateSegment(
                {0, 0, 0},
                {0, 0, 1}
            );

        printTest("Test 6: Climbing",
            segment.feasible &&
            almostEqual(segment.groundSpeed, 10.0) &&
            almostEqual(segment.timeSeconds, 1.0) &&
            almostEqual(segment.energyWh, 300.0 / 3600.0)
        );
    }
    {
        environment.wind = {2.0, 0.0, 0.0};

        FlightModel model(drone, environment);

        Graph3D graph(5, 5, 5);

        int start = graph.toIndex({0, 0, 0});
        int goal = graph.toIndex({4, 4, 4});

        Route route =
            AStar::findPath(graph, start, goal);

        RouteMetrics metrics =
            RouteEvaluator::evaluate(
                graph,
                route,
                model
            );

        printTest("Test 7: Full route",
            route.found &&
            metrics.feasible &&
            metrics.batteryEnough &&
            almostEqual(metrics.distanceMeters,
                        40.0 * std::sqrt(3.0)) &&
            almostEqual(metrics.timeSeconds,
                        40.0 * std::sqrt(3.0) /
                        (2.0 / std::sqrt(3.0) +
                         std::sqrt(100.0 - 8.0 / 3.0))) &&
            almostEqual(metrics.energyWh,
                        300.0 * metrics.timeSeconds / 3600.0)
        );

        qDebug() << "Distance (m):" << metrics.distanceMeters;
        qDebug() << "Time (s):" << metrics.timeSeconds;
        qDebug() << "Energy (Wh):" << metrics.energyWh;
        qDebug() << "Battery enough:" << metrics.batteryEnough;
    }
    {
        DroneParameters lowBatteryDrone = drone;

        lowBatteryDrone.batteryCapacityWh = 0.1;

        environment.wind = {0.0, 0.0, 0.0};

        FlightModel model(lowBatteryDrone, environment);

        Graph3D graph(5, 5, 5);

        Route route = AStar::findPath(
            graph,
            graph.toIndex({0, 0, 0}),
            graph.toIndex({4, 4, 4})
        );

        RouteMetrics metrics =
            RouteEvaluator::evaluate(graph, route, model);

        printTest("Test 8: Insufficient battery",
            route.found &&
            metrics.feasible &&
            !metrics.batteryEnough
        );
    }
}

int main(int argc, char *argv[])
{
    QApplication app(argc, argv);

    runFlightTests();

    MainWindow w;
    w.show();
    return app.exec();
}
