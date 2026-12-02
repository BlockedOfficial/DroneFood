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
#include "core/OptimizationCriterion.h"
#include "core/RoutingCost.h"
#include "core/WeightedDijkstra.h"
#include "core/WeightedAStar.h"

#include <chrono>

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

void runRoutingExperiment()
{
    Graph3D graph(20, 20, 5);

    DroneParameters drone;
    Environment environment;

    environment.wind = {4.0, 0.0, 0.0};

    FlightModel model(drone, environment);

    const int start =
        graph.toIndex({0, 10, 0});

    const int goal =
        graph.toIndex({19, 10, 0});

    // Создаём объёмное препятствие.
    for (int x = 8; x <= 11; ++x) {
        for (int y = 7; y <= 13; ++y) {
            for (int z = 0; z <= 1; ++z) {

                graph.setBlocked({x, y, z});
            }
        }
    }

    const OptimizationCriterion criteria[] = {
        OptimizationCriterion::Distance,
        OptimizationCriterion::Time,
        OptimizationCriterion::Energy
    };

    const char* names[] = {
        "Distance",
        "Time",
        "Energy"
    };

    for (int i = 0; i < 3; ++i) {

        RoutingCost routingCost(
            model,
            criteria[i]
        );

        const auto begin =
            std::chrono::steady_clock::now();

        Route route = WeightedAStar::findPath(
            graph,
            start,
            goal,
            routingCost
        );

        const auto end =
            std::chrono::steady_clock::now();

        const double elapsedMs =
            std::chrono::duration<double, std::milli>(
                end - begin
            ).count();

        RouteMetrics metrics =
            RouteEvaluator::evaluate(
                graph,
                route,
                model
            );

        qDebug() << "========================";
        qDebug() << "Criterion:" << names[i];

        qDebug() << "Route found:" << route.found;
        qDebug() << "Feasible:" << metrics.feasible;

        qDebug() << "Route cost:" << route.cost;
        qDebug() << "Vertices:" << route.vertices.size();

        qDebug() << "Expanded:" << route.expandedNodes;

        qDebug() << "Distance (m):"
                 << metrics.distanceMeters;

        qDebug() << "Flight time (s):"
                 << metrics.timeSeconds;

        qDebug() << "Energy (Wh):"
                 << metrics.energyWh;

        qDebug() << "Battery enough:"
                 << metrics.batteryEnough;

        qDebug() << "Search time (ms):"
                 << elapsedMs;

        qDebug() << "Route points:";

        for (int index : route.vertices) {

            const Point3D point =
                graph.fromIndex(index);

            qDebug() << point.x
                     << point.y
                     << point.z;
        }
    }
}

void runRoutingExperiment2(){

    Graph3D graph(7, 5, 2);

    DroneParameters drone;
    Environment environment;

    drone.airspeed = 10.0;
    drone.cruisePower = 200.0;
    drone.climbExtraPower = 300.0;

    environment.wind = {0.0, 0.0, 0.0};
    environment.cellSizeMeters = 10.0;

    FlightModel model(drone, environment);

    const int start =
        graph.toIndex({0, 2, 0});

    const int goal =
        graph.toIndex({6, 2, 0});

    // Создаём препятствие.
    for (int y = 1; y <= 3; ++y) {
        graph.setBlocked({3, y, 0});
    }

    const OptimizationCriterion criteria[] = {
        OptimizationCriterion::Distance,
        OptimizationCriterion::Time,
        OptimizationCriterion::Energy
    };

    const char* names[] = {
        "Distance",
        "Time",
        "Energy"
    };

    for (int i = 0; i < 3; ++i) {

        RoutingCost routingCost(
            model,
            criteria[i]
        );

        const auto begin =
            std::chrono::steady_clock::now();

        Route route = WeightedAStar::findPath(
            graph,
            start,
            goal,
            routingCost
        );

        const auto end =
            std::chrono::steady_clock::now();

        const double elapsedMs =
            std::chrono::duration<double, std::milli>(
                end - begin
            ).count();

        RouteMetrics metrics =
            RouteEvaluator::evaluate(
                graph,
                route,
                model
            );

        qDebug() << "========================";
        qDebug() << "Criterion:" << names[i];

        qDebug() << "Route found:" << route.found;
        qDebug() << "Feasible:" << metrics.feasible;

        qDebug() << "Route cost:" << route.cost;
        qDebug() << "Vertices:" << route.vertices.size();

        qDebug() << "Expanded:" << route.expandedNodes;

        qDebug() << "Distance (m):"
                 << metrics.distanceMeters;

        qDebug() << "Flight time (s):"
                 << metrics.timeSeconds;

        qDebug() << "Energy (Wh):"
                 << metrics.energyWh;

        qDebug() << "Battery enough:"
                 << metrics.batteryEnough;

        qDebug() << "Search time (ms):"
                 << elapsedMs;

        qDebug() << "Route points:";

        for (int index : route.vertices) {

            const Point3D point =
                graph.fromIndex(index);

            qDebug() << point.x
                     << point.y
                     << point.z;
        }
    }

}

void runRoutingTests()
{
    DroneParameters drone;
    Environment environment;


    {
        environment.wind = {0.0, 0.0, 0.0};

        FlightModel model(drone, environment);

        RoutingCost cost(
            model,
            OptimizationCriterion::Distance
        );

        Graph3D graph(5, 5, 5);

        Route route = WeightedAStar::findPath(
            graph,
            graph.toIndex({0, 0, 0}),
            graph.toIndex({4, 4, 4}),
            cost
        );

        printTest("Routing 1: Distance",
            route.found &&
            almostEqual(
                route.cost,
                40.0 * std::sqrt(3.0)
            )
        );
        qDebug() << route.cost;
    }


    {
        environment.wind = {2.0, 0.0, 0.0};

        FlightModel model(drone, environment);

        RoutingCost cost(
            model,
            OptimizationCriterion::Time
        );

        Graph3D graph(5, 1, 1);

        Route route = WeightedAStar::findPath(
            graph,
            graph.toIndex({0, 0, 0}),
            graph.toIndex({4, 0, 0}),
            cost
        );

        printTest("Routing 2: time",
            route.found &&
            almostEqual(route.cost, 40.0 / 12.0)
        );
        qDebug() << route.cost;
    }


    {
        environment.wind = {2.0, 0.0, 0.0};

        FlightModel model(drone, environment);

        RoutingCost cost(
            model,
            OptimizationCriterion::Energy
        );

        Graph3D graph(5, 1, 1);

        Route route = WeightedAStar::findPath(
            graph,
            graph.toIndex({0, 0, 0}),
            graph.toIndex({4, 0, 0}),
            cost
        );

        const double expectedEnergy =
            200.0 * (40.0 / 12.0) / 3600.0;

        printTest("Routing 3: Energy",
            route.found &&
            almostEqual(route.cost, expectedEnergy)
        );
        qDebug() << route.cost;
    }


    {
        environment.wind = {0.0, 15.0, 0.0};

        FlightModel model(drone, environment);

        RoutingCost cost(
            model,
            OptimizationCriterion::Energy
        );

        Graph3D graph(5, 1, 1);

        Route route = WeightedAStar::findPath(
            graph,
            graph.toIndex({0, 0, 0}),
            graph.toIndex({4, 0, 0}),
            cost
        );

        printTest("Routing 4: Impossible flight",
            !route.found
        );
    }


    {
        environment.wind = {2.0, 0.0, 0.0};

        FlightModel model(drone, environment);

        RoutingCost cost(
            model,
            OptimizationCriterion::Energy
        );

        Graph3D graph(5, 5, 5);

        const int start =
            graph.toIndex({2, 2, 2});

        Route route = WeightedAStar::findPath(
            graph,
            start,
            start,
            cost
        );

        printTest("Routing 5: Start equals goal",
            route.found &&
            route.vertices.size() == 1 &&
            almostEqual(route.cost, 0.0)
        );
    }


    {
        environment.wind = {0.0, 0.0, 0.0};

        FlightModel model(drone, environment);

        RoutingCost cost(
            model,
            OptimizationCriterion::Energy
        );

        Graph3D graph(5, 5, 5);

        graph.setBlocked({4, 4, 4});

        Route route = WeightedAStar::findPath(
            graph,
            graph.toIndex({0, 0, 0}),
            graph.toIndex({4, 4, 4}),
            cost
        );

        printTest("Routing 6: Blocked goal",
            !route.found
        );
    }


    {
        environment.wind = {4.0, 2.0, 0.0};

        FlightModel model(drone, environment);

        Graph3D graph(10, 10, 5);

        for (int x = 3; x <= 5; ++x) {
            for (int y = 3; y <= 6; ++y) {
                for (int z = 0; z <= 2; ++z) {

                    graph.setBlocked({x, y, z});
                }
            }
        }

        const int start =
            graph.toIndex({0, 0, 0});

        const int goal =
            graph.toIndex({9, 9, 0});

        const OptimizationCriterion criteria[] = {
            OptimizationCriterion::Distance,
            OptimizationCriterion::Time,
            OptimizationCriterion::Energy
        };

        const char* names[] = {
            "Routing 7a: Dijkstra vs A* Distance",
            "Routing 7b: Dijkstra vs A* Time",
            "Routing 7c: Dijkstra vs A* Energy"
        };

        for (int i = 0; i < 3; ++i) {

            RoutingCost cost(model, criteria[i]);

            Route dijkstra =
                WeightedDijkstra::findPath(
                    graph, start, goal, cost
                );

            Route astar =
                WeightedAStar::findPath(
                    graph, start, goal, cost
                );

            printTest(names[i],
                dijkstra.found &&
                astar.found &&
                almostEqual(
                    dijkstra.cost,
                    astar.cost
                )
            );

            qDebug() << "Dijkstra cost:" << dijkstra.cost;

            qDebug() << "A* cost:" << astar.cost;

            qDebug() << "Dijkstra expanded:" << dijkstra.expandedNodes;

            qDebug() << "A* expanded:" << astar.expandedNodes;
        }
    }


    {
        environment.wind = {3.0, 1.0, 0.0};

        FlightModel model(drone, environment);

        Graph3D graph(10, 10, 5);

        RoutingCost cost(
            model,
            OptimizationCriterion::Energy
        );

        Route route = WeightedAStar::findPath(
            graph,
            graph.toIndex({0, 0, 0}),
            graph.toIndex({9, 9, 3}),
            cost
        );

        RouteMetrics metrics =
            RouteEvaluator::evaluate(
                graph,
                route,
                model
            );

        printTest("Routing 8: Cost consistency",
            route.found &&
            metrics.feasible &&
            almostEqual(
                route.cost,
                metrics.energyWh
            )
        );
        qDebug() << route.cost;
        qDebug() << metrics.energyWh;
    }


}
int main(int argc, char *argv[])
{
    QApplication app(argc, argv);

    //runFlightTests();

   // runRoutingTests();

    runRoutingExperiment2();

    MainWindow w;
    w.show();
    return app.exec();
}
