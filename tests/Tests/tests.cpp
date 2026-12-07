#include "tests.h"

#include <QDebug>

void Tests::runFlightTests(){

    DroneParameters drone;
    Environment environment;

    {
        environment.wind = { 0.0, 0.0, 0.0 };

        FlightModel model(drone, environment);

        FlightSegment segment =
            model.calculateSegment(
                { 0, 0, 0 },
                { 1, 0, 0 }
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
        environment.wind = { 2.0, 0.0, 0.0 };

        FlightModel model(drone, environment);

        FlightSegment segment =
            model.calculateSegment(
                { 0, 0, 0 },
                { 1, 0, 0 }
            );

        printTest("Test 2: Tailwind",
            segment.feasible &&
            almostEqual(segment.groundSpeed, 12.0) &&
            almostEqual(segment.timeSeconds, 10.0 / 12.0) &&
            almostEqual(segment.energyWh, 0.0462962963)
        );
    }
    {
        environment.wind = { 2.0, 0.0, 0.0 };

        FlightModel model(drone, environment);

        FlightSegment segment =
            model.calculateSegment(
                { 1, 0, 0 },
                { 0, 0, 0 }
            );

        printTest("Test 3: Headwind",
            segment.feasible &&
            almostEqual(segment.groundSpeed, 8.0) &&
            almostEqual(segment.timeSeconds, 1.25) &&
            almostEqual(segment.energyWh, 0.0694444444)
        );
    }
    {
        environment.wind = { 2.0, 0.0, 0.0 };

        FlightModel model(drone, environment);

        FlightSegment segment =
            model.calculateSegment(
                { 0, 0, 0 },
                { 0, 1, 0 }
            );

        printTest("Test 4: Crosswind",
            segment.feasible &&
            almostEqual(segment.groundSpeed, std::sqrt(96.0)) &&
            almostEqual(segment.timeSeconds, 10.0 / std::sqrt(96.0)) &&
            almostEqual(segment.energyWh, 0.0567011515)
        );
    }
    {
        environment.wind = { 0.0, 15.0, 0.0 };

        FlightModel model(drone, environment);

        FlightSegment segment =
            model.calculateSegment(
                { 0, 0, 0 },
                { 1, 0, 0 }
            );

        printTest("Test 5: Strong crosswind",
            !segment.feasible
        );
    }
    {
        environment.wind = { 0.0, 0.0, 0.0 };

        FlightModel model(drone, environment);

        FlightSegment segment =
            model.calculateSegment(
                { 0, 0, 0 },
                { 0, 0, 1 }
            );

        printTest("Test 6: Climbing",
            segment.feasible &&
            almostEqual(segment.groundSpeed, 10.0) &&
            almostEqual(segment.timeSeconds, 1.0) &&
            almostEqual(segment.energyWh, 300.0 / 3600.0)
        );
    }
    {
        environment.wind = { 2.0, 0.0, 0.0 };

        FlightModel model(drone, environment);

        Graph3D graph(5, 5, 5);

        int start = graph.toIndex({ 0, 0, 0 });
        int goal = graph.toIndex({ 4, 4, 4 });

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

        std::cout << "Distance (m):" << metrics.distanceMeters;
        std::cout << "Time (s):" << metrics.timeSeconds;
        std::cout << "Energy (Wh):" << metrics.energyWh;
        std::cout << "Battery enough:" << metrics.batteryEnough;
    }
    {
        DroneParameters lowBatteryDrone = drone;

        lowBatteryDrone.batteryCapacityWh = 0.1;

        environment.wind = { 0.0, 0.0, 0.0 };

        FlightModel model(lowBatteryDrone, environment);

        Graph3D graph(5, 5, 5);

        Route route = AStar::findPath(
            graph,
            graph.toIndex({ 0, 0, 0 }),
            graph.toIndex({ 4, 4, 4 })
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

void Tests::runRoutingTests() {

    DroneParameters drone;
    Environment environment;

    //тест на дистанцию
    {
        environment.wind = { 0.0, 0.0, 0.0 };

        FlightModel model(drone, environment);

        RoutingCost cost(
            model,
            OptimizationCriterion::Distance
        );

        Graph3D graph(5, 5, 5);

        Route route = WeightedAStar::findPath(
            graph,
            graph.toIndex({ 0, 0, 0 }),
            graph.toIndex({ 4, 4, 4 }),
            cost
        );

        printTest("Routing 1: Distance",
            route.found &&
            almostEqual(
                route.cost,
                40.0 * std::sqrt(3.0)
            )
        );
        std::cout << route.cost << std::endl;
    }

    //тест на время
    {
        environment.wind = { 2.0, 0.0, 0.0 };

        FlightModel model(drone, environment);

        RoutingCost cost(
            model,
            OptimizationCriterion::Time
        );

        Graph3D graph(5, 1, 1);

        Route route = WeightedAStar::findPath(
            graph,
            graph.toIndex({ 0, 0, 0 }),
            graph.toIndex({ 4, 0, 0 }),
            cost
        );

        printTest("Routing 2: time",
            route.found &&
            almostEqual(route.cost, 40.0 / 12.0)
        );
        std::cout << route.cost << std::endl;
    }

    // тест на энергию
    {
        environment.wind = { 2.0, 0.0, 0.0 };

        FlightModel model(drone, environment);

        RoutingCost cost(
            model,
            OptimizationCriterion::Energy
        );

        Graph3D graph(5, 1, 1);

        Route route = WeightedAStar::findPath(
            graph,
            graph.toIndex({ 0, 0, 0 }),
            graph.toIndex({ 4, 0, 0 }),
            cost
        );

        const double expectedEnergy =
            200.0 * (40.0 / 12.0) / 3600.0;

        printTest("Routing 3: Energy",
            route.found &&
            almostEqual(route.cost, expectedEnergy)
        );
        std::cout << route.cost << std::endl;
    }

    //тест на невозможное перемещение
    {
        environment.wind = { 0.0, 15.0, 0.0 };

        FlightModel model(drone, environment);

        RoutingCost cost(
            model,
            OptimizationCriterion::Energy
        );

        Graph3D graph(5, 1, 1);

        Route route = WeightedAStar::findPath(
            graph,
            graph.toIndex({ 0, 0, 0 }),
            graph.toIndex({ 4, 0, 0 }),
            cost
        );

        printTest("Routing 4: Impossible flight",
            !route.found
        );
    }

    //начало = конец тест
    {
        environment.wind = { 2.0, 0.0, 0.0 };

        FlightModel model(drone, environment);

        RoutingCost cost(
            model,
            OptimizationCriterion::Energy
        );

        Graph3D graph(5, 5, 5);

        const int start =
            graph.toIndex({ 2, 2, 2 });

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

    //перемещение в заблокироаную точку
    {
        environment.wind = { 0.0, 0.0, 0.0 };

        FlightModel model(drone, environment);

        RoutingCost cost(
            model,
            OptimizationCriterion::Energy
        );

        Graph3D graph(5, 5, 5);

        graph.setBlocked({ 4, 4, 4 });

        Route route = WeightedAStar::findPath(
            graph,
            graph.toIndex({ 0, 0, 0 }),
            graph.toIndex({ 4, 4, 4 }),
            cost
        );

        printTest("Routing 6: Blocked goal",
            !route.found
        );
    }

    //сравенение дайкстры и астар
    {
        environment.wind = { 4.0, 2.0, 0.0 };

        FlightModel model(drone, environment);

        Graph3D graph(10, 10, 5);

        for (int x = 3; x <= 5; ++x) {
            for (int y = 3; y <= 6; ++y) {
                for (int z = 0; z <= 2; ++z) {

                    graph.setBlocked({ x, y, z });
                }
            }
        }

        const int start =
            graph.toIndex({ 0, 0, 0 });

        const int goal =
            graph.toIndex({ 9, 9, 0 });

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

            std::cout << "Dijkstra cost:" << dijkstra.cost << std::endl;

            std::cout << "A* cost:" << astar.cost << std::endl;

            std::cout << "Dijkstra expanded:" << dijkstra.expandedNodes << std::endl;

            std::cout << "A* expanded:" << astar.expandedNodes << std::endl;
        }
    }


    {
        environment.wind = { 3.0, 1.0, 0.0 };

        FlightModel model(drone, environment);

        Graph3D graph(10, 10, 5);

        RoutingCost cost(
            model,
            OptimizationCriterion::Energy
        );

        Route route = WeightedAStar::findPath(
            graph,
            graph.toIndex({ 0, 0, 0 }),
            graph.toIndex({ 9, 9, 3 }),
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
        std::cout << route.cost << std::endl;
        std::cout << metrics.energyWh << std::endl;
    }


}

void Tests::groupA_check_fysics_model(const double payload, const Vector3D& wind, const Point3D& from, const Point3D& to) {

    DroneParameters parameters;
    Environment environment;

    environment.wind = wind;

    FlightModel model(parameters, environment, payload);

    FlightSegment segment = model.calculateSegment(from, to);

    std::cout << "Result test for group A check fysics model: " << segment.energyWh << std::endl;


}

void Tests::groupB_check_mission_planner(const double payload,
                                         const double batteryWh,
                                         const Vector3D& wind,
                                         const Point3D& from,
                                         const Point3D& to,
                                         const Point3D& locationRest) {

    Graph3D graph(10, 10, 10);
    //graph.setBlocked(locationRest);
    DroneParameters parameters;
    Environment environment;

    environment.wind = wind;

    Drone drone;
    drone.id = 1;
    drone.name = "Drone-01";
    drone.position = from;
    drone.basePosition = from;
    drone.batteryWh = batteryWh;
    drone.status = DroneStatus::Idle;

    Restaurant restaurant;
    restaurant.id = 1;
    restaurant.name = "VkusnoITochka";
    restaurant.location = locationRest;

    
    Customer customer;
    customer.id = 1;
    customer.name = "Vanek";
    customer.location = to;

    Order order;
    order.id = 1;
    order.restaurantId = restaurant.id;
    //order.restaurantId = 999;
    order.customerId = customer.id;
    order.payloadKG = payload;
    order.status = OrderStatus::Delivered;

    const DeliveryMission mission = MissionPlanner::plan(graph, environment, drone, customer, restaurant, order, OptimizationCriterion::Energy);
    std::cout << "Result test for group B check check mission planner: " << mission.failureReason << std::endl;
    std::cout << "Result test for group B check check mission planner  (Energy): " << mission.totalEnergyWh << std::endl;

}

void Tests::groupC_check_mission_planner(   const double payload,
                                            const double batteryWh,
                                            const Vector3D& wind,
                                            const Point3D& from,
                                            const Point3D& to,
                                            const Point3D& locationRest) {

    Graph3D graph(10, 10, 10);

    for (int y = 0; y < 10; ++y) {

        for (int z = 0; z < 10; ++z) {

            graph.setBlocked({ 1, y, z });

        }

    }
    
    DroneParameters parameters;
    Environment environment;

    environment.wind = wind;

    Drone drone;
    drone.id = 1;
    drone.name = "Drone-01";
    drone.position = from;
    drone.basePosition = from;
    drone.batteryWh = batteryWh;
    drone.status = DroneStatus::Idle;

    Restaurant restaurant;
    restaurant.id = 1;
    restaurant.name = "VkusnoITochka";
    restaurant.location = locationRest;


    Customer customer;
    customer.id = 1;
    customer.name = "Vanek";
    customer.location = to;

    Order order;
    order.id = 1;
    order.restaurantId = restaurant.id;

    order.customerId = customer.id;
    order.payloadKG = payload;


    const DeliveryMission mission = MissionPlanner::plan(graph, environment, drone, customer, restaurant, order, OptimizationCriterion::Distance);
    
    
    
    if (!mission.feasible)
    {
        std::cout << "Failure reason:" << mission.failureReason.c_str() << std::endl;
        return;
    }

    std::cout << "Number of legs:" << mission.legs.size() << std::endl;

    int legNumber = 1;


    for (const MissionLeg& leg : mission.legs)
    {
        std::cout << "----- LEG" << legNumber++ << "-----" << std::endl;

        std::cout << "Payload, kg:" << leg.payloadKG << std::endl;

        std::cout << "Distance, m:" << leg.metrics.distanceMeters << std::endl;

        std::cout << "Time, s:" << leg.metrics.timeSeconds << std::endl;

        std::cout << "Energy, Wh:" << leg.metrics.energyWh << std::endl;

        std::cout << "Vertices:" << leg.route.vertices.size() << std::endl;
    }

    std::cout << "===== TOTAL =====" << std::endl;

    std::cout << "Distance, m:" << mission.totalDistanceMeters << std::endl;

    std::cout << "Time, s:" << mission.totalTimeSeconds << std::endl;

    std::cout << "Energy, Wh:" << mission.totalEnergyWh << std::endl;

    std::cout << "Remaining battery, Wh:" << mission.remainingBatteryWh << std::endl;

    std::cout << "Remaining battery, %:" << mission.remainingBatteryWh / drone.parameters.batteryCapacityWh * 100.0 << std::endl;


}

/*
int Tests::testingDispecherDrone() {

    using namespace Test;

    int passed = 0;
    int total = 0;
    const auto check = [&](const char* description, bool condition) {
        ++total;
        passed += condition;
        std::cout << (condition ? "PASS " : "FAIL ") << description << '\n';
        };

    for (const auto criterion : { Criterion::Distance, Criterion::Time, Criterion::Energy }) {

        Scenario scenario;

        const std::vector<DispatchDecision> result = scenario.dispatch(criterion);
        const std::optional<DeliveryMission>& mission = result.at(0).mission;

        if (mission) {

            printMission("Criterion experiment", *mission);

        }

        if (criterion == Criterion::Time) {

            check("Time selects drone 20", mission && mission->idDrone == 20 &&
                metrics(*mission, 80.0, 3.2, 0.45));

        }
        else {
            check(criterion == Criterion::Distance ? "Distance selects drone 10" :
                "Energy selects drone 10",
                mission && mission->idDrone == 10 &&
                metrics(*mission, 40.0, 4.0, 850.0 / 3600.0));
        }
    }
    {
        Scenario scenario;
        scenario.drones[0].batteryWh = 40.2;
        const auto result = scenario.dispatch();
        check("Battery reserve covers all three legs",
            result.at(0).mission && result[0].mission->idDrone == 20 &&
            scenario.drones[0].status == DroneStatus::Idle);
    }
    {
        Scenario scenario;
        scenario.drones[0].parameters.maxPayloadKG = 0.25;
        const auto result = scenario.dispatch();
        check("Overweight drone is skipped", result.at(0).mission &&
            result[0].mission->idDrone == 20);
    }
    {
        Scenario scenario;
        scenario.drones[0].status = DroneStatus::Charging;
        const auto result = scenario.dispatch();
        check("Charging drone is skipped", result.at(0).mission && result[0].mission->idDrone == 20);
    }
    {
        Scenario scenario;
        scenario.graph.setBlocked({ 3, 0, 0 });
        const auto result = scenario.dispatch();
        check("Disconnected route leaves the order pending",
            result.at(0).status == DispatchStatus::NoFeasibleDrone &&
            scenario.orders[0].status == OrderStatus::Pending);
    }
    {
        Scenario scenario;
        scenario.orders[0].restaurantId = 99;
        const auto result = scenario.dispatch();
        check("Unknown restaurant is diagnosed",
            result.at(0).status == DispatchStatus::InvalidReferences &&
            scenario.orders[0].status == OrderStatus::Pending);
    }
    {
        Scenario scenario;
        scenario.drones[1] = scenario.drones[0];
        scenario.drones[0].id = 20;
        const auto result = scenario.dispatch();
        check("Equal costs select the smaller drone id", result.at(0).mission &&
            result[0].mission->idDrone == 10);
    }
    {
        Scenario scenario;
        scenario.orders.push_back(scenario.orders[0]);
        bool rejected = false;
        try {
            scenario.dispatch();
        }
        catch (const std::invalid_argument&) {
            rejected = true;
        }
        check("Duplicate IDs are rejected before reserving drones",
            rejected && scenario.drones[0].status == DroneStatus::Idle &&
            scenario.orders[0].status == OrderStatus::Pending);
    }
    {
        Scenario scenario;
        scenario.drones[0].parameters.airspeed = -1.0;
        const auto result = scenario.dispatch();
        check("Invalid aircraft model does not abort the batch", result.at(0).mission &&
            result[0].mission->idDrone == 20);
    }
    {
        Scenario scenario;
        scenario.drones.clear();
        const auto result = scenario.dispatch();
        check("Empty fleet leaves order pending", result.at(0).status == DispatchStatus::NoFeasibleDrone);
    }
    {
        Scenario scenario;
        scenario.orders[0].payloadKG = 0.0;
        const auto result = scenario.dispatch();
        const auto& mission = result.at(0).mission;
        if (mission) {
            printMission("Zero payload experiment", *mission);
        }
        check("Removing 0.5 kg subtracts exactly 50 J on the loaded leg",
            mission && metrics(*mission, 40.0, 4.0, 800.0 / 3600.0));
    }
    {
        Scenario scenario;
        scenario.drones[1].parameters.maxPayloadKG = 0.5;
        scenario.orders.push_back({ 102, 1, 2, 2.0 });
        Scenario heavyFirst = scenario;
        std::swap(heavyFirst.orders[0], heavyFirst.orders[1]);
        const auto lightFirstResult = scenario.dispatch();
        const auto heavyFirstResult = heavyFirst.dispatch();
        check("FIFO greedy example assigns one order; reversed queue assigns two",
            lightFirstResult.at(0).mission && !lightFirstResult.at(1).mission &&
            heavyFirstResult.at(0).mission && heavyFirstResult.at(1).mission &&
            heavyFirstResult[0].mission->idDrone == 10 &&
            heavyFirstResult[1].mission->idDrone == 20);
    }
    for (double mass : {0.5, 2.0}) {
        Scenario scenario;
        scenario.graph = Graph3D{ 10, 10, 1 };
        scenario.drones.resize(1);
        scenario.drones[0].position = scenario.drones[0].basePosition = { 0, 0, 0 };
        scenario.drones[0].batteryWh = 150.0;
        scenario.restaurants[0].location = { 6, 0, 0 };
        scenario.customers[0].location = { 6, 8, 0 };
        scenario.orders[0].payloadKG = mass;
        const auto result = scenario.dispatch(Criterion::Distance);
        const auto& mission = result.at(0).mission;
        const double seconds = 16.0 + 6.0 * std::sqrt(2.0);
        const double energy = (200.0 * seconds + 50.0 * mass * 8.0) / 3600.0;
        const char* label = mass == 0.5 ? "Reconstructed route with 0.5 kg" :
            "Reconstructed route with 2.0 kg";
        if (mission) {
            printMission(label, *mission);
        }
        check(label, mission && mission->legs.size() == 3 &&
            almostEqual(mission->totalDistanceMeters, 10.0 * seconds) &&
            almostEqual(mission->totalTimeSeconds, seconds) &&
            almostEqual(mission->totalEnergyWh, energy) &&
            almostEqual(mission->remainingBatteryWh, 150.0 - energy));
    }
    std::cout << passed << '/' << total << " checks passed\n";
    return passed == total ? 0 : 1;
};

*/

int Tests::testingDataBase(){

    using namespace Test;

    int total = 0;
    int passed = 0;
    const auto check = [&](const char* description, bool condition) {
        ++total;
        passed += condition;
        qDebug() << (condition ? "PASS " : "FAIL ") << description << '\n';
    };

    try {
        const QTemporaryDir temp;
        if (!temp.isValid()) {
            throw std::runtime_error("Cannot create temporary database directory");
        }
        const QString path = temp.filePath(QStringLiteral("dispatch.sqlite"));
        {
            const TestDatabase db(path, QStringLiteral("dispatch_write"));
            SqliteDispatchRepository repository(db.connection());
            Scenario scenario;

            const auto result = scenario.dispatch(repository);
            const auto stored = repository.loadAssignments();
            check("Two assignments are persisted and statuses are published",
                  stored.size() == 2 && result.size() == 2 &&
                  scenario.orders[0].status == OrderStatus::Assigned &&
                  scenario.orders[1].status == OrderStatus::Assigned &&
                  scenario.drones[0].status == DroneStatus::Reserved &&
                  scenario.drones[1].status == DroneStatus::Reserved);

            for (const auto& entry : stored) {
                qDebug()  << "order=" << entry.orderId
                          << " drone=" << entry.droneId << " distance=" << entry.distanceMeters
                          << " time=" << entry.timeSeconds << " energy=" << entry.energyWh
                          << " remaining=" << entry.remainingBatteryWh << '\n';
            }
            const auto& first = stored.at(0);
            const auto& second = stored.at(1);
            check("First mission matches the analytical values",
                  first.orderId == 101 && first.droneId == 10 && near(first.distanceMeters, 40.0) &&
                  near(first.timeSeconds, 4.0) && near(first.energyWh, 850.0 / 3600.0) &&
                  near(first.remainingBatteryWh, 200.0 - 850.0 / 3600.0));
            check("Second mission uses the other drone and preserves its metrics",
                  second.orderId == 102 && second.droneId == 20 && near(second.distanceMeters, 80.0) &&
                  near(second.timeSeconds, 8.0) && near(second.energyWh, 1650.0 / 3600.0) &&
                  near(second.remainingBatteryWh, 200.0 - 1650.0 / 3600.0));

            auto duplicate = result.at(0);
            duplicate.mission->idDrone = 99;
            check("SQLite rejects duplicate order IDs", rejectsBatch(repository, duplicate));
            duplicate.orderId = 199;
            duplicate.mission->idOrder = 199;
            duplicate.mission->idDrone = 10;
            check("SQLite rejects duplicate drone IDs", rejectsBatch(repository, duplicate));
            check("Constraint failures leave original rows in place",
                  repository.loadAssignments().size() == 2);
        }
        {
            const TestDatabase db(path, QStringLiteral("dispatch_reopen"));
            SqliteDispatchRepository repository(db.connection());
            Scenario restarted;
            restarted.orders.push_back({103, 1, 2, 0.5});
            const auto result = restarted.dispatch(repository);
            check("New connection restores assignments and prevents double booking",
                  result.size() == 1 && result.front().orderId == 103 &&
                  result.front().status == DispatchStatus::NoFeasibleDrone &&
                  restarted.orders[0].status == OrderStatus::Assigned &&
                  restarted.orders[1].status == OrderStatus::Assigned &&
                  restarted.orders[2].status == OrderStatus::Pending &&
                  restarted.drones[0].status == DroneStatus::Reserved &&
                  restarted.drones[1].status == DroneStatus::Reserved);

            restarted.orders[0].status = OrderStatus::InTransit;
            restarted.drones[0].status = DroneStatus::FlyingToCustomer;
            restarted.dispatch(repository);
            check("Restore preserves more advanced runtime statuses",
                  restarted.orders[0].status == OrderStatus::InTransit &&
                  restarted.drones[0].status == DroneStatus::FlyingToCustomer);
        }
        {
            const TestDatabase db(QStringLiteral(":memory:"), QStringLiteral("dispatch_rollback"));
            auto connection = db.connection();
            SqliteDispatchRepository repository(connection);
            TestDatabase::execute(connection, QStringLiteral(R"sql(
                CREATE TRIGGER reject_second_assignment
                BEFORE INSERT ON dispatch_assignments WHEN NEW.order_id = 102
                BEGIN SELECT RAISE(ABORT, 'test write failure'); END
            )sql"));

            Scenario scenario;
            bool failed = false;
            try {
                scenario.dispatch(repository);
            } catch (const std::runtime_error&) {
                failed = true;
            }
            check("Failure on second insert also rolls back the first insert",
                  failed && repository.loadAssignments().empty());
            check("Write failure leaves both orders and drones unchanged in memory",
                  scenario.orders[0].status == OrderStatus::Pending &&
                  scenario.orders[1].status == OrderStatus::Pending &&
                  scenario.drones[0].status == DroneStatus::Idle &&
                  scenario.drones[1].status == DroneStatus::Idle);

            TestDatabase::execute(connection, QStringLiteral("DROP TRIGGER reject_second_assignment"));
            scenario.dispatch(repository);
            check("Retry commits both assignments", repository.loadAssignments().size() == 2);
        }
        {
            const TestDatabase db(QStringLiteral(":memory:"), QStringLiteral("dispatch_no_match"));
            SqliteDispatchRepository repository(db.connection());
            Scenario scenario;
            scenario.drones.clear();
            const auto result = scenario.dispatch(repository);
            check("Unassigned decisions do not create database rows",
                  result.size() == 2 && result.front().status == DispatchStatus::NoFeasibleDrone &&
                  repository.loadAssignments().empty());
        }
    }
    catch (const std::exception& error) {
        std::cerr << "Unexpected exception: " << error.what() << '\n';
        return 1;
    }

    qDebug() << passed << '/' << total << " persistence checks passed\n";
    return passed == total ? 0 : 1;

}

bool near(double actual, double expected)
{
    return std::abs(actual - expected) < 1e-9;
}

bool rejectsBatch(SqliteDispatchRepository& repository, const DispatchDecision& decision){

    try {

        repository.saveAssignments({decision});

    }
    catch (const std::runtime_error&) {
        return true;
    }
    return false;

}
