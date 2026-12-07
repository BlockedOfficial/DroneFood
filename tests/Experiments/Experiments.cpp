#include "Experiments.h"


void Experiments::runRoutingExperiment() {

    Graph3D graph(20, 20, 5);

    DroneParameters drone;
    Environment environment;

    environment.wind = { 4.0, 0.0, 0.0 };

    FlightModel model(drone, environment);

    const int start = graph.toIndex({ 0, 10, 0 });

    const int goal = graph.toIndex({ 19, 10, 0 });

    //препятствие
    for (int x = 8; x <= 11; ++x) {
        for (int y = 7; y <= 13; ++y) {
            for (int z = 0; z <= 1; ++z) {

                graph.setBlocked({ x, y, z });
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

        const auto begin = std::chrono::steady_clock::now();

        Route route = WeightedAStar::findPath(

            graph,
            start,
            goal,
            routingCost

        );

        const auto end = std::chrono::steady_clock::now();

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

        std::cout << "========================";
        std::cout << "Criterion:" << names[i];

        std::cout << "Route found:" << route.found;
        std::cout << "Feasible:" << metrics.feasible;
        std::cout << "Route cost:" << route.cost;
        std::cout << "Vertices:" << route.vertices.size();
        std::cout << "Expanded:" << route.expandedNodes;
        std::cout << "Distance (m):" << metrics.distanceMeters;
        std::cout << "Flight time (s):" << metrics.timeSeconds;
        std::cout << "Energy (Wh):" << metrics.energyWh;
        std::cout << "Battery enough:" << metrics.batteryEnough;
        std::cout << "Search time (ms):" << elapsedMs;
        std::cout << "Route points:";

        for (int index : route.vertices) {

            const Point3D point =
                graph.fromIndex(index);

            std::cout << point.x
                << point.y
                << point.z;
        }
    }
}

void Experiments::runRoutingExperiment2() {

    Graph3D graph(7, 5, 2);

    DroneParameters drone;
    Environment environment;

    drone.airspeed = 10.0;
    drone.cruisePower = 200.0;
    drone.climbExtraPower = 300.0;

    environment.wind = { 0.0, 0.0, 0.0 };
    environment.cellSizeMeters = 10.0;

    FlightModel model(drone, environment);

    const int start = graph.toIndex({ 0, 2, 0 });

    const int goal = graph.toIndex({ 6, 2, 0 });

    //препятствие
    for (int y = 1; y <= 3; ++y) {

        graph.setBlocked({ 3, y, 0 });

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

        std::cout << "========================" << std::endl;
        std::cout << "Criterion:" << names[i] << std::endl;

        std::cout << "Route found:" << route.found << std::endl;
        std::cout << "Feasible:" << metrics.feasible << std::endl;

        std::cout << "Route cost:" << route.cost << std::endl;
        std::cout << "Vertices:" << route.vertices.size() << std::endl;

        std::cout << "Expanded:" << route.expandedNodes << std::endl;

        std::cout << "Distance (m):" << metrics.distanceMeters << std::endl;

        std::cout << "Flight time (s):" << metrics.timeSeconds << std::endl;

        std::cout << "Energy (Wh):" << metrics.energyWh << std::endl;

        std::cout << "Battery enough:" << metrics.batteryEnough << std::endl;

        std::cout << "Search time (ms):" << elapsedMs << std::endl;

        std::cout << "Route points:" << std::endl;

        for (int index : route.vertices) {

            const Point3D point = graph.fromIndex(index);

            std::cout   << point.x
                        << point.y
                        << point.z << std::endl;
        }
    }

}

void Experiments::runMissionExperement() {

    Graph3D graph(15, 15, 30);

    Environment environment;

    environment.wind = { 0.0, 0.0, 0.0 };

    environment.cellSizeMeters = 10.0;

    // Создаём дрон.

    Drone drone;

    drone.id = 1;

    drone.name = "Drone-01";

    drone.position = { 0, 0, 0 };

    drone.basePosition = { 0, 0, 0 };

    drone.batteryWh = 150.0;

    drone.parameters.airspeed = 10.0;

    drone.parameters.cruisePower = 200.0;

    drone.parameters.climbExtraPower = 100.0;

    drone.parameters.batteryCapacityWh = 200.0;

    drone.parameters.batteryReserve = 0.20;

    drone.parameters.maxPayloadKG = 3.0;

    drone.parameters.payloadPowerPerKG = 50.0;

    // Создаём ресторан.

    Restaurant restaurant;

    restaurant.id = 1;

    restaurant.name = "VkusnoITochka";

    restaurant.location = { 6, 0, 0 };

    // Создаём клиента.

    Customer customer;

    customer.id = 1;

    customer.name = "Vanek";

    customer.location = { 6, 8, 0 };

    // Создаём заказ.

    Order order;

    order.id = 1;

    order.restaurantId = restaurant.id;

    order.customerId = customer.id;

    order.payloadKG = 2.0;

    // Планируем миссию.

    const DeliveryMission mission = MissionPlanner::plan(

        graph,
        environment,
        drone,
        customer,
        restaurant,
        order,
        OptimizationCriterion::Energy

    );

    std::cout << "===== MISSION EXPERIMENT =====" << std::endl;

    std::cout << "Drone ID:" << mission.idDrone << std::endl;

    std::cout << "Order ID:" << mission.idOrder << std::endl;

    std::cout << "Feasible:" << mission.feasible << std::endl;

    std::cout << "Battery before:" << drone.batteryWh << std::endl;

    std::cout << "Available energy:" << drone.availableEnergyWh() << std::endl;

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