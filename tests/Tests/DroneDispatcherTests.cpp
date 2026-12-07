#include "../domain/DroneDispatcher.h"

#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <utility>

namespace {

using Criterion = OptimizationCriterion;

struct Scenario {
    Graph3D graph{5, 1, 1};
    Environment environment{{0.0, 0.0, 0.0}, 10.0};
    std::vector<Drone> drones{2};
    std::vector<Order> orders{{101, 1, 2, 0.5}};
    std::vector<Restaurant> restaurants{{1, "Restaurant", {2, 0, 0}}};
    std::vector<Customer> customers{{2, "Customer", {4, 0, 0}}};

    Scenario()
    {
        drones[0].id = 10;
        drones[0].position = drones[0].basePosition = {2, 0, 0};
        drones[1].id = 20;
        drones[1].position = drones[1].basePosition = {0, 0, 0};
        drones[1].parameters.airspeed = 25.0;
        drones[1].parameters.cruisePower = 500.0;
    }

    std::vector<DispatchDecision> dispatch(Criterion criterion = Criterion::Energy)
    {
        return DroneDispatcher::dispatch(
            graph, environment, drones, orders, restaurants, customers, criterion);
    }
};

bool near(double actual, double expected)
{
    return std::abs(actual - expected) < 1e-9;
}

bool metrics(const DeliveryMission& mission, double distance, double time, double energy)
{
    return mission.legs.size() == 3 && near(mission.totalDistanceMeters, distance) &&
           near(mission.totalTimeSeconds, time) && near(mission.totalEnergyWh, energy) &&
           near(mission.remainingBatteryWh, 200.0 - energy);
}

void printMission(const char* label, const DeliveryMission& mission)
{
    std::cout << std::fixed << std::setprecision(9)
              << label << ": drone=" << mission.idDrone << " distance="
              << mission.totalDistanceMeters << " m time=" << mission.totalTimeSeconds
              << " s energy=" << mission.totalEnergyWh << " Wh remaining="
              << mission.remainingBatteryWh << " Wh\n";
}

} // namespace

int main()
{
    int passed = 0;
    int total = 0;
    const auto check = [&](const char* description, bool condition) {
        ++total;
        passed += condition;
        std::cout << (condition ? "PASS " : "FAIL ") << description << '\n';
    };

    for (const auto criterion : {Criterion::Distance, Criterion::Time, Criterion::Energy}) {
        Scenario scenario;
        const auto result = scenario.dispatch(criterion);
        const auto& mission = result.at(0).mission;
        if (mission) {
            printMission("Criterion experiment", *mission);
        }
        if (criterion == Criterion::Time) {
            check("Time selects drone 20", mission && mission->idDrone == 20 &&
                  metrics(*mission, 80.0, 3.2, 0.45));
        } else {
            check(criterion == Criterion::Distance ? "Distance selects drone 10" :
                  "Energy selects drone 10",
                  mission && mission->idDrone == 10 &&
                  metrics(*mission, 40.0, 4.0, 850.0 / 3600.0));
        }
    }
    {
        Scenario scenario;
        scenario.orders.push_back({99, 1, 2, 0.5});
        scenario.orders.push_back({102, 1, 2, 0.5});
        const auto result = scenario.dispatch();
        check("FIFO, no double booking, third order stays pending", result.size() == 3 &&
              result[0].orderId == 101 && result[0].mission && result[0].mission->idDrone == 10 &&
              result[1].orderId == 99 && result[1].mission && result[1].mission->idDrone == 20 &&
              result[2].status == DispatchStatus::NoFeasibleDrone &&
              !result[2].mission && scenario.orders[2].status == OrderStatus::Pending);
        check("Dispatch reserves both drones and assigns the first two orders",
              scenario.drones[0].status == DroneStatus::Reserved &&
              scenario.drones[1].status == DroneStatus::Reserved &&
              scenario.orders[0].status == OrderStatus::Assigned &&
              scenario.orders[1].status == OrderStatus::Assigned);
        check("Dispatch does not consume simulated battery",
              scenario.drones[0].batteryWh == 200.0 && scenario.drones[1].batteryWh == 200.0);
        const auto repeat = scenario.dispatch();
        check("Repeated dispatch skips assigned orders and reserved drones",
              repeat.size() == 1 && repeat[0].orderId == 102 && !repeat[0].mission);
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
        scenario.graph.setBlocked({3, 0, 0});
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
        } catch (const std::invalid_argument&) {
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
        scenario.orders.push_back({102, 1, 2, 2.0});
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
        scenario.graph = Graph3D{10, 10, 1};
        scenario.drones.resize(1);
        scenario.drones[0].position = scenario.drones[0].basePosition = {0, 0, 0};
        scenario.drones[0].batteryWh = 150.0;
        scenario.restaurants[0].location = {6, 0, 0};
        scenario.customers[0].location = {6, 8, 0};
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
              near(mission->totalDistanceMeters, 10.0 * seconds) &&
              near(mission->totalTimeSeconds, seconds) &&
              near(mission->totalEnergyWh, energy) &&
              near(mission->remainingBatteryWh, 150.0 - energy));
    }
    std::cout << passed << '/' << total << " checks passed\n";
    return passed == total ? 0 : 1;
}
