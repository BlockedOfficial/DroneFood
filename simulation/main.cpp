#include "DeliverySimulator.h"

#include <QCoreApplication>
#include <QSqlError>

#include <iomanip>
#include <iostream>

namespace {

const char* eventName(MissionEvent event)
{
    switch (event) {
    case MissionEvent::Start: return "start";
    case MissionEvent::ArriveAtRestaurant: return "arrive at restaurant";
    case MissionEvent::PickUpOrder: return "pick up";
    case MissionEvent::DeliverOrder: return "deliver";
    case MissionEvent::ArriveAtBase: return "return to base";
    }
    return "unknown";
}

} // namespace

int main(int argc, char** argv)
{
    QCoreApplication app(argc, argv);
    auto database = QSqlDatabase::addDatabase(QStringLiteral("QSQLITE"));
    database.setDatabaseName(QStringLiteral(":memory:"));
    if (!database.open()) {
        std::cerr << database.lastError().text().toStdString() << '\n';
        return 1;
    }

    try {
        SqliteDispatchRepository repository(database);
        const Graph3D graph{5, 1, 1};
        const Environment environment{{0.0, 0.0, 0.0}, 10.0};
        const bool singleDrone = app.arguments().contains(QStringLiteral("--single"));
        std::vector<Drone> drones(singleDrone ? 1 : 2);
        drones[0].id = 10;
        if (!singleDrone) {
            drones[1].id = 20;
            drones[1].position = drones[1].basePosition = {4, 0, 0};
        }
        std::vector<Order> orders{{101, 1, 2, 0.5}, {102, 1, 2, 0.5}};
        const std::vector<Restaurant> restaurants{{1, "Restaurant", {0, 0, 0}}};
        const std::vector<Customer> customers{{2, "Customer", {2, 0, 0}}};
        const auto result = DeliverySimulator::run(repository, graph, environment, drones,
            orders, restaurants, customers, OptimizationCriterion::Energy);

        std::cout << std::fixed << std::setprecision(3);
        for (const auto& event : result.events) {
            std::cout << "t=" << event.timeSeconds << " s | order " << event.orderId
                      << " | drone " << event.droneId << " | " << eventName(event.event) << '\n';
        }
        std::cout << "Simulation ended at " << result.endTimeSeconds << " s\n";
        for (const auto& drone : drones) {
            std::cout << "Drone " << drone.id << " battery: " << drone.batteryWh << " Wh\n";
        }
        std::cout << "Unassigned orders: " << result.unassigned.size() << '\n';
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
