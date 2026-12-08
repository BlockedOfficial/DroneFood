#include "mainwindow.h"
#include "simulation/DeliverySimulator.h"

#include <QApplication>

#include "tests/Experiments/Experiments.h"
#include "tests/Tests/tests.h"

#include <chrono>
#include <cmath>
#include <iostream>


namespace {

const char* eventName(MissionEvent event)
{
    switch (event) {
    case MissionEvent::Start:
        return "start";

    case MissionEvent::ArriveAtRestaurant:
        return "arrive at restaurant";

    case MissionEvent::PickUpOrder:
        return "pick up";

    case MissionEvent::DeliverOrder:
        return "deliver";

    case MissionEvent::ArriveAtBase:
        return "return to base";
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
        const Graph3D graph{250, 250, 50};
        const Environment environment{{0.0, 0.0, 0.0}, 10.0};
        const bool singleDrone = app.arguments().contains(QStringLiteral("--single"));
        std::vector<Drone> drones(singleDrone ? 1 : 2);
        drones[0].id = 10;
        drones[0].position = drones[0].basePosition = {10,14,1};
        if (!singleDrone) {
            drones[1].id = 20;
            drones[1].position = drones[1].basePosition = {14, 45, 1};
        }
        std::vector<Order> orders{{101, 1, 2, 2},
                                  {102, 1, 2, 1.45},
                                  {103, 1, 2, 2.5},
                                  {104, 1, 2, 1.5}};
        const std::vector<Restaurant> restaurants{{1, "Restaurant", {25, 12, 1}}};
        const std::vector<Customer> customers{{2, "Customer", {145, 86, 3}}};
        const auto result = DeliverySimulator::run(repository, graph, environment, drones,
            orders, restaurants, customers, OptimizationCriterion::Energy);

        qDebug() << "Drone 1 position: " << drones[0].position.x << drones[0].position.y << drones[0].position.z;
        qDebug() << "Drone 2 position: " << drones[1].position.x << drones[1].position.y << drones[1].position.z;

        for (const auto& event : result.events) {
            qDebug() << "t=" << event.timeSeconds << " s | order " << event.orderId << " | drone " << event.droneId << " | " << eventName(event.event) << '\n';
        }
        qDebug() << "Simulation ended at " << result.endTimeSeconds << " s\n";
        for (const auto& drone : drones) {
            qDebug() << "Drone " << drone.id << " battery: " << drone.batteryWh << " Wh\n";
        }
        qDebug() << "Unassigned orders: " << result.unassigned.size() << '\n';
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
