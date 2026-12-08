#ifndef TESTS_H
#define TESTS_H

#include <cmath>
#include <iostream>

#include "../../core/Graph3D.h"
#include "../../core/Astar.h"
#include "../../core/DroneParameters.h"
#include "../../core/Environment.h"
#include "../../core/FlightModel.h"
#include "../../core/RouteEvaluator.h"
#include "../../core/OptimizationCriterion.h"
#include "../../core/RoutingCost.h"
#include "../../core/WeightedDijkstra.h"
#include "../../core/WeightedAstar.h"
#include "../../domain/Drone.h"
#include "../../domain/Restaurant.h"
#include "../../domain/Order.h"
#include "../../domain/DeliveryMission.h"
#include "../../domain/MissionPlanner.h"
#include "../../storage/PersistentDispatcher.h"
#include "../../storage/MissionLifecycle.h"

#include <QCoreApplication>
#include <QSqlError>
#include <QSqlQuery>
#include <QTemporaryDir>
#include <QDebug>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <utility>


namespace Test{

	using Criterion = OptimizationCriterion;

	struct Scenario {

        Graph3D graph{5, 1, 1};
        Environment environment{{0.0, 0.0, 0.0}, 10.0};
        std::vector<Drone> drones{1};
        std::vector<Order> orders{{101, 1, 2, 0.5}};
        std::vector<Restaurant> restaurants{{1, "Restaurant", {2, 0, 0}}};
        std::vector<Customer> customers{{2, "Customer", {4, 0, 0}}};

		Scenario()
		{
            drones.front().id = 10;
            drones.front().position = drones.front().basePosition = {2, 0, 0};
		}

        std::vector<DispatchDecision> dispatch(SqliteDispatchRepository& repository)
        {
            return PersistentDispatcher::dispatch(
                repository, graph, environment, drones, orders, restaurants, customers,
                OptimizationCriterion::Energy);
        }

        StoredAssignment event(SqliteDispatchRepository& repository, MissionEvent event)
        {
            return MissionLifecycle::advance(repository, orders.front(), drones.front(), event);
        }

	};

    template <typename Error, typename Work>
    bool rejects(const Work& work){

        try {
            work();
        } catch (const Error&) {
            return true;
        }
        return false;
    }




} // end namespace Test



class Tests {

public:


	void runFlightTests();
	void runRoutingTests();

	void groupA_check_fysics_model(const double payload, const Vector3D& wind, const Point3D& from, const Point3D& to);
	void groupB_check_mission_planner(	const double payload,
										const double batteryWh,
										const Vector3D& wind,
										const Point3D& from, 
										const Point3D& to,
										const Point3D& locationRest
										);
	void groupC_check_mission_planner(	const double payload,
										const double batteryWh,
										const Vector3D& wind,
										const Point3D& from,
										const Point3D& to,
										const Point3D& locationRest
										);

	int testingDispecherDrone();

    int testingDataBase();

    int testingMissionLifecycle();


private:

	bool almostEqual(double actual, double expected, double epsilon = 1e-9) {
		return std::abs(actual - expected) < epsilon;
	}

	void printMission(const char* label, const DeliveryMission& mission)
	{
		std::cout << std::fixed << std::setprecision(9)
			<< label << ": drone=" << mission.idDrone << " distance="
			<< mission.totalDistanceMeters << " m time=" << mission.totalTimeSeconds
			<< " s energy=" << mission.totalEnergyWh << " Wh remaining="
			<< mission.remainingBatteryWh << " Wh\n";
	}
	void printTest(const char* name, bool passed) {

		std::cout << name << (passed ? "PASSED" : "FAILED") << std::endl;

	}
	bool metrics(const DeliveryMission& mission, double distance, double time, double energy)
	{
		return	mission.legs.size() == 3 && 
				almostEqual(mission.totalDistanceMeters, distance) &&
				almostEqual(mission.totalTimeSeconds, time) && 
				almostEqual(mission.totalEnergyWh, energy) &&
				almostEqual(mission.remainingBatteryWh, 200.0 - energy);
	}

};

class TestDatabase {

public:

    TestDatabase(const QString& path, const QString& name)
        : m_name(name)
    {
        auto database = QSqlDatabase::addDatabase(QStringLiteral("QSQLITE"), m_name);
        database.setDatabaseName(path);
        if (!database.open()) {
            const auto error = database.lastError().text().toStdString();
            database = QSqlDatabase();
            QSqlDatabase::removeDatabase(m_name);
            throw std::runtime_error(error);
        }
    }

    ~TestDatabase()
    {
        QSqlDatabase::removeDatabase(m_name);
    }

    static void execute(const QSqlDatabase& database, const QString& sql){
        QSqlQuery query(database);
        if (!query.exec(sql)) {
            throw std::runtime_error(query.lastError().text().toStdString());
        }
    }

    static QSqlDatabase openDatabase(const QString& path, const QString& name)
    {
        auto database = QSqlDatabase::addDatabase(QStringLiteral("QSQLITE"), name);
        database.setDatabaseName(path);
        if (!database.open()) {
            throw std::runtime_error(database.lastError().text().toStdString());
        }
        return database;
    }

    QSqlDatabase connection() const
    {
        return QSqlDatabase::database(m_name);
    }

private:
    QString m_name;
};

bool near(double actual, double expected);

bool rejectsBatch(SqliteDispatchRepository& repository, const DispatchDecision& decision);

#endif // !TESTS_H
