#ifndef SQLITEDISPATCHREPOSITORY_H
#define SQLITEDISPATCHREPOSITORY_H

#include "../domain/DroneDispatcher.h"
#include "../domain/MissionPhase.h"

#include <QSqlDatabase>

struct StoredAssignment {
    int orderId;
    int droneId;
    double distanceMeters;
    double timeSeconds;
    double energyWh;
    double remainingBatteryWh;
    MissionPhase phase = MissionPhase::Reserved;
};

class SqliteDispatchRepository {
public:
    explicit SqliteDispatchRepository(const QSqlDatabase& database);

    std::vector<StoredAssignment> loadAssignments() const;
    void saveAssignments(const std::vector<DispatchDecision>& decisions);
    StoredAssignment advanceMission(int orderId, int droneId, MissionEvent event);

private:
    QSqlDatabase m_database;
};

#endif
