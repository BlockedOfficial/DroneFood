#include "SqliteDispatchRepository.h"

#include <QSqlError>
#include <QSqlQuery>
#include <QVariant>

#include <cmath>
#include <exception>
#include <stdexcept>
#include <string>

namespace {

// Объявления помощников:
//      1. sqlFailure - чтение ошибки(error) на конкртеной операции (operation)
std::runtime_error sqlFailure(const char* operation, const QSqlError& error)
{
    return std::runtime_error(std::string(operation) + ": " + error.text().toStdString());
}

//      2. validMetric - проверка на отрицательность числа и на NaN, INF, -INF
bool validMetric(double value)
{
    return std::isfinite(value) && value >= 0.0;
}

//3. saveAssignment - помощник записи одного назначения (позволяет настроить уже подготовленный запросиб
//          чтение решения без копировния)
void saveAssignment(QSqlQuery& insert, const DispatchDecision& decision)
{
    const std::optional<DeliveryMission>& mission = decision.mission;

    if (    !mission || !mission->feasible ||
            decision.orderId < 0 ||
            mission->idOrder != decision.orderId ||
            mission->idDrone < 0 ||
            !validMetric(mission->totalDistanceMeters) ||
            !validMetric(mission->totalTimeSeconds) ||
            !validMetric(mission->totalEnergyWh) ||
            !validMetric(mission->remainingBatteryWh)) {

        throw std::invalid_argument("Invalid assigned mission");

    }

    insert.bindValue(0, mission->idOrder);
    insert.bindValue(1, mission->idDrone);
    insert.bindValue(2, mission->totalDistanceMeters);
    insert.bindValue(3, mission->totalTimeSeconds);
    insert.bindValue(4, mission->totalEnergyWh);
    insert.bindValue(5, mission->remainingBatteryWh);
    if (!insert.exec()) {
        throw sqlFailure("Cannot save assignment", insert.lastError());
    }
}

} // namespace

SqliteDispatchRepository::SqliteDispatchRepository(const QSqlDatabase& database)
    : m_database(database)
{
    if (!m_database.isOpen() || m_database.driverName() != QStringLiteral("QSQLITE")) {
        throw std::invalid_argument("An open QSQLITE connection is required");
    }

    QSqlQuery query(m_database);
    if (!query.exec(QStringLiteral(R"sql(
        CREATE TABLE IF NOT EXISTS dispatch_assignments (
            order_id INTEGER PRIMARY KEY CHECK (order_id >= 0),
            drone_id INTEGER NOT NULL UNIQUE CHECK (drone_id >= 0),
            distance_m REAL NOT NULL CHECK (distance_m >= 0),
            duration_s REAL NOT NULL CHECK (duration_s >= 0),
            energy_wh REAL NOT NULL CHECK (energy_wh >= 0),
            remaining_wh REAL NOT NULL CHECK (remaining_wh >= 0)
        )
    )sql"))) {
        throw sqlFailure("Cannot initialize dispatch database", query.lastError());         // прерывание создания репозитория плюс ошибка
    }
}

std::vector<StoredAssignment> SqliteDispatchRepository::loadAssignments() const{

    QSqlQuery query(m_database);
    query.setForwardOnly(true);
    if (!query.exec(QStringLiteral(R"sql(
        SELECT order_id, drone_id, distance_m, duration_s, energy_wh, remaining_wh
        FROM dispatch_assignments
        ORDER BY order_id
    )sql"))) {
        throw sqlFailure("Cannot load assignments", query.lastError());
    }

    std::vector<StoredAssignment> result;
    while (query.next()) {
        result.push_back({
            query.value(0).toInt(), query.value(1).toInt(), query.value(2).toDouble(),
            query.value(3).toDouble(), query.value(4).toDouble(), query.value(5).toDouble()
        });
    }
    if (query.lastError().isValid()) {
        throw sqlFailure("Cannot read assignments", query.lastError());
    }
    return result;
}

void SqliteDispatchRepository::saveAssignments(const std::vector<DispatchDecision>& decisions)
{
    if (!m_database.transaction()) {
        throw sqlFailure("Cannot start dispatch transaction", m_database.lastError());
    }

    try {
        {
            QSqlQuery insert(m_database);
            if (!insert.prepare(QStringLiteral(R"sql(
                INSERT INTO dispatch_assignments
                    (order_id, drone_id, distance_m, duration_s, energy_wh, remaining_wh)
                VALUES (?, ?, ?, ?, ?, ?)
            )sql"))) {
                throw sqlFailure("Cannot prepare assignment insert", insert.lastError());
            }

            for (const DispatchDecision& decision : decisions) {
                if (decision.status == DispatchStatus::Assigned) {
                    saveAssignment(insert, decision);
                }
            }
        }

        if (!m_database.commit()) {
            throw sqlFailure("Cannot commit assignments", m_database.lastError());
        }
    } catch (...) {
        if (!m_database.rollback()) {
            const auto rollbackError = m_database.lastError();
            m_database.close();
            std::throw_with_nested(sqlFailure("Cannot roll back assignments", rollbackError));
        }
        throw;
    }
}
