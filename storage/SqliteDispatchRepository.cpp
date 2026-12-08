#include "SqliteDispatchRepository.h"

#include <QSqlError>
#include <QSqlQuery>
#include <QVariant>

#include <cmath>
#include <exception>
#include <stdexcept>
#include <string>

namespace {

std::runtime_error sqlFailure(const char* operation, const QSqlError& error)
{
    return std::runtime_error(std::string(operation) + ": " + error.text().toStdString());
}

template <typename Work>

// Обертка для выполнения произвольной операции уже внутри SQL-транзакции
// Реализован автоматический откат изменений при возникновении исключения
void inTransaction(QSqlDatabase& database, const Work& work)
{
    if (!database.transaction()) {
        throw sqlFailure("Cannot start dispatch transaction", database.lastError());
    }
    try {
        work();
        if (!database.commit()) {
            throw sqlFailure("Cannot commit dispatch transaction", database.lastError());
        }
    } catch (...) {
        if (!database.rollback()) {
            const auto rollbackError = database.lastError();
            database.close();
            std::throw_with_nested(sqlFailure("Cannot roll back dispatch transaction", rollbackError));
        }
        throw;
    }
}


// Вспомогательная обертка для SQL-запроса
// Возможна совместка работа с inTransaction()
void execute(QSqlDatabase& database, const QString& sql)
{
    QSqlQuery query(database);
    if (!query.exec(sql)) {
        throw sqlFailure("Cannot update dispatch schema", query.lastError());
    }
}


// Инициализация и миграция схемы базы данных (назанчения дронов на выполнение заказов)
//  - Создание таблицы назанчений(если нет)
//  - Определение, есть ли устаревшая версия таблицы
//  - Миграция старой таблицы на новую
//  - установление огранечений, запрещающих одному дрону одновременно выполнять несколько активных миссий
void initializeSchema(QSqlDatabase& database)
{

    // Проверяем условие 
    static_assert(static_cast<int>(MissionPhase::Reserved) == 0);
    static_assert(static_cast<int>(MissionPhase::Completed) == 5);


    inTransaction(database, [&] {

        bool legacyTable = false;
        {
            QSqlQuery columns(database);
            if (!columns.exec(QStringLiteral("PRAGMA table_info(dispatch_assignments)"))) {
                throw sqlFailure("Cannot inspect dispatch schema", columns.lastError());
            }

            bool hasColumns = false;
            bool hasPhase = false;

            //Проверка на наличие столбцов и столбца фазы
            while (columns.next()) {
                hasColumns = true;
                hasPhase |= columns.value(1).toString() == QStringLiteral("phase");
            }
            // Проверка возникла ли ошибка во время обхода результатов запросов
            if (columns.lastError().isValid()) {
                throw sqlFailure("Cannot read dispatch schema", columns.lastError());
            }
            legacyTable = hasColumns && !hasPhase;
        }

        // Если таблица старая переименовываем ее
        if (legacyTable) {
            execute(database, QStringLiteral(
                "ALTER TABLE dispatch_assignments RENAME TO dispatch_assignments_pr9"));
        }

        // Создаем новую таблицу
        execute(database, QStringLiteral(R"sql(
            CREATE TABLE IF NOT EXISTS dispatch_assignments (
                order_id INTEGER PRIMARY KEY CHECK (order_id >= 0),
                drone_id INTEGER NOT NULL CHECK (drone_id >= 0),
                distance_m REAL NOT NULL CHECK (distance_m >= 0),
                duration_s REAL NOT NULL CHECK (duration_s >= 0),
                energy_wh REAL NOT NULL CHECK (energy_wh >= 0),
                remaining_wh REAL NOT NULL CHECK (remaining_wh >= 0),
                phase INTEGER NOT NULL DEFAULT 0 CHECK (phase IN (0, 1, 2, 3, 4, 5))
            )
        )sql"));

        // Из устаревшей таблцы переносим данные в новую
        if (legacyTable) {
            execute(database, QStringLiteral(R"sql(
                INSERT INTO dispatch_assignments
                    (order_id, drone_id, distance_m, duration_s, energy_wh, remaining_wh)
                SELECT order_id, drone_id, distance_m, duration_s, energy_wh, remaining_wh
                FROM dispatch_assignments_pr9
            )sql"));
            execute(database, QStringLiteral("DROP TABLE dispatch_assignments_pr9"));
        }

        // Запрет нескольких активных миссий для одного дрона
        execute(database, QStringLiteral(R"sql(
            CREATE UNIQUE INDEX IF NOT EXISTS one_active_mission_per_drone
            ON dispatch_assignments(drone_id) WHERE phase <> 5
        )sql"));
    });
}

// Чтение таблицы (конкретного задания)
//  1. - номер заказа
//  2. - номер дрона
//  3. - дистанция
//  4. - продолжительность
//  5. - расход энергии
//  6. - остаток энергии
//  7. - текущая фаза
StoredAssignment readAssignment(const QSqlQuery& query)
{
    return {
        query.value(0).toInt(),
        query.value(1).toInt(),
        query.value(2).toDouble(),
        query.value(3).toDouble(),
        query.value(4).toDouble(),
        query.value(5).toDouble(),
        static_cast<MissionPhase>(query.value(6).toInt())
    };
}

// Проверка на валидность данных (не NaN, INF - INf и не отрицальные)
bool validMetric(double value)
{
    return std::isfinite(value) && value >= 0.0;
}

// Бинд данных в таблицу
void saveAssignment(QSqlQuery& insert, const DispatchDecision& decision)
{
    const auto& mission = decision.mission;
    if (!mission || !mission->feasible || 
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

    initializeSchema(m_database);
}

// Загрузка всех сохраненных назначений дронов из базы данных
// Сортировка по номерам заказа (в порядке пвозрастания)
std::vector<StoredAssignment> SqliteDispatchRepository::loadAssignments() const
{
    QSqlQuery query(m_database);

    query.setForwardOnly(true);

    if (!query.exec(QStringLiteral(R"sql(
        SELECT order_id, drone_id, distance_m, duration_s, energy_wh, remaining_wh, phase
        FROM dispatch_assignments
        ORDER BY order_id
    )sql"))) {

        throw sqlFailure("Cannot load assignments", query.lastError());

    }

    std::vector<StoredAssignment> result;
    while (query.next()) {
        result.push_back(readAssignment(query));
    }
    if (query.lastError().isValid()) {
        throw sqlFailure("Cannot read assignments", query.lastError());
    }
    return result;
}

// Запись заданий
void SqliteDispatchRepository::saveAssignments(const std::vector<DispatchDecision>& decisions)
{
    inTransaction(m_database, [&] {
        QSqlQuery insert(m_database);
        if (!insert.prepare(QStringLiteral(R"sql(
            INSERT INTO dispatch_assignments
                (order_id, drone_id, distance_m, duration_s, energy_wh, remaining_wh)
            VALUES (?, ?, ?, ?, ?, ?)
        )sql"))) {
            throw sqlFailure("Cannot prepare assignment insert", insert.lastError());
        }

        for (const auto& decision : decisions) {
            if (decision.status == DispatchStatus::Assigned) {
                saveAssignment(insert, decision);
            }
        }
    });
}

// Метод отвечает за продвижение миссии по событию
StoredAssignment SqliteDispatchRepository::advanceMission(int orderId, int droneId, MissionEvent event)
{
    StoredAssignment assignment{};
    inTransaction(m_database, [&] {
        {
            QSqlQuery select(m_database);

            if (!select.prepare(QStringLiteral(R"sql(
                SELECT order_id, drone_id, distance_m, duration_s, energy_wh, remaining_wh, phase
                FROM dispatch_assignments WHERE order_id = ? AND drone_id = ?
            )sql"))) {

                throw sqlFailure("Cannot prepare mission lookup", select.lastError());

            }

            select.addBindValue(orderId);
            select.addBindValue(droneId);

            if (!select.exec()) {

                throw sqlFailure("Cannot look up mission", select.lastError());

            }
            if (!select.next()) {

                if (select.lastError().isValid()) {
                    throw sqlFailure("Cannot read mission", select.lastError());
                }

                throw std::invalid_argument("No assignment for this order and drone");

            }
            assignment = readAssignment(select);
        }

        // Задаем на какую фазу будем менять
        const std::optional<MissionPhase> next = nextMissionPhase(assignment.phase, event);

        if (!next) {
            throw std::logic_error("Mission event is not valid in the current phase");              // Событие миссии не валидно с текущей фазой миссии
        }

        // Обновление фазы миссии в базе данных
        QSqlQuery update(m_database);
        if (!update.prepare(QStringLiteral(R"sql(
            UPDATE dispatch_assignments SET phase = ?
            WHERE order_id = ? AND drone_id = ? AND phase = ?
        )sql"))) {
            throw sqlFailure("Cannot prepare mission transition", update.lastError());
        }
        update.addBindValue(static_cast<int>(*next));
        update.addBindValue(orderId);
        update.addBindValue(droneId);
        update.addBindValue(static_cast<int>(assignment.phase));

        if (!update.exec()) {
            throw sqlFailure("Cannot advance mission", update.lastError());                         // Ошибка обновления миссии(продвижения миссии нет)
        }
        if (update.numRowsAffected() != 1) {
            throw std::runtime_error("Mission phase changed before the update");                    // Изменение фазы миссии после обновления
        }

        // Меняем фазу
        assignment.phase = *next;
    });
    return assignment;
}
