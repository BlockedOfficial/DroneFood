#ifndef SQLITEDISPATCHREPOSITORY_H
#define SQLITEDISPATCHREPOSITORY_H

#include "../domain/DroneDispatcher.h"

#include <QSqlDatabase>

struct StoredAssignment {

    int orderId;                            // номер заказа
    int droneId;                            // номер дрона (кому назначен)
    double distanceMeters;                  // длина в метрах полной миссии
    double timeSeconds;                     // время выполнения миссии в секундах
    double energyWh;                        // прогноз расхода энергии на все этапы
    double remainingBatteryWh;              // прогноз остатка энергии

};


//Чтение и запись назначения в базу данных
class SqliteDispatchRepository {

public:

    explicit SqliteDispatchRepository(const QSqlDatabase& database);

    // объявление чтения всех сохраненных назначений
    // Результат будет вектором записей
    std::vector<StoredAssignment> loadAssignments() const;

    // метод записи пакета с решением
    void saveAssignments(const std::vector<DispatchDecision>& decisions);

private:
    QSqlDatabase m_database;
};

#endif
