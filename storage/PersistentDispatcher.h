#ifndef PERSISTENTDISPATCHER_H
#define PERSISTENTDISPATCHER_H

#include "SqliteDispatchRepository.h"

class PersistentDispatcher {

public:

    static std::vector<DispatchDecision> dispatch(

        SqliteDispatchRepository& repository,               // готовый репозитирий
        const Graph3D& graph,                               // граф
        const Environment& environment,                     // окружениние, погода и тд
        std::vector<Drone>& drones,                         // используемые дроны
        std::vector<Order>& orders,                         // текущие заказы
        const std::vector<Restaurant>& restaurants,         // текущие рестораны
        const std::vector<Customer>& customers,             // текущие клиенты
        OptimizationCriterion criterion);                   // критерий оптимизации (Distance, time or energy)

};

#endif
