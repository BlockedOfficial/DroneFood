#ifndef MISSIONLIFECYCLE_H
#define MISSIONLIFECYCLE_H

#include "SqliteDispatchRepository.h"

class MissionLifecycle {

public:

    static StoredAssignment advance(SqliteDispatchRepository& repository, Order& order, Drone& drone, MissionEvent event);

    static void restore(const std::vector<StoredAssignment>& assignments, std::vector<Drone>& drones, std::vector<Order>& orders);
};

#endif
