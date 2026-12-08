#include "PersistentDispatcher.h"
#include "MissionLifecycle.h"

#include <algorithm>
#include <cstddef>

std::vector<DispatchDecision> PersistentDispatcher::dispatch(

                 SqliteDispatchRepository& repository,
                 const Graph3D& graph,
                 const Environment& environment,
                 std::vector<Drone>& drones,
                 std::vector<Order>& orders,
                 const std::vector<Restaurant>& restaurants,
                 const std::vector<Customer>& customers,
                 OptimizationCriterion criterion){


    auto stagedDrones = drones;
    auto stagedOrders = orders;
    MissionLifecycle::restore(repository.loadAssignments(), stagedDrones, stagedOrders);

    std::vector<DispatchDecision> decisions = DroneDispatcher::dispatch(
        graph, environment, stagedDrones, stagedOrders, restaurants, customers, criterion);

    const bool hasAssignments = std::any_of(decisions.begin(), decisions.end(),
        [](const DispatchDecision& decision) {
            return decision.status == DispatchStatus::Assigned;
        });
    if (hasAssignments) {
        repository.saveAssignments(decisions);
    }

    // Публикация смоделированых состояний без перераспределения.
    for (std::size_t i = 0; i < drones.size(); ++i) {
        drones[i].status = stagedDrones[i].status;
        drones[i].position = stagedDrones[i].position;
        drones[i].batteryWh = stagedDrones[i].batteryWh;
    }
    for (std::size_t i = 0; i < orders.size(); ++i) {
        orders[i].status = stagedOrders[i].status;
    }
    return decisions;
}
