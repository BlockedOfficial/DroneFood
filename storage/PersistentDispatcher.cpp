#include "PersistentDispatcher.h"

#include <algorithm>
#include <cstddef>
#include <unordered_set>

std::vector<DispatchDecision> PersistentDispatcher::dispatch(

                                          SqliteDispatchRepository& repository,
                                          const Graph3D& graph,
                                          const Environment& environment,
                                          std::vector<Drone>& drones,
                                          std::vector<Order>& orders,
                                          const std::vector<Restaurant>& restaurants,
                                          const std::vector<Customer>& customers,
                                          OptimizationCriterion criterion){

    std::vector<Drone> stagedDrones = drones;
    std::vector<Order> stagedOrders = orders;

    std::unordered_set<int> assignedOrders;
    std::unordered_set<int> reservedDrones;

    for (const StoredAssignment& assignment : repository.loadAssignments()) {

        assignedOrders.insert(assignment.orderId);
        reservedDrones.insert(assignment.droneId);

    }

    for (Order& order : stagedOrders) {

        if (order.status == OrderStatus::Pending && assignedOrders.count(order.id) != 0) {

            order.status = OrderStatus::Assigned;

        }

    }

    for (Drone& drone : stagedDrones) {

        if (drone.status == DroneStatus::Idle && reservedDrones.count(drone.id) != 0) {

            drone.status = DroneStatus::Reserved;

        }

    }

    std::vector<DispatchDecision> decisions = DroneDispatcher::dispatch(
        graph, environment, stagedDrones, stagedOrders, restaurants, customers, criterion);

    const bool hasAssignments = std::any_of(decisions.begin(), decisions.end(),

        [](const DispatchDecision& decision) {        
            return decision.status == DispatchStatus::Assigned;
        });

    if (hasAssignments) {
        repository.saveAssignments(decisions);
    }

    // Каждый статус меняется. Их публикация без перераспределения векторов вызывающей стороны.
    for (std::size_t i = 0; i < drones.size(); ++i) {
        drones[i].status = stagedDrones[i].status;
    }
    for (std::size_t i = 0; i < orders.size(); ++i) {
        orders[i].status = stagedOrders[i].status;
    }
    return decisions;
}
