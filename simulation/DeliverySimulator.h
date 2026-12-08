#ifndef DELIVERYSIMULATOR_H
#define DELIVERYSIMULATOR_H

#include "../storage/SqliteDispatchRepository.h"

struct SimulationEvent {
    double timeSeconds;
    int orderId;
    int droneId;
    MissionEvent event;
    MissionPhase phase;
};

struct SimulationResult {
    std::vector<SimulationEvent> events;
    std::vector<DeliveryMission> missions;
    std::vector<DispatchDecision> unassigned;
    double endTimeSeconds = 0.0;
};

class DeliverySimulator {
public:
    static SimulationResult run(
        SqliteDispatchRepository& repository,
        const Graph3D& graph,
        const Environment& environment,
        std::vector<Drone>& drones,
        std::vector<Order>& orders,
        const std::vector<Restaurant>& restaurants,
        const std::vector<Customer>& customers,
        OptimizationCriterion criterion);
};

#endif
