#ifndef DRONEDISPATCHER_H
#define DRONEDISPATCHER_H

#include "MissionPlanner.h"

#include <optional>
#include <vector>

enum class DispatchStatus {

    Assigned,                       //успешное назначение
    InvalidReferences,              //неизвестный клиент
    NoFeasibleDrone                 //подходящий дрон отсутсвует

};

struct DispatchDecision {

    int orderId;
    DispatchStatus status;
    std::optional<DeliveryMission> mission;

};

class DroneDispatcher {

public:

    static std::vector<DispatchDecision> dispatch(

        const Graph3D& graph,
        const Environment& environment,
        std::vector<Drone>& drones,
        std::vector<Order>& orders,
        const std::vector<Restaurant>& restaurants,
        const std::vector<Customer>& customers,
        OptimizationCriterion criterion);

};

#endif
