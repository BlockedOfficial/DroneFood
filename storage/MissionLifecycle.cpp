#include "MissionLifecycle.h"


#include <algorithm>
#include <stdexcept>
#include <unordered_map>

namespace {

struct MissionStatuses {
    OrderStatus order;
    DroneStatus drone;
};

MissionStatuses statusesFor(MissionPhase phase)
{
    switch (phase) {

    case MissionPhase::Reserved:
        return {OrderStatus::Assigned, DroneStatus::Reserved};

    case MissionPhase::ToRestaurant:
        return {OrderStatus::Assigned, DroneStatus::FlyingToRestaurant};

    case MissionPhase::AtRestaurant:
        return {OrderStatus::PickingUp, DroneStatus::WaitingForPickup};

    case MissionPhase::ToCustomer:
        return {OrderStatus::InTransit, DroneStatus::FlyingToCustomer};

    case MissionPhase::ToBase:
        return {OrderStatus::Delivered, DroneStatus::ReturningToBase};

    case MissionPhase::Completed:
        return {OrderStatus::Delivered, DroneStatus::Idle};

    }
    throw std::logic_error("Unknown mission phase");
}

} // namespace

// Передает событие (EVENT)
StoredAssignment MissionLifecycle::advance(SqliteDispatchRepository& repository, Order& order, Drone& drone, MissionEvent event)
{
    const StoredAssignment assignment = repository.advanceMission(order.id, drone.id, event);
    const MissionStatuses statuses = statusesFor(assignment.phase);

    // Текущие статусы заказа и дрона
    order.status = statuses.order;
    drone.status = statuses.drone;


    // По завершении миссии текущая позиция дрона его база
    if (assignment.phase == MissionPhase::Completed) {
        drone.position = drone.basePosition;
        drone.batteryWh = std::min(drone.batteryWh, assignment.remainingBatteryWh);
    }
    return assignment;
}

// Восстановление состояния из сохраненных данных
void MissionLifecycle::restore(const std::vector<StoredAssignment>& assignments, std::vector<Drone>& drones, std::vector<Order>& orders){

    std::unordered_map<int, MissionPhase> orderPhases;
    std::unordered_map<int, MissionPhase> activeDronePhases;
    std::unordered_map<int, double> completedBattery;

    for (const auto& assignment : assignments) {

        // Создаем элемент заказа с текущей фазой
        orderPhases.emplace(assignment.orderId, assignment.phase);

        // Если заказ выполнен создаем остаток батареи, если нет создаем активную фазу дрона
        if (assignment.phase == MissionPhase::Completed) {
            const auto entry = completedBattery.emplace(assignment.droneId, assignment.remainingBatteryWh);
            entry.first->second = std::min(entry.first->second, assignment.remainingBatteryWh);
        } else {
            activeDronePhases.emplace(assignment.droneId, assignment.phase);
        }
    }

    for (auto& order : orders) {

        // получаем фазу
        const auto phase = orderPhases.find(order.id);

        // Если текущая фаза не равен итератеру в конце и (либа фаза миссии = заразервировано,  либо статутус заказа - создан)
        // Обновляем стутс заказа
        if (phase != orderPhases.end() &&
            (phase->second != MissionPhase::Reserved || order.status == OrderStatus::Pending)) {
            order.status = statusesFor(phase->second).order;
        }
    }

    for (auto& drone : drones) {

        // Получаем фазу и заряд батареии
        const auto phase = activeDronePhases.find(drone.id);
        const auto battery = completedBattery.find(drone.id);

        // Меняем заряд
        if (battery != completedBattery.end()) {
            drone.batteryWh = std::min(drone.batteryWh, battery->second);
            if (phase == activeDronePhases.end() && drone.status == DroneStatus::Idle) {
                drone.position = drone.basePosition;
            }
        }

        // Меняем фазу
        if (phase != activeDronePhases.end() &&
            (phase->second != MissionPhase::Reserved || drone.status == DroneStatus::Idle)) {
            drone.status = statusesFor(phase->second).drone;
        }
    }
}
