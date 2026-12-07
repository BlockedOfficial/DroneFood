#include "DroneDispatcher.h"

#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <tuple>
#include <unordered_map>
#include <utility>

namespace {

template <typename Entity>

std::unordered_map<int, std::size_t> indexById(const std::vector<Entity>& entities){

    std::unordered_map<int, std::size_t> index;
    index.reserve(entities.size());

    for (std::size_t i = 0; i < entities.size(); ++i) {

        const int id = entities[i].id;

        if (id < 0 || !index.emplace(id, i).second) {
            throw std::invalid_argument("Entity IDs must be non-negative and unique");
        }

    }
    return index;

}

double DeliveryMission::* costField(OptimizationCriterion criterion)
{
    switch (criterion) {
    case OptimizationCriterion::Distance:
        return &DeliveryMission::totalDistanceMeters;
    case OptimizationCriterion::Time:
        return &DeliveryMission::totalTimeSeconds;
    case OptimizationCriterion::Energy:
        return &DeliveryMission::totalEnergyWh;
    }
    throw std::invalid_argument("Unknown optimization criterion");
}

std::optional<DeliveryMission> evaluateCandidate(
    const Graph3D& graph,
    const Environment& environment,
    const Drone& drone,
    const Customer& customer,
    const Restaurant& restaurant,
    const Order& order,
    OptimizationCriterion criterion)
{
    const auto& parameters = drone.parameters;
    if (!std::isfinite(parameters.airspeed) ||
        !std::isfinite(parameters.cruisePower) ||
        !std::isfinite(parameters.climbExtraPower)) {
        return std::nullopt;
    }

    try {
        DeliveryMission mission = MissionPlanner::plan(graph, environment, drone, customer, restaurant, order, criterion);

        if (mission.feasible &&
            std::isfinite(mission.totalDistanceMeters) &&
            std::isfinite(mission.totalTimeSeconds) &&
            std::isfinite(mission.totalEnergyWh)) {

            return mission;

        }
    } catch (const std::invalid_argument&) {
        // FlightModel rejects invalid aircraft parameters.
    }
    return std::nullopt;
}

} // namespace

std::vector<DispatchDecision> DroneDispatcher::dispatch(
    const Graph3D& graph,
    const Environment& environment,
    std::vector<Drone>& drones,
    std::vector<Order>& orders,
    const std::vector<Restaurant>& restaurants,
    const std::vector<Customer>& customers,
    OptimizationCriterion criterion)
{
    // Validate shared input before planning any assignments.
    const auto cost = costField(criterion);
    const auto key = [cost](const DeliveryMission& mission) {
        return std::tuple{mission.*cost, mission.idDrone};
    };
    if (!std::isfinite(environment.cellSizeMeters) ||
        environment.cellSizeMeters <= 0.0 ||
        !std::isfinite(environment.wind.x) ||
        !std::isfinite(environment.wind.y) ||
        !std::isfinite(environment.wind.z)) {
        throw std::invalid_argument("Invalid dispatch environment");
    }

    const std::unordered_map<int, size_t> droneIndex = indexById(drones);
    const std::unordered_map<int, size_t> orderIndex = indexById(orders);
    const std::unordered_map<int, size_t> restaurantIndex = indexById(restaurants);
    const std::unordered_map<int, size_t> customerIndex = indexById(customers);


    std::vector<DispatchDecision> decisions;
    decisions.reserve(orders.size());
    std::vector<bool> reserved(drones.size(), false);

    for (const Order& order : orders) {
        if (order.status != OrderStatus::Pending) {
            continue;
        }

        const auto restaurant = restaurantIndex.find(order.restaurantId);
        const auto customer = customerIndex.find(order.customerId);

        if (restaurant == restaurantIndex.end() || customer == customerIndex.end()) {

            decisions.push_back({order.id, DispatchStatus::InvalidReferences, std::nullopt});
            continue;

        }

        std::optional<DeliveryMission> best;

        for (std::size_t i = 0; i < drones.size(); ++i) {

            const Drone& drone = drones[i];

            if (reserved[i] || !drone.isAvailable()) {
                continue;
            }

            auto candidate = evaluateCandidate(graph, environment, drone, customers[customer->second], restaurants[restaurant->second], order, criterion);

            if (!candidate) {
                continue;
            }

            if (!best || key(*candidate) < key(*best)) {
                best = std::move(candidate);
            }
        }

        if (best) {

            reserved[droneIndex.at(best->idDrone)] = true;
            decisions.push_back({order.id, DispatchStatus::Assigned, std::move(best)});

        } else {

            decisions.push_back({order.id, DispatchStatus::NoFeasibleDrone, std::nullopt});

        }
    }

    // Коммитить только после того, как вся партия будет запланирована.
    for (const auto& decision : decisions) {

        if (decision.mission) {

            drones[droneIndex.at(decision.mission->idDrone)].status = DroneStatus::Reserved;
            orders[orderIndex.at(decision.orderId)].status = OrderStatus::Assigned;

        }

    }

    return decisions;

}
