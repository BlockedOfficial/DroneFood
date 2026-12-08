#include "DeliverySimulator.h"

#include "../storage/MissionLifecycle.h"
#include "../storage/PersistentDispatcher.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <queue>
#include <stdexcept>
#include <tuple>
#include <unordered_map>
#include <utility>

namespace {

struct ScheduledEvent {
    double timeSeconds;
    std::size_t sequence;
    std::size_t missionIndex;
    MissionEvent event;

    bool operator>(const ScheduledEvent& other) const
    {
        return std::tie(timeSeconds, sequence) > std::tie(other.timeSeconds, other.sequence);
    }
};

template <typename Entity>
std::unordered_map<int, std::size_t> indexById(const std::vector<Entity>& entities)
{
    std::unordered_map<int, std::size_t> indices;
    indices.reserve(entities.size());
    for (std::size_t i = 0; i < entities.size(); ++i) {
        indices.emplace(entities[i].id, i);
    }
    return indices;
}

} // namespace

SimulationResult DeliverySimulator::run(
    SqliteDispatchRepository& repository,
    const Graph3D& graph,
    const Environment& environment,
    std::vector<Drone>& drones,
    std::vector<Order>& orders,
    const std::vector<Restaurant>& restaurants,
    const std::vector<Customer>& customers,
    OptimizationCriterion criterion)
{
    const auto stored = repository.loadAssignments();
    if (std::any_of(stored.begin(), stored.end(), [](const StoredAssignment& assignment) {
            return assignment.phase != MissionPhase::Completed;
        })) {
        throw std::logic_error("An existing active mission cannot be scheduled without its flight legs");
    }

    SimulationResult result;
    std::priority_queue<ScheduledEvent, std::vector<ScheduledEvent>, std::greater<ScheduledEvent>> queue;
    std::size_t sequence = 0;
    // The persistent dispatcher validates IDs before assigning the first mission.
    const auto orderIndices = indexById(orders);
    const auto droneIndices = indexById(drones);

    const auto applyEvent = [&](const DeliveryMission& mission, MissionEvent event, double time) {
        auto& order = orders[orderIndices.at(mission.idOrder)];
        auto& drone = drones[droneIndices.at(mission.idDrone)];
        const auto assignment = MissionLifecycle::advance(repository, order, drone, event);
        if (event == MissionEvent::ArriveAtRestaurant) {
            drone.position = mission.legs[0].to;
        }
        if (event == MissionEvent::DeliverOrder) {
            drone.position = mission.legs[1].to;
        }
        result.events.push_back({time, order.id, drone.id, event, assignment.phase});
    };

    const auto dispatch = [&](double time) {
        auto decisions = PersistentDispatcher::dispatch(
            repository, graph, environment, drones, orders, restaurants, customers, criterion);
        result.unassigned.clear();
        for (auto& decision : decisions) {
            if (!decision.mission) {
                result.unassigned.push_back(std::move(decision));
                continue;
            }

            const auto missionIndex = result.missions.size();
            result.missions.push_back(std::move(*decision.mission));
            const auto& mission = result.missions.back();
            const double restaurantTime = time + mission.legs.at(0).metrics.timeSeconds;
            const double customerTime = restaurantTime + mission.legs.at(1).metrics.timeSeconds;
            const double baseTime = customerTime + mission.legs.at(2).metrics.timeSeconds;
            if (!std::isfinite(baseTime)) {
                throw std::overflow_error("Simulation clock overflow");
            }

            applyEvent(mission, MissionEvent::Start, time);
            queue.push({restaurantTime, sequence++, missionIndex, MissionEvent::ArriveAtRestaurant});
            queue.push({restaurantTime, sequence++, missionIndex, MissionEvent::PickUpOrder});
            queue.push({customerTime, sequence++, missionIndex, MissionEvent::DeliverOrder});
            queue.push({baseTime, sequence++, missionIndex, MissionEvent::ArriveAtBase});
        }
    };

    dispatch(0.0);
    while (!queue.empty()) {
        const double time = queue.top().timeSeconds;
        bool droneReturned = false;
        do {
            const auto next = queue.top();
            queue.pop();
            applyEvent(result.missions[next.missionIndex], next.event, time);
            droneReturned |= next.event == MissionEvent::ArriveAtBase;
        } while (!queue.empty() && queue.top().timeSeconds == time);

        result.endTimeSeconds = time;
        if (droneReturned) {
            dispatch(time);
        }
    }
    return result;
}
