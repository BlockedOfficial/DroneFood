#include "MissionPlanner.h"

#include "../core/WeightedAstar.h"
#include "../core/RouteEvaluator.h"
#include "../core/FlightModel.h"

#include <array>
#include <cmath>

DeliveryMission MissionPlanner::plan(

	const Graph3D& graph,
	const Environment& environment,
	const Drone& drone,
	const Customer& customer,
	const Restaurant& restaurant,
	const Order& order,
	OptimizationCriterion criterion

) {

	DeliveryMission mission;

	mission.idDrone = drone.id;
	mission.idOrder = order.id;
	mission.remainingBatteryWh = drone.batteryWh;

	if(!std::isfinite(drone.batteryWh) || !std::isfinite(drone.parameters.batteryReserve) ||
		!std::isfinite(drone.parameters.batteryCapacityWh) ||
			drone.parameters.batteryCapacityWh <= 0.0 ||
			drone.parameters.batteryReserve < 0.0 ||
			drone.parameters.batteryReserve >= 1.0 ||
			drone.batteryWh < 0 ||
			drone.batteryWh > drone.parameters.batteryCapacityWh
		) {

		mission.failureReason = "Invalid battery parameters";
		return mission;

	}

	if (!drone.isAvailable()) {

		mission.failureReason = "Drone is unavailable";
		return mission;

	}

	if (order.status != OrderStatus::Pending) {

		mission.failureReason = "Order isn't pending";
		return mission;

	}

	if (order.restaurantId != restaurant.id ||
		order.customerId != customer.id) {

		mission.failureReason = "Order references are invalid";
		return mission;
	}

	if (!std::isfinite(order.payloadKG) || !std::isfinite(drone.parameters.maxPayloadKG) ||
		order.payloadKG < 0.0 || order.payloadKG > drone.parameters.maxPayloadKG) {

		mission.failureReason = "Invalid payload weight";
		return mission;

	}

	std::array<Point3D, 4> points{
		drone.position,
		restaurant.location,
		customer.location,
		drone.basePosition
	};

	for (const Point3D& point : points) {

		if (!graph.isValid(point) || graph.isBlocked(point)) {

			mission.failureReason = "Invaild mission point";
			return mission;

		}

	}

	struct LegRequest {

		MissionLegType type;
		Point3D from;
		Point3D to;
		double payloadKG;

	};

	std::array<LegRequest, 3> requests{

		{
			{

			MissionLegType::toRestaurant,
			drone.position,
			restaurant.location,
			0.0

			},
			{

			MissionLegType::toCustomer,
			restaurant.location,
			customer.location,
			order.payloadKG

			},
			{

			MissionLegType::toBase,
			customer.location,
			drone.basePosition,
			0.0
			}

		}
	};

	for (const LegRequest request : requests) {

		MissionLeg leg;

		leg.type = request.type;
		leg.from = request.from;
		leg.to = request.to;
		leg.payloadKG = request.payloadKG;

		FlightModel flightModel(drone.parameters, environment, request.payloadKG);

		const int start = graph.toIndex(request.from);
		const int goal = graph.toIndex(request.to);
		RoutingCost routingCost(flightModel, criterion);

		leg.route = WeightedAStar::findPath(graph, start, goal, routingCost);

		if (!leg.route.found) {

			mission.failureReason = "Mission route not found";
			return mission;

		}

		leg.metrics = RouteEvaluator::evaluate(

			graph,
			leg.route,
			flightModel
		);

		if (!leg.metrics.feasible) {

			mission.failureReason = "Mission leg is infeasible";
			return mission;

		}

		mission.totalDistanceMeters += leg.metrics.distanceMeters;
		mission.totalTimeSeconds += leg.metrics.timeSeconds;
		mission.totalEnergyWh += leg.metrics.energyWh;

		mission.legs.push_back(leg);

	}

	if (mission.totalEnergyWh > drone.availableEnergyWh()) {

		mission.failureReason = "Insufficient battery energy";
		return mission;

	}

	mission.remainingBatteryWh = drone.batteryWh - mission.totalEnergyWh;

	mission.feasible = true;

	return mission;

}