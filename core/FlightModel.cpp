#include "FlightModel.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

FlightModel::FlightModel(const DroneParameters& drone, const Environment& environment)
	: m_drone(drone), m_environment(environment){

	if (m_drone.airspeed <= 0.0 ||
		m_drone.cruisePower <= 0.0 ||
		m_drone.climbExtraPower < 0.0 ||
		m_drone.batteryCapacityWh <= 0.0 ||
		m_drone.batteryReserve < 0.0 ||
		m_drone.batteryReserve >= 1.0 ||
		m_environment.cellSizeMeters <= 0.0) {

		throw std::invalid_argument("Invalid flight model parameters");

	}

	}

FlightSegment FlightModel::calculateSegment(const Point3D& from, const Point3D& to) const{


	FlightSegment result;

	const double cellSize = m_environment.cellSizeMeters;

	Vector3D displacement{
		(to.x - from.x) * cellSize,
		(to.y - from.y) * cellSize,
		(to.z - from.z) * cellSize,
	};

	const double distance = displacement.lenght();

	if (distance <= 0.0) {

		return result;

	}

	result.distanceMeters = distance;

	Vector3D direction{

		displacement.x / distance,
		displacement.y / distance,
		displacement.z / distance,

	};

	const Vector3D& wind = m_environment.wind;

	const double windParallel =	wind.dot(direction);

	const double windPerpendicularSquared =	std::max(0.0,wind.dot(wind) - windParallel * windParallel);


	const double airspeedSquared = m_drone.airspeed * m_drone.airspeed;

	if (windPerpendicularSquared > airspeedSquared) {
		return result;
	}

	const double groundSpeed = windParallel + std::sqrt(std::max(0.0, airspeedSquared - windPerpendicularSquared));

	if (groundSpeed <= 1e-9) {

		return result;

	}

	result.groundSpeed = groundSpeed;

	result.timeSeconds = distance / groundSpeed;

	double power = m_drone.cruisePower;

	if (displacement.z > 0.0) {

		power += m_drone.climbExtraPower;

	}

	result.energyWh = power * result.timeSeconds / 3600.0;

	result.feasible = true;

	return result;

}

double FlightModel::availableEnergyWh() const {

	return m_drone.batteryCapacityWh * (1 - m_drone.batteryReserve);

}

double FlightModel::cellSizeMeters() const {

	return m_environment.cellSizeMeters;

}

double FlightModel::maxGroundSpeed() const {

	return m_drone.airspeed + m_environment.wind.lenght();

}

double FlightModel::minPower() const {

	return m_drone.cruisePower;

}