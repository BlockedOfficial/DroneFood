#include "RoutingCost.h"

#include <cmath>
#include <limits>
#include <stdexcept>

RoutingCost::RoutingCost(const FlightModel& flightModel,OptimizationCriterion criterion)
    : m_flightModel(flightModel), m_criterion(criterion){
}

double RoutingCost::edgeCost(
    const Point3D& from,
    const Point3D& to
) const
{
    const FlightSegment segment =
        m_flightModel.calculateSegment(from, to);

    if (!segment.feasible) {
        return std::numeric_limits<double>::infinity();
    }

    switch (m_criterion) {

    case OptimizationCriterion::Distance:
        return segment.distanceMeters;

    case OptimizationCriterion::Time:
        return segment.timeSeconds;

    case OptimizationCriterion::Energy:
        return segment.energyWh;
    }

    throw std::logic_error(
        "Unknown optimization criterion"
    );
}

double RoutingCost::heuristic(
    const Point3D& current,
    const Point3D& goal
) const
{
    const double dx =
        static_cast<double>(goal.x) - current.x;

    const double dy =
        static_cast<double>(goal.y) - current.y;

    const double dz =
        static_cast<double>(goal.z) - current.z;

    const double distance =
        std::sqrt(dx * dx + dy * dy + dz * dz) *
        m_flightModel.cellSizeMeters();

    switch (m_criterion) {

    case OptimizationCriterion::Distance:
        return distance;

    case OptimizationCriterion::Time:
        return distance /
            m_flightModel.maxGroundSpeed();

    case OptimizationCriterion::Energy:
        return distance *
            m_flightModel.minPower() /
            (m_flightModel.maxGroundSpeed() * 3600.0);
    }

    throw std::logic_error(
        "Unknown optimization criterion"
    );
}
