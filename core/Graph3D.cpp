#include "Graph3D.h"

#include <cmath>
#include <stdexcept>

#include <QDebug>

Graph3D::Graph3D(int width, int height, int depth)
	: m_width(width),
	m_height(height),
	m_depth(depth)

{

	if (width <= 0 || height <= 0 || depth <= 0) {

		throw std::invalid_argument("Graph dimensions must be positive");

	}

	m_blocked.resize(vertexCount(), false);

}

int Graph3D::vertexCount() const {

	return m_width * m_height * m_depth;

}

bool Graph3D::isValid(const Point3D& point) const {

	return point.x >= 0 && point.x < m_width
		&& point.y >= 0 && point.y < m_height
		&& point.z >= 0 && point.z < m_depth;

}

int Graph3D::toIndex(const Point3D& point) const {

	if (!isValid(point)) {

		throw std::out_of_range("Invalid point");

	}

	return point.z * m_width * m_height + point.y * m_width + point.x;

}

Point3D Graph3D::fromIndex(int index) const {

	if (index < 0 || index >= vertexCount()) {

		throw std::out_of_range("Invalid vertex index");

	}

	Point3D point;

	point.x = index % m_width;
	point.y = (index / m_width) % m_height;
	point.z = index / (m_width * m_height);

	return point;
}

std::vector<Edge> Graph3D::getNeighbors(int index) const {

	std::vector<Edge> neighbors;

	Point3D current = fromIndex(index);

	if (isBlocked(current)) {

		return neighbors;

	}

	for (int dx = -1; dx <= 1; ++dx) {
		for (int dy = -1; dy <= 1; ++dy) {
			for (int dz = -1; dz <= 1; ++dz) {

                if (dx == 0 && dy == 0 && dz == 0) {

					continue;

				}

				Point3D next{

					current.x + dx,
					current.y + dy,
					current.z + dz

				};

				if (!canMove(current, next)) {

                    continue;

				}

				const double cost = std::sqrt(static_cast<double>(dx * dx + dy * dy + dz * dz));

				neighbors.push_back({ toIndex(next), cost });

			}
		}
	}

	return neighbors;

}

bool Graph3D::canMove(const Point3D& from, const Point3D& to) const{

	if (!isValid(from) || !isValid(to)) {

		return false;

	}

	if (isBlocked(from) || isBlocked(to)) {

		return false;

	}

	const int dx = to.x - from.x;
	const int dy = to.y - from.y;
	const int dz = to.z - from.z;

	if (dx < -1 || dx > 1 || dy < -1 || dy > 1 || dz < -1 || dz > 1) {

		return false;

	}

	if (dx == 0 && dy == 0 && dz == 0) {

		return false;

	}

	for (int x = 0; x <= 1; ++x) {
		for (int y = 0; y <= 1; ++y) {
			for (int z = 0; z <= 1; ++z) {

				Point3D check{

					from.x + x * dx,
					from.y + y * dy,
					from.z + z * dz

				};

				if (!isValid(check) || isBlocked(check)) {

					return false;

				}
			}
		}
	}
	return true;
}

void Graph3D::setBlocked(const Point3D& point, bool blocked){

	int index = toIndex(point);
	m_blocked[index] = blocked;

}

bool Graph3D::isBlocked(const Point3D& point) const {

	int index = toIndex(point);
	return m_blocked[index];

}
