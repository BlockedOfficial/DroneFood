#ifndef GRAPH3D_H
#define GRAPH3D_H

#include <vector>
#include "Point3D.h"
#include "Edge.h"

class Graph3D {

public:

	Graph3D(int width, int height, int depth);
	int vertexCount() const;
	bool isValid(const Point3D& point) const;
	int toIndex(const Point3D& point) const;
	Point3D fromIndex(int index) const;
	std::vector<Edge> getNeighbors(int index) const;
	void setBlocked(const Point3D& point, bool blocked = true);
	bool isBlocked(const Point3D& point) const;

	
private:

	bool canMove(const Point3D& from, const Point3D& to) const;

	int m_width;
	int m_height;
	int m_depth;

	std::vector<bool> m_blocked;

};

#endif //GRAPH3D_H
