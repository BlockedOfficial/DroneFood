#ifndef ASTAR_H
#define ASTAR_H

#include "Route.h"
#include "Graph3D.h"

class AStar {

public:
	static Route findPath(const Graph3D& graph, int start, int goal);

private:

	static double heuristic(const Point3D& current, const Point3D& goal);

};


#endif //ASTAR_H

