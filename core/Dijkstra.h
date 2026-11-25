#ifndef DIJKSTRA_H
#define DIJKSTRA_H

#include "Route.h"
#include "Graph3D.h"

class Dijkstra {

public:

	static Route findPath(const Graph3D& graph, int start, int goal);

};

#endif //DIJKSTRA_H
