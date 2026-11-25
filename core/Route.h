#ifndef ROUTE_H
#define ROUTE_H

#include <vector>

struct Route {

	std::vector<int> vertices;
	double cost = 0.0;
	bool found = false;

	int expandedNodes = 0;

};

#endif //ROUTE_H

