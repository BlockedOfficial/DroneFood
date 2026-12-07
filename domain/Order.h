#ifndef ORDER_H
#define ORDER_H

#include "OrderStatus.h"

struct Order{

	int id = -1;						//индификатор заказа
	int restaurantId = -1;				//индификатор реста
	int customerId = -1;				//индификатор клиента
	double payloadKG = 0.0;				//масса

	OrderStatus status = OrderStatus::Pending;			//текущее состояние заказа (дефолт - создан)

};

#endif // !ORDER_H
