#ifndef CAN_TRANSMIT_H
#define CAN_TRANSMIT_H

#include "bmi088.h"
#include "MahonyAHRS.h"

typedef struct
{
    float chassis_x;
    float chassis_y;
    float chassis_x_world;
    float chassis_y_world;
    EulerAngleRad_t angle_rad;
    EulerAngle_t angle;
} chassis_state_t;





extern void ops_send_data(void);
extern void ops_send_data_t(void);


#endif // CAN_TRANSMIT_H