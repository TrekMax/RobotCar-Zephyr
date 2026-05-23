#ifndef ROBOTCAR_ICM20948_H
#define ROBOTCAR_ICM20948_H

#include "robotcar/report_packet.h"

int robotcar_icm20948_init(void);
int robotcar_icm20948_sample(struct robotcar_report_imu_raw *raw);

#endif
