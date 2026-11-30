
#ifndef options_LUGE7_SN185_H
#define	options_LUGE7_SN185_H


#define GYRO_OFFSET_TABLE "../libUDB/gyro_tables/table_luge7_sn185.h"
#define CALIBRATIONX	1.0134
#define CALIBRATIONY	1.0134
#define CALIBRATIONZ	1.0134

#if (ACCEL_RANGE == 16)
#define CALIB_GRAVITY	2048
#define CAL_GRAV_X 2050
#define CAL_GRAV_Y 2052
#define CAL_GRAV_Z 2035
#endif // 16

#if (ACCEL_RANGE == 8)
#define CALIB_GRAVITY	4096
#define CAL_GRAV_X	4103
#define CAL_GRAV_Y	4108
#define CAL_GRAV_Z	4075
#endif // 8

//4103. 4108. 4075


#endif	/* options_LUGE7_SN185_H */

