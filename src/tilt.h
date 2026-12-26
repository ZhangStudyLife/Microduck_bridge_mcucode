#ifndef IMU_TILT_H
#define IMU_TILT_H
void Tilt_Reset(void);
extern volatile unsigned tilt_adaptive; /* 0: fixed 3 s. 1: rate-dependent 3 to 6 s. */
void Tilt_RestartCalibration(void);
int Tilt_Calibrate(const float g[3], const float a[3], float bias[3]);
/* Native axes, gyro in/out (bias-corrected and filtered) in degrees/s, accelerometer in g. q rotates body to
 * world. */
int Tilt_Update(float gyro[3], const float accel[3], float dt, int clipped, float q[4]);
void Tilt_Euler(const float q[4], float degrees[3]);
#endif
