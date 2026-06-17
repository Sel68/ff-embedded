#include "Position.h"
#include "TaskManager.h"
IMU  imu;
MAG  mag;
Position position(imu, mag);

void TaskManager::PositionTask(void* argument){
    // Run calibrations first
    imu.Init();
    imu.Calibrate_Gyro();

    mag.WhoAmI();
    mag.Init();
    
    mag.Calibrate(30000);  // 30 seconds, rotate through all orientations

    // Seed Kalman from first real reading
    position.Init();

    for (;;) {
        position.Update();
        osDelay(100);  // 100 Hz
    }
}