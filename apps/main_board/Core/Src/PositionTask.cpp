#include "Position.h"
#include "TaskManager.h"
IMU imu;
MAG mag;
Position position(imu, mag);

void TaskManager::PositionTask(void* argument) {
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
    osDelay(pdMS_TO_TICKS(100));  // 100 Hz
  }
}

/*
    Robot:
    funcs:
        void ControlLoop() {

            RunMotos(speed)

        }
    vars:
        robot_state = KICKING, MOVING, IDLE
        x, y, theta = GetPosition
        IMU, Mag
        Motor
        KickerBoard

    KickerBoard:
        Kick()
        Charge()

    Motor:
        GetVBody(vx, vy, w)
            w1, ... w4 = Kin(...)
            SendWheelSpeed(wheel_id, speed)

        GetEncoderData() {
            ...
        }
*/