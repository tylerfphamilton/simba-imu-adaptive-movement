/* 
  kalman_wrapper.cpp:
  - C-compatible wrapper around the C++ ESKF (Error State Kalman Filter) library
  - the ESKF is implemented as a C++ template class in ESKF.h — this wrapper exposes
    a plain C interface via extern "C" so imu_correction.c can call it without C++ linkage
  - the filter is instantiated as a static pointer and allocated once at kalman_init() time
    all three functions must be called in order each loop iteration:
      kalman_init() once at startup → kalman_update() every loop → kalman_get_attitude() every loop
*/

#include "ESKF.h"

// single static filter instance (only one attitude estimate is maintained at a time)
// allocated on the heap at init time so the C++ constructor runs before any filter operations
static IMU_EKF::ESKF<float>* filter = nullptr;

extern "C" {

    /* 
      kalman_init()
      - allocates the ESKF and initializes the filter state using the first valid accelerometer reading
        the initial accelerometer vector defines which way is down (this sets the initial roll and pitch estimates)
      - yaw is initialized to zero since there is no absolute heading reference without a magnetometer
      - must be called with a valid non-zero az value (passing zeros produces NaN via atan2(0,0) in initWithAcc())
      - az is negated by the caller before passing here (the BMI270 is mounted in a non-standard orientation)
      - on the Kria KR260 such that the raw az reads negative when the rover is upright
    */
    void kalman_init(float ax, float ay, float az){
        filter = new IMU_EKF::ESKF<float>();
        filter->initWithAcc(ax, ay, az);
    }

    /*
      kalman_update():
      - advances the filter state by one time step using fresh IMU data
      - called every loop iteration with the latest accelerometer and gyroscope readings
      - four operations in fixed order:
          predict()     — propagates the state forward by dt seconds using gyroscope integration
                          estimates how much the rover has rotated since the last update
          correctAcc()  — uses the accelerometer to correct roll and pitch via gravity reference
                          gravity always points down so the accelerometer anchors the tilt estimate
          correctGyr()  — applies gyroscope correction to refine the rotation rate estimate
          reset()       — folds the accumulated error state back into the reference quaternion
                          zeroes the error state so it is ready to accumulate new corrections next iteration
     - dt must be positive and less than 1.0 second — the caller guards against invalid dt values
     - az is negated by the caller before passing here — same orientation correction as kalman_init()
    */
    void kalman_update(float ax, float ay, float az, float gx, float gy, float gz, float dt){
        filter->predict(dt);
        filter->correctAcc(ax, ay, az);
        filter->correctGyr(gx, gy, gz);
        filter->reset();
    }


    /*
      kalman_get_attitude():
      - reads the current roll, pitch, and yaw estimates from the filter output
      - called every loop iteration after kalman_update() to get the latest attitude
        roll  — rotation around the front-to-back axis — positive means right side lower
        pitch — rotation around the side-to-side axis — negative means nose down (FORWARDS direction)
        yaw   — rotation around the vertical axis — relative heading, initialized to zero at kalman_init()
                yaw drifts over time without an absolute reference — used only for short-term heading correction
      - values are in radians — callers multiply by (180.0f / M_PI) when degrees are needed for display
    */
    void kalman_get_attitude(float *roll, float *pitch, float *yaw){
        filter->getAttitude(*roll, *pitch,  *yaw);
    }
}

