#include <stdio.h>
#include <stdlib.h>
#include <fcntl.h>
#include <sys/mman.h>
#include <unistd.h>
#include <time.h>
#include <math.h>

// personal headers
#include "imu_correction.h"
#include "rover.h"

// --------------------------- globals ------------------------------- //
#define NUM_SAMPLES 100         // number of samples for intializing the ywa global var

// Speeds based on different cases
#define BRAKE_SPEED                 (DEFAULT_MOTOR_SPEED/2)    // reverse speed applied briefly during stall recovery to dislodge stuck wheels before stopping
#define TERRAIN_SLOW_SPEED          (DEFAULT_MOTOR_SPEED/2)    // target speed for LOW tilt (linear interpolation between DEFAULT_MOTOR_SPEED and this value)
#define TERRAIN_MODERATE_SPEED      (DEFAULT_MOTOR_SPEED/2)    // arget speed for MODERATE tilt (same as slow for now, can differentiate further after testing)
#define TERRAIN_MIN_SPEED           (DEFAULT_MOTOR_SPEED/4)    // minimum speed for HIGH pitch (keeps rover moving at bare minimum to avoid stalling on steep incline)
#define MAX_SPEED                   192                        // 255 is the max but there is no reason to be at 255            

// thresholds (based on tuning, these were good thresholds)
#define STALL_MAG_THRESHOLD                  1.08f      // accelerometer magnitude below this while wheels spinning indicates stall (near 1.0g means no forward acceleration) 
#define MOTION_MAG_THRESHOLD                 1.18f      // accelerometer magnitude above this while wheels stopped indicates unintended motion (sliding)
#define STALL_TIME_THRESHOLD_US              500000     // stall condition must persist for 500ms before triggering response (filters out momentary dips)
#define UNINTENDED_MOTION_TIME_THRESHOLD_US  200000     // unintended motion triggers faster at 200ms (sliding on a slope is more dangerous than a stall)
#define ENCODER_DELTA_THRESHOLD              10         // minimum encoder tick change per loop iteration to consider wheels moving
#define YAW_MOVEMENT_ERROR_THRESHOLD         0.015      // yaw error above this triggers tank turn recovery
#define YAW_MOVEMENT_THRESHOLD               (YAW_MOVEMENT_ERROR_THRESHOLD/2)   // half of error threshold (used as hysteresis band to prevent oscillating in and out of tank turn mode)

/*
  deadband, weight, max correction limits [imu_correction_apply()]
  correction signal = (yaw_error * YAW_WEIGHT) + (gyro_z_rate * RATE_WEIGHT) + (integral * INTEGRAL_WEIGHT)
  mathematically equivalent to a PD controller applied to rover heading
*/
#define YAW_ERROR_DEADBAND 0.5f        // minimum yaw error in degrees to trigger correction (filters out sensor noise and small drift that does not need correcting)
#define GYRO_RATE_DEADBAND 1.5f        // minimum gyro Z rate in dps to trigger correction (raised from 0.5 to filter motor vibration noise picked up by the gyroscope)
#define YAW_WEIGHT         0.5f        // proportional term weight (how much accumulated yaw drift contributes to the correction signal)
#define RATE_WEIGHT        0.5f        // derivative term weight (how much current rotation rate contributes to the correction signal: higher values give faster response to sudden disturbances)
#define MAX_CORRECTION     20.0f       // upper bound on correction magnitude before dynamic max scaling (prevents overcorrection on large errors from dominating motor commands)

// for integral term in imu_correction_appy()
#define INTEGRAL_WEIGHT        0.2f    // I term weight (kept low relative to P and D to prevent integral from dominating during long runs)
#define INTEGRAL_CLAMP         10.0f   // caps integral accumulation to prevent windup (without this the integral grows unbounded if hardware cannot respond to corrections)

// heading correction
static float yaw_reference = 0.0f;              // yaw angle snapshot taken at the start of a movement command (all corrections are relative to this)
static float yaw_error = 0.0f;                  // difference between current yaw and yaw_reference (positive means drifted one way, negative is vice versa)
static float yaw_error_integral = 0.0f;         // accumulated yaw error over time (provides I term to correct persistent drift that P and D alone cannot overcome)

// gyro calibration
static float gyr_z_bias = 0.0f;                 // average gyro Z reading while stationary (subtracted from every gz measurement to remove constant hardware offset)
static float gyro_z_rate_corrected = 0.0f;      // bias-corrected gyro Z rate in dps (represents true rotation rate around vertical axis, used as D term in correction)

// timing
static int64_t start_dt = 0;                    // timestamp of previous loop iteration in microseconds (used to compute delta_dt for Kalman filter update)

// accelerometer state
static double mag_accel = 0.0;                  // magnitude of full 3-axis accelerometer vector (used for stall and unintended motion detection thresholds)                       
static float ax = 0.0f;                         // forward/backward acceleration along rover primary axis (used to determine braking direction during unintended motion response)

// baseline tilt offsets (captured at startup while rover is still)
static float roll_offset = 0.00f;               // resting roll angle due to arm weight asymmetry (~3 degrees right) (subtracted from every roll reading so thresholds are relative to loaded resting position)
static float pitch_offset = 0.00f;              // resting pitch angle due to uneven weight distribution (subtracted from every pitch reading for same reason)

// current terrain and motion mapping (populated each update cycle by get_direction_and_speed())
static mapping_t map;

// system state flags
static bool ready_flag = false;                 // set to true after imu_correction_init() completes successfully (gates all update and apply functions)
static bool warning_flag = false;               // set when tilt is LOW (10-20 degrees) (heading correction disabled, speed unchanged)
static bool critical_flag = false;              // set when tilt is MODERATE (20-35 degrees) (speed reduced, heading correction disabled)
static bool fault_flag = false;                 // set on unrecoverable error (HIGH tilt, IMU read failure) (triggers emergency stop in main loop)

// motion anamoly (set by imu_correction_check_motion(), read by main loop)
static bool unintended_motion_flag = false;     // wheels stopped but IMU detects movement (rover could be sliding or being pushed while commanded to stop)
static bool stall_flag = false;                 // wheels spinning but IMU detects no forward acceleration (rover is stuck against an obstacle)

// tracks the active heading correction state across loop iterations
typedef struct {
    float heading_reference;        // yaw angle snapshot taken when imu_correction_set_heading_reference() is called (the target heading the rover tries to maintain)
    float heading_error_accum;      // accumulated heading error over the course of a movement command (reserved for future use in path recovery logic)
    float last_correction;          // correction value applied in the previous loop iteration (useful for debugging oscillation and tuning weight values)
    bool active;                    // true when a heading reference has been set and correction should be applied and false when rover is stopped or turning
} imu_correction_state;

// global instance of correction state
static imu_correction_state correction_state;

// -------------------------------------------------------------------


// ------------------------ Getter Functions ----------------------------
bool imu_correction_is_fault(void){
    return fault_flag;
}

bool imu_correction_is_critical(void){
    return critical_flag;
}

bool imu_correction_is_warning(void){
    return warning_flag;
}

bool imu_correction_is_stall(void){
    return stall_flag;
}

bool imu_correction_is_unintended_motion(void){
    return unintended_motion_flag;
}

const mapping_t* imu_correction_get_map(void){
    return &map;
}
// ------------------------------------------------------------------------


// function for calculating mag acceleration based on ax, ay, az, and dt
static double magnitude_acceleration(float ax, float ay, float az){
    return sqrt((double)((ax*ax) + (ay*ay) + (az*az)));
}

// Functionality for getting the pitch and roll
static void get_direction_and_speed(float roll, float pitch, double mag_acceleration, mapping_t *map){
    
    // converting to degrees
    float roll_deg = roll * (180 / M_PI);
    float pitch_deg = pitch * (180 / M_PI);

    // checking the pitch
    if (pitch_deg < 0.0f){
        map->pitch_dir = FORWARDS;
    }
    else if (pitch_deg > 0.0f){
        map->pitch_dir = BACKWARDS;
    }
    else {
        map->pitch_dir = PITCH_DEADZONE;
    }

    // checking the roll
    if (roll_deg < 0.f){
        map->roll_dir = LEFT;
    }
    else if (roll_deg > 0.0f){
        map->roll_dir = RIGHT;
    }
    else {
        map->roll_dir = ROLL_DEADZONE;
    }
    
    // getting absolute value
    float abs_roll_deg = fabsf(roll_deg);
    float abs_pitch_deg = fabsf(pitch_deg);

    // whichever is greater is the more dominant tilt angle
    float tilt_angle_deg = ((abs_pitch_deg > abs_roll_deg) ? abs_pitch_deg : abs_roll_deg);
    map->tilt_angle_deg = tilt_angle_deg;

    // checking for tilt speed and setting the tilt in mapping_t struct
    if (tilt_angle_deg < 10.00){
        map->tilt = NONE;
    }
    else if (tilt_angle_deg < 20.00){
        map->tilt = LOW;
    }
    else if (tilt_angle_deg < 35.00){
        map->tilt = MODERATE;
    }
    else {
        map->tilt = HIGH;
    }

    // checking motion
    if (mag_acceleration <= 1.05 ){
        map->motion_speed = STOPPED;
    }
    else if (mag_acceleration > 1.05 && mag_acceleration <= 1.20){
        map->motion_speed = SLOW;
    }
    else if (mag_acceleration > 1.20 && mag_acceleration <= 1.40){
        map->motion_speed = MED;
    }
    else {
        map->motion_speed = FAST;
    }
}

// ----------- new functions for setting all the motors to a certain speed at the same time ---------------------//
static void new_set_all_motor_speeds(int speed){
    motor_set_speed(FRW, -speed);
    motor_set_speed(FLW, speed);
    motor_set_speed(MRW, -speed);
    motor_set_speed(MLW, speed);
    motor_set_speed(RRW, -speed);
    motor_set_speed(RLW, speed);
}

static void new_rover_stop(void){
    motor_set_speed(FRW, 0);
    motor_set_speed(FLW, 0);
    motor_set_speed(MRW, 0);
    motor_set_speed(MLW, 0);
    motor_set_speed(RRW, 0);
    motor_set_speed(RLW, 0);
}
// ---------------------------------------------------------------------------------------------------------------//

/*
  NOTE: The steering functionality did not work at the time, so we decided to use motor_set_speed(). Since steering now works, 
  you could go throught the code and change the code to use the steering motors instead
*/


// ------- for printing to the terminal (going to keep commented out so that it can be used later if needed) -----------------
// static void direction_and_speed_to_string(char **pitch_dir, char **roll_dir, char **tilt_speed, char **motion_speed, mapping_t map){

//     // for writing to dir char**
//     if (map.roll_dir == ROLL_DEADZONE){
//         *roll_dir = "Deadzone";
//     }
//     else if (map.roll_dir == LEFT){
//         *roll_dir = "Left";
//     }
//     else if (map.roll_dir == RIGHT){
//         *roll_dir = "Right";
//     }

//     if (map.pitch_dir == PITCH_DEADZONE){
//         *pitch_dir = "Deadzone";
//     }
//     else if (map.pitch_dir == FORWARDS){
//         *pitch_dir = "Forwards";
//     }
//     else {
//         *pitch_dir = "Backwards";
//     }
    
    
//     // for writing to speed char**
//     if (map.tilt == NONE){
//         *tilt_speed = "None";
//     }
//     else if (map.tilt == LOW){
//         *tilt_speed = "Low";
//     }
//     else if (map.tilt == MODERATE){
//         *tilt_speed = "Moderate";
//     }   
//     else {
//         *tilt_speed = "High";
//     }


//     // for writing to speed char**
//     if (map.motion_speed == STOPPED){
//         *motion_speed = "Stopped";
//     }
//     else if (map.motion_speed == SLOW){
//         *motion_speed = "Slow";
//     }
//     else if (map.motion_speed == MED){
//         *motion_speed = "Medium";
//     }   
//     else {
//         *motion_speed = "Fast";
//     }
// }
// -------------------------------------------------------------------------------------------------------------

/*
  imu_correction_set_heading_reference():
  - called once at the start of each forward movement command before motors are engaged
  - snapshots the current yaw from the ESKF as the reference heading the rover will maintain during driving
  - resets all correction state so previous movement errors do not carry over into the new movement command
  - must be called after imu_correction_init() has completed (ready_flag must be true)
*/
void imu_correction_set_heading_reference(){
    float roll, pitch, yaw;
    kalman_get_attitude(&roll, &pitch, &yaw);

    // debug (printing to the terminal, can comment out if needed)
    printf("SET_HEADING | roll: %.3f pitch: %.3f yaw: %.3f\n", roll, pitch, yaw);

    // store heading reference
    correction_state.heading_reference = yaw;
    yaw_reference = yaw;
    
    // reset correction state
    correction_state.heading_error_accum = 0.0f;
    correction_state.last_correction = 0.0f;

    // state active
    correction_state.active = true;
}

/*
  imu_correction_clear_heading_reference():
  - called when the rover stops or transitions out of straight-line driving (turning, stopping, fault response)
  - deactivates heading correction so imu_correction_apply() does not apply motor corrections while the rover is not driving forward
  - resets all correction state including the integral term (prevents accumulated error from one movement command bleeding into the next)
  - pair with imu_correction_set_heading_reference() (set at movement start, clear at movement end)
*/
void imu_correction_clear_heading_reference(){
    // state inactive
    correction_state.active = false;

    // reset heading reference to zero
    correction_state.heading_reference = 0.0f;

    // reset correction state
    correction_state.heading_error_accum = 0.0f;
    correction_state.last_correction = 0.0f;
    yaw_error_integral = 0.0f;
}


/*
  imu_correction_init():
  - called once at startup before any movement commands are sent (must complete successfully before any other imu_correction functions are used)
  - performs three tasks:
    1. gyro Z bias calibration — reads NUM_SAMPLES IMU readings while rover is stationary and averages the gyro Z output
       this average represents the constant hardware offset that must be subtracted from every subsequent gz reading to get true rotation rate
    2. ESKF settling (runs kalman_update() for NUM_SAMPLES iterations to allow the filter to converge to a stable attitude estimate)
       the filter needs several hundred milliseconds of data before roll, pitch, and yaw are reliable enough to use
    3. baseline offset capture (snapshots roll, pitch, and yaw after the settling period)
       roll_offset and pitch_offset remove the static lean caused by the robotic arm weight asymmetry (~3 degrees right roll)
       yaw_reference sets the initial heading that imu_correction_set_heading_reference() will later override at movement start
  - precondition: rover must be stationary on flat ground during this call
                  any movement during init will corrupt the gyro bias average and the baseline offsets
  returns 0 on success, -1 if any IMU read fails during the calibration loop
*/
int imu_correction_init(struct bmi2_dev* dev){

    // time init code
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    start_dt = (int64_t)ts.tv_sec * 1000000LL + ts.tv_nsec / 1000LL;
    int64_t end_dt;
    float delta_dt;

    // looping through the number of samples
    int i = 0;
    for (; i < NUM_SAMPLES; i++){

        // get time variables for loop iteration
        struct timespec ts_end;
        clock_gettime(CLOCK_MONOTONIC, &ts_end);
        end_dt = (int64_t)ts_end.tv_sec * 1000000LL + ts_end.tv_nsec / 1000LL;
        delta_dt = (float) (end_dt - start_dt) / 1000000.0f;

        // getting accel and gyr
        struct bmi2_sens_axes_data acc, gyr;
        int8_t rslt = bmi270_kria_read_ag(dev, &acc, &gyr);

        // check result of reading the registers on IMU
        if (rslt == BMI2_OK){

            // converting acceleration to g's
            ax = (float) (acc.x / (32768.0f / 4.0f));
            float ay = (float) (acc.y / (32768.0f / 4.0f));
            float az = (float) (acc.z / (32768.0f / 4.0f));

            // converting gyr data to degrees per second (dps)
            float gx = (float) (gyr.x / (32768.0f / 2000.0f));
            float gy = (float) (gyr.y / (32768.0f / 2000.0f));
            float gz = (float) (gyr.z / (32768.0f / 2000.0f));
            gyr_z_bias += (float) (gyr.z / (32768.0f / 2000.0f));        // converting to dps

            // ----- debugging NAN issue ------- //
            // if (i == 0 || i == 49 || i == 99){
            //     float r, p, yw;
            //     kalman_get_attitude(&r, &p, &yw);
            //     printf("INIT sample %d | roll: %.3f pitch: %.3f yaw: %.3f dt: %.6f\n", i, r, p, yw, delta_dt);
            // }

            // kalman_update(ax, ay, -az, gx, gy, gz, delta_dt);       // negating az (was weird on the esp)
            // if (delta_dt <= 0.0f || delta_dt > 1.0f){
            //     printf("WARNING: bad delta_dt in init: %.6f, skipping kalman_update\n", delta_dt);
            //     start_dt = end_dt;
            //     continue;
            // }
            // --------------------------------- //

            // update the kalman filter with data from IMU and delay
            kalman_update(ax, ay, -az, gx, gy, gz, delta_dt);
            bmi270_delay_us(3333, NULL);                                  // small delay (3.33 ms)
        }
        else {
            printf("The result of bmi270_kria_read_ag() was not BMI2_OK\n");
            return -1;      
        }

        // reassign the start time
        start_dt = end_dt;
    }

    // average the gyro_z bias data out (needs to be a global reference)
    gyr_z_bias /= i;

    // want to get the attitude so we can update the yaw_reference, roll and pitch offsets global variable
    float roll, pitch, yaw;
    kalman_get_attitude(&roll, &pitch, &yaw);
    printf("INIT END | roll: %.3f pitch: %.3f yaw: %.3f\n", roll, pitch, yaw);
    yaw_reference = yaw;
    roll_offset = roll;
    pitch_offset = pitch;

    // set the ready flag to true and return
    ready_flag = true;
    return 0;
}


/*
  imu_correction_update():
  - called every loop iteration while the rover is moving (serves as the main sensor processing and terrain decision function)
  - performs four tasks in order:
     1. reads fresh accelerometer and gyroscope data from the BMI270 and advances the ESKF with the new measurements
     2. applies roll and pitch baseline offsets to remove static lean from arm weight asymmetry
     3. evaluates terrain severity via get_direction_and_speed() and responds accordingly:
          NONE — terrain is safe, falls through to compute yaw error for heading correction
          LOW — shallow slope detected, sets warning_flag and returns early (heading correction disabled)
          MODERATE — significant slope detected, sets critical_flag, reduces speed, returns early
          HIGH — extreme slope detected, sets fault_flag, stops all motors, returns -1
     4. computes yaw_error and gyro_z_rate_corrected for use by imu_correction_apply() on the same iteration
 - returns 0 on success, -1 on fault condition (HIGH tilt or IMU read failure)
*/
int imu_correction_update(struct bmi2_dev* dev){

    // check to see if we are ready (if not the init was unsuccessful)
    if (ready_flag == false){
        printf("ready flag is not set in imu_correction_update()\n");
        return -1;
    }

    // reset all flags
    warning_flag = false;
    critical_flag = false;

    // computing the variables for time (start, end, and delta)
    struct timespec ts_end;
    clock_gettime(CLOCK_MONOTONIC, &ts_end);
    int64_t end_dt = (int64_t)ts_end.tv_sec * 1000000LL + ts_end.tv_nsec / 1000LL;
    float delta_dt = (float) (end_dt - start_dt) / 1000000.0f;
    start_dt = end_dt;      // set to new time

    // get data for accelerometer and gyroscope
    struct bmi2_sens_axes_data acc, gyr;
    int8_t rslt = bmi270_kria_read_ag(dev, &acc, &gyr);

    // checking result of reading the registers
    if (rslt == BMI2_OK){

        // converting acceleration to g's
        ax = (float) (acc.x / (32768.0f / 4.0f));       // this one is global
        float ay = (float) (acc.y / (32768.0f / 4.0f));
        float az = (float) (acc.z / (32768.0f / 4.0f));

        // converting gyr data to degrees per second (dps)
        float gx = (float) (gyr.x / (32768.0f / 2000.0f));
        float gy = (float) (gyr.y / (32768.0f / 2000.0f));
        float gz = (float) (gyr.z / (32768.0f / 2000.0f));

        // guard against invalid time steps (zero or negative dt causes NaN in kalman_update(), >1s indicates a timing anomaly)
        if (delta_dt <= 0.0f || delta_dt > 1.0f){
            printf("WARNING: bad delta_dt in update: %.6f\n", delta_dt);
            return 0;
        }
        kalman_update(ax, ay, -az, gx, gy, gz, delta_dt);

        // get roll, pitch, and yaw
        float roll, pitch, yaw;
        kalman_get_attitude(&roll, &pitch, &yaw);

        // subtract baseline offsets to normalize roll and pitch relative to the rover's loaded resting position
        roll = roll - roll_offset;
        pitch = pitch - pitch_offset;

        // calculating the distance moved (global variable)
        mag_accel = magnitude_acceleration(ax, ay, az);

        // getting the mapping of roll and pitch
        get_direction_and_speed(roll, pitch, mag_accel, &map);


        // checking to see if the rover is stopped
        if (map.motion_speed == STOPPED){
            
            // Compute the current yaw error as the difference between the stored heading reference and the current yaw
            yaw_error = yaw - yaw_reference;

            // Compute the gyro Z rotation rate error after bias subtraction
            gyro_z_rate_corrected = gz - gyr_z_bias;
            return 0;
        }

        // check if rover exceeds threshold for tilt
        switch (map.tilt){

            case NONE:
                
                // terrain is ok, proceed with heading correction
                break;

            case LOW:
                
                // set the warning flag, disable heading correction, keep moving
                warning_flag = true;
                return 0;

            case MODERATE:

                // set critical flag, slow down to TERRAIN_SLOW_SPEED 
                critical_flag = true;
                new_set_all_motor_speeds(TERRAIN_SLOW_SPEED);
                return 0;

            case HIGH:

                // call new_rover_stop(), set fault flag, return early
                fault_flag = true;
                new_rover_stop();           
                return -1;

            default: 

                // set fault flag, print error message, call new_rover_stop()
                fault_flag = true;
                printf("In default case statement for imu_correction_update()\n");
                new_rover_stop();           
                return -1;
        }

        // Compute the current yaw error as the difference between the stored heading reference and the current yaw
        yaw_error = yaw - yaw_reference;

        // Compute the gyro Z rotation rate error after bias subtraction
        gyro_z_rate_corrected = gz - gyr_z_bias;
    }
    else {

        // if there was an error reading from the IMU, stop the rover, set the fault flag
        printf("There was an error reading from bmi270_kria_read_ag() in imu_correction_update()\n");
        new_rover_stop();
        fault_flag = true;
        return -1;
    }

    // success!
    return 0;
}

/*
  imu_correction_handle_terrain():
  - called from main loop when warning_flag or critical_flag is set by imu_correction_update()
  - applies proportional speed reduction based on tilt severity using linear interpolation between DEFAULT_MOTOR_SPEED and the target terrain speed
  - roll is checked before pitch because lateral tilt is more dangerous than fore/aft incline for a six-wheeled rover
  - speed interpolation formula: speed = DEFAULT_MOTOR_SPEED + (TARGET_SPEED - DEFAULT_MOTOR_SPEED) * fraction
    where fraction is how far the tilt angle is through the severity band (0.0 at band entry, 1.0 at band exit)
    this ensures a smooth speed reduction rather than a sudden step change when crossing a threshold
  - resets yaw_reference at the end of each call (terrain traversal changes the rover heading so the previous
    reference is no longer valid and heading correction should restart from the new heading when terrain clears)
  - returns 0 on success, -1 on fault condition (HIGH roll tilt or unexpected tilt/direction combination)
*/
int imu_correction_handle_terrain(const mapping_t* map){

    // check roll first (are we moving?)
    if (map->roll_dir != ROLL_DEADZONE){

        // HIGH roll tilt exceeds safe operating limit — stop immediately and set fault
        if (map->tilt == HIGH){

            // trigger fault flag and stop the rover
            fault_flag = true;
            new_rover_stop();
            return -1;
        }
        else if (map->tilt == MODERATE){    

            // slow down all six wheels (using linear interpolation)
            float fraction = (map->tilt_angle_deg - 20.0f) / (35.0f - 20.0f);
            int speed = (int) ((float)DEFAULT_MOTOR_SPEED + (TERRAIN_MODERATE_SPEED - (float)DEFAULT_MOTOR_SPEED) * fraction);
            new_set_all_motor_speeds(speed);
        }
        else if (map->tilt == LOW){    

            // minor speed reduction using linear interpolation
            float fraction = (map->tilt_angle_deg - 10.0f) / (20.0f - 10.0f);
            int speed = (int) ((float)DEFAULT_MOTOR_SPEED + (TERRAIN_SLOW_SPEED - (float)DEFAULT_MOTOR_SPEED) * fraction);
            new_set_all_motor_speeds(speed);           
        }
        else {
            printf("Unexpected combination\n");
            fault_flag = true;
            return -1;
        }
    }

    // checking the pitch now
    else if (map->pitch_dir != PITCH_DEADZONE){

        if (map->tilt == HIGH){

            // slow the rover to min speed
            new_set_all_motor_speeds(TERRAIN_MIN_SPEED);
        }
        else if (map->tilt == MODERATE){
            
            // slow down all six wheels using linear interpolation           
            float fraction = (map->tilt_angle_deg - 20.0f) / (35.0f - 20.0f);
            int speed = (int) ((float)DEFAULT_MOTOR_SPEED + (TERRAIN_MODERATE_SPEED - (float)DEFAULT_MOTOR_SPEED) * fraction); 
            new_set_all_motor_speeds(speed);
        }
        else if (map->tilt == LOW){

            // minor speed reduction using linear interpolation
            float fraction = (map->tilt_angle_deg - 10.0f) / (20.0f - 10.0f);
            int speed = (int) ((float)DEFAULT_MOTOR_SPEED + (TERRAIN_SLOW_SPEED - (float)DEFAULT_MOTOR_SPEED) * fraction);
            new_set_all_motor_speeds(speed);
        }
        else {
            printf("Unexpected combination\n");
            fault_flag = true;
            return -1;
        }
    }
    else {
        // both pitch and roll are in a deadzone (function should not be called)
        printf("Warning: Pitch and Roll are in a deadzone (flat land), should not be called\n");
        fault_flag = true;
        return -1;
    }

    // reset yaw reference to current heading after terrain handling (the rover's heading may have changed
    // during the terrain response so the old reference is stale and must be updated before heading correction resumes) 
    float roll, pitch, yaw;
    kalman_get_attitude(&roll, &pitch, &yaw);
    yaw_reference = yaw;

    return 0;
}

// imu_correction_apply helper function for clamping
static float clamp(float val, float min, float max){
    if (val < min) return min;
    if (val > max) return max;
    return val;
}

/*
  imu_correction_apply():
  - called every loop iteration after imu_correction_update() (applies differential motor commands to correct heading drift)
  - implements a PID-equivalent correction structure:
      P term: yaw_error * YAW_WEIGHT (responds to accumulated heading drift from reference)
      D term: gyro_z_rate_corrected * RATE_WEIGHT (responds to current rotation rate for fast disturbance rejection)
      I term: yaw_error_integral * INTEGRAL_WEIGHT (responds to persistent drift that P and D alone cannot overcome)
  - uses a two-zone response based on yaw error magnitude:
      small error (below YAW_MOVEMENT_ERROR_THRESHOLD) (all wheels run at DEFAULT_MOTOR_SPEED, no differential correction)
      large error (above YAW_MOVEMENT_ERROR_THRESHOLD) (asymmetric speed: one side at DEFAULT_MOTOR_SPEED, other at TERRAIN_MIN_SPEED)
        this creates a gentler version of a tank turn  (rover curves back toward reference heading while still moving forward)
  - dynamic max scales correction authority with error magnitude (small drift gets small authority, large disturbance gets more)
  - returns 0 if correction_state is inactive or both signals are within deadband, 1 if correction was applied
*/
int imu_correction_apply(){

    // check to see if the heading is active
    if (!correction_state.active){
        return 0;
    }

    // read error and rate from Kalman filter
    float yaw_err = yaw_error;
    float gyro_z_rate_err = gyro_z_rate_corrected;

    // check deadbands 
    if ((fabsf(yaw_err) < YAW_ERROR_DEADBAND) && (fabsf(gyro_z_rate_err) < GYRO_RATE_DEADBAND)) {
        // within deadband, no correction applied
        correction_state.last_correction = 0;
        return 0;
    }

    // accumulate yaw error over time for integral term (scaled by 0.1f to accumulate slowly and avoid dominating the correction signal)
    yaw_error_integral += yaw_error * 0.1f;

    // clamp integral to INTEGRAL_CLAMP to prevent windup (without this the integral grows unbounded if the rover cannot physically respond to corrections)
    yaw_error_integral = clamp(yaw_error_integral, -INTEGRAL_CLAMP, INTEGRAL_CLAMP);  

    // compute weighted correction signal combining P, I, and D terms
    float weighted_correction = yaw_err * YAW_WEIGHT + gyro_z_rate_err * RATE_WEIGHT + yaw_error_integral * INTEGRAL_WEIGHT;

    // computing dynamic max based on error magnitude
    float dynamic_max = fminf(fabsf(yaw_err) * 50.0f + fabsf(gyro_z_rate_err) * 5.0f, 30.0f);

    // clamp correction to max limits: dynamic_max 
    weighted_correction = clamp(weighted_correction, -dynamic_max, dynamic_max);

    // compute boosted speed for the faster side during large error correction (capped at MAX_SPEED to stay within motor controller limits)
    int boosted_speed = DEFAULT_MOTOR_SPEED + abs((int) weighted_correction);
    boosted_speed = (boosted_speed > MAX_SPEED) ? MAX_SPEED : boosted_speed;

    // debugging
    printf("IMU CORRECTION | YAW_ERR: %.3f | GYRO_Z: %.3f | INTEGRAL: %.3f | CORRECTION: %.3f | DYNAMIC MAX: %f | BOOSTED_SPEED: %d\n", yaw_err, gyro_z_rate_err, yaw_error_integral, weighted_correction, dynamic_max, boosted_speed);

    if (fabsf(yaw_err) > YAW_MOVEMENT_ERROR_THRESHOLD){

        if (yaw_err < 0){
            // large rightward drift (slow right side to TERRAIN_MIN_SPEED and keep left at DEFAULT_MOTOR_SPEED)
            // creates a curved correction rather than a full stop — rover continues moving forward while rotating back toward reference heading
            motor_set_speed(MOTOR_FRONT_RIGHT_WHEEL, -TERRAIN_MIN_SPEED);
            motor_set_speed(MOTOR_MIDDLE_RIGHT_WHEEL, -TERRAIN_MIN_SPEED);
            motor_set_speed(MOTOR_REAR_RIGHT_WHEEL, -TERRAIN_MIN_SPEED);
            motor_set_speed(MOTOR_FRONT_LEFT_WHEEL, DEFAULT_MOTOR_SPEED);
            motor_set_speed(MOTOR_MIDDLE_LEFT_WHEEL, DEFAULT_MOTOR_SPEED);
            motor_set_speed(MOTOR_REAR_LEFT_WHEEL, DEFAULT_MOTOR_SPEED);
            printf("stopping right side\n");
        }
        else {
            // large leftward drift (slow left side to TERRAIN_MIN_SPEED and keep right at DEFAULT_MOTOR_SPEED)
            // same curved correction logic as above, mirrored for opposite drift direction
            motor_set_speed(MOTOR_FRONT_LEFT_WHEEL, TERRAIN_MIN_SPEED);
            motor_set_speed(MOTOR_MIDDLE_LEFT_WHEEL, TERRAIN_MIN_SPEED);
            motor_set_speed(MOTOR_REAR_LEFT_WHEEL, TERRAIN_MIN_SPEED);
            motor_set_speed(MOTOR_FRONT_RIGHT_WHEEL, -DEFAULT_MOTOR_SPEED);
            motor_set_speed(MOTOR_MIDDLE_RIGHT_WHEEL, -DEFAULT_MOTOR_SPEED);
            motor_set_speed(MOTOR_REAR_RIGHT_WHEEL, -DEFAULT_MOTOR_SPEED);
            printf("stopping left side\n");
        }
    }
    else {
        // yaw error within normal correction range — drive both sides at DEFAULT_MOTOR_SPEED
        // weighted_correction and dynamic_max are still computed above for logging purposes even though no differential is applied here
        motor_set_speed(MOTOR_FRONT_LEFT_WHEEL, DEFAULT_MOTOR_SPEED);
        motor_set_speed(MOTOR_MIDDLE_LEFT_WHEEL, DEFAULT_MOTOR_SPEED);
        motor_set_speed(MOTOR_REAR_LEFT_WHEEL, DEFAULT_MOTOR_SPEED);
        motor_set_speed(MOTOR_FRONT_RIGHT_WHEEL, -DEFAULT_MOTOR_SPEED);
        motor_set_speed(MOTOR_MIDDLE_RIGHT_WHEEL, -DEFAULT_MOTOR_SPEED);
        motor_set_speed(MOTOR_REAR_RIGHT_WHEEL, -DEFAULT_MOTOR_SPEED);
        printf("going straight default\n");
    }
     
    // updating last correction with weighted correction
    correction_state.last_correction = weighted_correction;
    return 1; // correction applied
}

/*
  imu_correction_check_motion():
  - called every loop iteration to cross-check wheel encoder data against IMU accelerometer data
  - detects two anomalous conditions by comparing what the motors are commanded to do versus what the IMU observes:

    STALL — wheels are spinning (avg_wheel_delta > ENCODER_DELTA_THRESHOLD) but IMU shows no forward acceleration
            (mag_accel < STALL_MAG_THRESHOLD) indicating the rover is stuck against an obstacle
            response: brief reverse burst at BRAKE_SPEED for 200ms to dislodge, then full stop
            must persist for STALL_TIME_THRESHOLD_US before triggering to filter out momentary dips

    UNINTENDED MOTION — wheels are not spinning (avg_wheel_delta <= ENCODER_DELTA_THRESHOLD) but IMU shows
                        acceleration above MOTION_MAG_THRESHOLD indicating the rover is sliding or being pushed
                        response: brief braking burst in the opposite direction of motion for 200ms, then full stop
                        ax sign determines direction — positive ax means sliding forward, apply reverse
                        must persist for UNINTENDED_MOTION_TIME_THRESHOLD_US before triggering

  - Note: rover_reverse() and rover_forward() are replaced with new_set_all_motor_speeds() (see rover.c for context)
    returns 0 during normal operation, -1 if stall or unintended motion response was triggered
*/
int imu_correction_check_motion(){

    // check to see if the system is ready to operate or not
    if (ready_flag == false){
        return -1;      // return early (not ready)
    }

    // setting static variables
    static int64_t stall_start_us = 0;
    static int64_t unintended_motion_start_us = 0;

    // to store the position read from wheel encoders
    static int64_t prev_pos_frw = 0;
    static int64_t prev_pos_flw = 0;
    static int64_t prev_pos_mrw = 0;
    static int64_t prev_pos_mlw = 0;
    static int64_t prev_pos_rrw = 0;
    static int64_t prev_pos_rlw = 0;

    // flag for first call
    static bool first_call = true;

    // want to get the current time for comparisons
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    int64_t current_us = (int64_t) ts.tv_sec * 1000000LL + ts.tv_nsec / 1000LL;

    // get motor positions on each wheel:
    int64_t curr_frw = motor_get_position(MOTOR_FRONT_RIGHT_WHEEL);
    int64_t curr_flw = motor_get_position(MOTOR_FRONT_LEFT_WHEEL);
    int64_t curr_mrw = motor_get_position(MOTOR_MIDDLE_RIGHT_WHEEL);
    int64_t curr_mlw = motor_get_position(MOTOR_MIDDLE_LEFT_WHEEL);
    int64_t curr_rrw = motor_get_position(MOTOR_REAR_RIGHT_WHEEL);
    int64_t curr_rlw = motor_get_position(MOTOR_REAR_LEFT_WHEEL);

    // first call guard (initialize previous positions to current positions so first delta computation returns zero)
    // without this the first call would compute a delta from uninitialized values (0) which could falsely trigger stall detection
    if (first_call){
        first_call = false;
        prev_pos_frw = curr_frw;
        prev_pos_flw = curr_flw;
        prev_pos_mrw = curr_mrw;
        prev_pos_mlw = curr_mlw;
        prev_pos_rrw = curr_rrw;
        prev_pos_rlw = curr_rlw;
        return 0;
    }

    // compute the delta in curr - prev
    int64_t delta_frw = curr_frw - prev_pos_frw;
    int64_t delta_flw = curr_flw - prev_pos_flw;
    int64_t delta_mrw = curr_mrw - prev_pos_mrw;
    int64_t delta_mlw = curr_mlw - prev_pos_mlw;
    int64_t delta_rrw = curr_rrw - prev_pos_rrw;
    int64_t delta_rlw = curr_rlw - prev_pos_rlw;

    // overall wheel estimate
    int64_t avg_wheel_dist = (delta_frw + delta_flw + delta_mrw + delta_mlw + delta_rrw + delta_rlw) / 6;
    int64_t avg_wheel_delta = llabs(avg_wheel_dist);

    // update the prev wheels
    prev_pos_frw = curr_frw;
    prev_pos_flw = curr_flw;
    prev_pos_mrw = curr_mrw;
    prev_pos_mlw = curr_mlw;
    prev_pos_rrw = curr_rrw;
    prev_pos_rlw = curr_rlw;

    // if the rover is moving
    if (avg_wheel_delta > ENCODER_DELTA_THRESHOLD){

        // want to check what the IMU is reading
        if (mag_accel < STALL_MAG_THRESHOLD){

            if (stall_start_us == 0){
                
                // record the current time stamp into stall_start_us
                stall_start_us = current_us;
                // motion is being monitored (hits return 0 at the bottom)
            }
            else {

                // compute the elapsed time
                int64_t elapsed_time = current_us - stall_start_us;

                // check to see if the elapsed time exceeds the threshold
                if (elapsed_time > STALL_TIME_THRESHOLD_US){
                    
                    // trigger stall response
                    stall_flag = true;
                    new_set_all_motor_speeds(-BRAKE_SPEED);
                    
                    // wait 200ms and then stop
                    bmi270_delay_us(200000, NULL);    
                    new_rover_stop();
                    stall_start_us = 0;
                    return -1;
                }
            }
        }
        else {
            // rover is moving as it is supposed to, reset stall_start_us
            stall_start_us = 0;
        }
    }
    else {

        // motor is not running, check to see what the IMU is reading
        if (mag_accel > MOTION_MAG_THRESHOLD){
            // rover is supposed to be stopped but the rover is moving
            if (unintended_motion_start_us == 0){
                // first iteration detecting unintended motion (record timestamp to begin measuring how long it persists)
                unintended_motion_start_us = current_us;
            }
            else {
                int64_t elapsed_time = current_us - unintended_motion_start_us;
                if (elapsed_time > UNINTENDED_MOTION_TIME_THRESHOLD_US){
                    
                    // unintended motion confirmed (persisted beyond threshold, apply braking response opposite to direction of sliding)
                    unintended_motion_flag = true;

                    // ax > 0 means rover is accelerating forward (sliding forward) (apply reverse to brake)
                    if (ax > 0.0f){

                        // applying reverse
                        new_set_all_motor_speeds(-BRAKE_SPEED);
                        
                        // wait 200ms and then stop
                        bmi270_delay_us(200000, NULL);    
                        new_rover_stop();
                    }
                    // rover is accelerating backward (sliding backward) (apply forward to brake)
                    else {

                        // applying forward brake
                        new_set_all_motor_speeds(BRAKE_SPEED);
                        
                        // wait 200ms and then stop
                        bmi270_delay_us(200000, NULL);    
                        new_rover_stop();
                    }

                    unintended_motion_start_us = 0;
                    return -1;
                }
            }
        }
        else {
            unintended_motion_start_us = 0;
            // rover is correctly stopped, no unintended motion
        }
    }
    
    return 0;
}
