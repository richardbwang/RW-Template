using namespace vex;

// Format: extern device deviceName;

extern brain Brain;

// VEXcode devices
extern controller controller_1;
extern motor left_chassis1;
extern motor left_chassis2;

extern motor_group left_chassis;
extern motor right_chassis1;
extern motor right_chassis2;

extern motor_group right_chassis;
extern rotation liftHeight;
extern inertial inertial_sensor;
extern optical example_optical_sensor;
extern distance example_distance_sensor;
extern digital_out example_piston;
extern rotation horizontal_tracker;
extern rotation vertical_tracker;
extern distance front_sensor;
extern distance left_sensor;
extern distance right_sensor;
extern distance back_sensor;

extern motor toggle1;
extern motor toggle2;
extern motor_group toggle_group;

extern motor rightLift;
extern motor leftLift;
extern motor_group lift;

extern motor claw;
extern motor clawRollers;
extern distance clawDistance;

// USER-CONFIGURABLE PARAMETERS (CHANGE BEFORE USING THIS TEMPLATE)
extern double distance_between_wheels;
extern double wheel_distance_in;
extern double distance_kp, distance_ki, distance_kd;
extern double turn_kp, turn_ki, turn_kd;
extern double heading_correction_kp, heading_correction_ki, heading_correction_kd;

extern bool using_horizontal_tracker;
extern bool using_vertical_tracker;
extern double horizontal_tracker_dist_from_center;
extern double vertical_tracker_dist_from_center;
extern double horizontal_tracker_diameter;
extern double vertical_tracker_diameter;

//Distance Reset Setup
extern double front_sensor_offsetX;
extern double front_sensor_offsetY;
extern double left_sensor_offsetX;
extern double left_sensor_offsetY;
extern double right_sensor_offsetX;
extern double right_sensor_offsetY;
extern double back_sensor_offsetX;
extern double back_sensor_offsetY;

// Advanced Tuning Parameters
extern bool heading_correction;
extern bool dir_change_start;
extern bool dir_change_end;
extern double min_output;
extern double max_slew_accel_fwd;
extern double max_slew_decel_fwd;
extern double max_slew_accel_rev;
extern double max_slew_decel_rev;
extern double chase_power;

// ============================================================================
// CASCADE LIFT PARAMETERS
// Values live in robot-config.cpp. The CascadeLift class reads these in
// its start() routine. Tune them with the help of LIFT_TUNING.md.
// ============================================================================
// PID gains (output in volts, input in degrees)
extern double lift_pid_kp, lift_pid_ki, lift_pid_kd;
// Gravity feedforward: flat upward voltage (V) that holds the lift up.
extern double lift_gravity_ff;
// Trapezoidal motion-profile limits for automatic moves.
extern double lift_profile_speed;  // cruise speed (deg/s)
extern double lift_profile_accel;   // acceleration   (deg/s^2)
// Arrival detection.
extern double lift_arrival_tolerance; // degrees
extern double lift_arrival_settle;    // msec within tolerance to be "arrived"
// Soft limits (motor-degrees). Protect the mechanism from over-travel.
extern double lift_min_position;
extern double lift_max_position;
// Max output voltage (V). Usually 12.0.
extern double lift_max_output;
// Named preset heights (motor-degrees).
extern double lift_preset_bottom;
extern double lift_preset_low;
extern double lift_preset_medium;
extern double lift_preset_high;
extern double lift_preset_top;

// Forward-declare the global lift instance (defined in robot-config.cpp
// after the motor group is constructed).

/**
 * Used to initialize code/tasks/devices added using tools in VEXcode Pro.
 * 
 * This should be called at the start of your int main function.
 */
void vexcodeInit(void);
