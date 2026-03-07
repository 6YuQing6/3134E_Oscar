#include "main.h"

/////
// For installation, upgrading, documentations, and tutorials, check out our website!
// https://ez-robotics.github.io/EZ-Template/
/////

// Chassis constructor

pros::Controller master(pros::E_CONTROLLER_MASTER);

ez::Drive chassis(
    // These are your drive motors, the first motor is used for sensing!
    {18, -9, -20},     // Left Chassis Ports (negative port will reverse it!)
    {14, -11, 15},  // Right Chassis Ports (negative port will reverse it!)

    13,      // IMU Port
    3.17,  // Wheel Diameter (Remember, 4" wheels without screw holes are actually 4.125!)
    450);   // Wheel RPM = cartridge * (motor gear / wheel gear)

// Uncomment the trackers you're using here!
// - `8` and `9` are smart ports (making these negative will reverse the sensor)
//  - you should get positive values on the encoders going FORWARD and RIGHT
// - `2.75` is the wheel diameter
// - `4.0` is the distance from the center of the wheel to the center of the robot
ez::tracking_wheel horiz_tracker(17, 2.75, -3.02);  // This tracking wheel is perpendicular to the drive wheels
ez::tracking_wheel vert_tracker(9, 2.75,-0.02);   // This tracking wheel is parallel to the drive wheels
//-0.01 -3.2
/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */
void initialize() {
  // Print our branding over your terminal :D

 ez::ez_template_print();

  pros::delay(500);  // Stop the user from doing anything while legacy ports configure

  // Look at your horizontal tracking wheel and decide if it's in front of the midline of your robot or behind it
  //  - change `back` to `front` if the tracking wheel is in front of the midline
  //  - ignore this if you aren't using a horizontal tracker
  chassis.odom_tracker_back_set(&horiz_tracker);
  // Look at your vertical tracking wheel and decide if it's to the left or right of the center of the robot
  //  - change `left` to `right` if the tracking wheel is to the right of the centerline
  //  - ignore this if you aren't using a vertical tracker
  chassis.odom_tracker_left_set(&vert_tracker);

  // Configure your chassis controls
  chassis.opcontrol_curve_buttons_toggle(true);   // Enables modifying the controller curve with buttons on the joysticks
  chassis.opcontrol_drive_activebrake_set(0.0);   // Sets the active brake kP. We recommend ~2.  0 will disable.
  chassis.opcontrol_curve_default_set(0.0, 0.0);  // Defaults for curve. If using tank, only the first parameter is used. (Comment this line out if you have an SD card!)

  // Set the drive to your own constants from autons.cpp!
  default_constants();

  // These are already defaulted to these buttons, but you can change the left/right curve buttons here!
  // chassis.opcontrol_curve_buttons_left_set(pros::E_CONTROLLER_DIGITAL_LEFT, pros::E_CONTROLLER_DIGITAL_RIGHT);  // If using tank, only the left side is used.
  // chassis.opcontrol_curve_buttons_right_set(pros::E_CONTROLLER_DIGITAL_Y, pros::E_CONTROLLER_DIGITAL_A);

 // Autonomous Selector using LLEMU

  ez::as::auton_selector.autons_add({
          //{"SKILLS\n\n4 clean match loading + 2 long goal scored + Upper Goal + Red Side Clear and Parking", Skills},

      {"SOLO AWP\n\n13 Balls 3 goals", SoloAWP},

      {"RIGHT LONG AND UPPER GOAL\n\nHalf AWP.", HalfSoloAWP},
      {"RIGHT SUPER RUSH\n\n4 Balls Long Goal + Push ", RightSideSuperRush},
      {"RIGHT RUSH + PUSH\n\n7 Balls Long Goal + Push", RightSideRushPush},
      {"RIGHT RUSH\n\n7 Balls Long Goal NO Push", RightSideRush},

      {"LEFT SUPER RUSH\n\n4 Balls Long Goal + Push", LeftSideSuperRush},
      {"LEFT LONG AND UPPER GOAL + PUSH\n\n7 Balls Long Goal and Upper Goal + Push", LeftSideMiddlePush},
      {"LEFT LONG AND UPPER GOAL\n\n7 Balls Long Goal and Upper Goal NO Push", LeftSideMiddle},     
      {"LEFT RUSH + PUSH\n\n7 Balls Long Goal + Push", LeftSideRushPush},
      {"LEFT RUSH\n\n7 Balls Long Goal NO Push", LeftSideRush},

      {"SKILLS\n\n4 clean match loading + 2 long goal scored + Upper Goal + Red Side Clear and Parking", Skills},
      {"Measure Offsets\n\nThis will turn the robot a bunch of times and calculate your offsets for your tracking wheels.", measure_offsets},
  });

  Intake1.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  Intake2.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

  // Initialize chassis and auton selector
  chassis.initialize();
  ez::as::initialize();
  
  master.rumble(chassis.drive_imu_calibrated() ? "." : "---");
}

/**
 * Runs while the robot is in the disabled state of Field Management System or
 * the VEX Competition Switch, following either autonomous or opcontrol. When
 * the robot is enabled, this task will exit.
 */
void disabled() 
{
}

/**
 * Runs after initialize(), and before autonomous when connected to the Field
 * Management System or the VEX Competition Switch. This is intended for
 * competition-specific initialization routines, such as an autonomous selector
 * on the LCD.
 *
 * This task will exit when the robot is enabled and autonomous or opcontrol
 * starts.
 */

void competition_initialize() 
{
    // Guardamos posición inicial del motor Intake2
    double lastPosIntake2 = Intake2.get_position();
    bool movedUp = false;
    bool movedDown = false;
    const double threshold = 10; // umbral para detectar movimiento

    while (pros::competition::is_disabled()) {
        // --- Leer posición actual ---
        double currentPos = Intake2.get_position();
        double delta = currentPos - lastPosIntake2;

        // --- Movimiento hacia adelante → subir página ---
        if (delta > threshold && !movedUp) {
            ez::as::page_up();
            movedUp = true;
            movedDown = false;
        }

        // --- Movimiento hacia atrás → bajar página ---
        if (delta < -threshold && !movedDown) {
            ez::as::page_down();
            movedDown = true;
            movedUp = false;
        }

        // --- Reset flags cuando el motor se detiene ---
        if (fabs(delta) < threshold) {
            movedUp = false;
            movedDown = false;
        }

        lastPosIntake2 = currentPos;

        pros::delay(100); // evita sobrecarga del CPU
    }
}
/**
 * Runs the user autonomous code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the autonomous
 * mode. Alternatively, this function may be called in initialize or opcontrol
 * for non-competition testing purposes.
 *
 * If the robot is disabled or communications is lost, the autonomous task
 * will be stopped. Re-enabling the robot will restart the task, not re-start it
 * from where it left off.
 */
void autonomous() 
{
  chassis.pid_targets_reset();                // Resets PID targets to 0
  chassis.drive_imu_reset();                  // Reset gyro position to 0
  chassis.drive_sensor_reset();               // Reset drive sensors to 0
  chassis.odom_xyt_set(0_in, 0_in, 0_deg);    // Set the current position, you can start at a specific position with this
  chassis.drive_brake_set(MOTOR_BRAKE_HOLD);  // Set motors to hold.  This helps autonomous consistency

  /*
  Odometry and Pure Pursuit are not magic

  It is possible to get perfectly consistent results without tracking wheels,
  but it is also possible to have extremely inconsistent results without tracking wheels.
  When you don't use tracking wheels, you need to:
   - avoid wheel slip
   - avoid wheelies
   - avoid throwing momentum around (super harsh turns, like in the example below)
  You can do cool curved motions, but you have to give your robot the best chance
  to be consistent
  */
// LeftSideMiddle();
//Skills();
SoloAWP();
  //ez::as::auton_selector.selected_auton_call();  // Calls selected auton from autonomous selector
}
// fefeeef

/**
 * Simplifies printing tracker values to the brain screen
 */
void screen_print_tracker(ez::tracking_wheel *tracker, std::string name, int line) {
  std::string tracker_value = "", tracker_width = "";
  // Check if the tracker exists
  if (tracker != nullptr) {
    tracker_value = name + " tracker: " + util::to_string_with_precision(tracker->get());             // Make text for the tracker value
    tracker_width = "  width: " + util::to_string_with_precision(tracker->distance_to_center_get());  // Make text for the distance to center
  }
  ez::screen_print(tracker_value + tracker_width, line);  // Print final tracker text
}

/**
 * Ez screen task
 * Adding new pages here will let you view them during user control or autonomous
 * and will help you debug problems you're having
 */
void ez_screen_task() {
  while (true) {
    // Only run this when not connected to a competition switch
    if (!pros::competition::is_connected()) {
      // Blank page for odom debugging
      if (chassis.odom_enabled() && !chassis.pid_tuner_enabled()) {
        // If we're on the first blank page...
        if (ez::as::page_blank_is_on(0)) {
          // Display X, Y, and Theta
          ez::screen_print("x: " + util::to_string_with_precision(chassis.odom_x_get()) +
                               "\ny: " + util::to_string_with_precision(chassis.odom_y_get()) +
                               "\na: " + util::to_string_with_precision(chassis.odom_theta_get()),
                           1);  // Don't override the top Page line

          // Display all trackers that are being used
          screen_print_tracker(chassis.odom_tracker_left, "l", 4);
          screen_print_tracker(chassis.odom_tracker_right, "r", 5);
          screen_print_tracker(chassis.odom_tracker_back, "b", 6);
          screen_print_tracker(chassis.odom_tracker_front, "f", 7);
        }
      }
    }

    // Remove all blank pages when connected to a comp switch
    else {
      if (ez::as::page_blank_amount() > 0)
        ez::as::page_blank_remove_all();
    }

    pros::delay(ez::util::DELAY_TIME);
  }
}
pros::Task ezScreenTask(ez_screen_task);

/**
 * Gives you some extras to run in your opcontrol:
 * - run your autonomous routine in opcontrol by pressing DOWN and B
 *   - to prevent this from accidentally happening at a competition, this
 *     is only enabled when you're not connected to competition control.
 * - gives you a GUI to change your PID values live by pressing X
 */
void ez_template_extras() {
  // Only run this when not connected to a competition switch
  if (!pros::competition::is_connected()) {
    // PID Tuner
    // - after you find values that you're happy with, you'll have to set them in auton.cpp

    // Enable / Disable PID Tuner
    //  When enabled:
    //  * use A and Y to increment / decrement the constants
    //  * use the arrow keys to navigate the constants
    if (master.get_digital_new_press(DIGITAL_X))
      chassis.pid_tuner_toggle();

    // Trigger the selected autonomous routine
    if (master.get_digital(DIGITAL_B) && master.get_digital(DIGITAL_DOWN)) {
      pros::motor_brake_mode_e_t preference = chassis.drive_brake_get();
      autonomous();
      chassis.drive_brake_set(preference);
    }

    // Allow PID Tuner to iterate
    chassis.pid_tuner_iterate();
  }

  // Disable PID Tuner when connected to a comp switch
  else {
    if (chassis.pid_tuner_enabled())
      chassis.pid_tuner_disable();
  }
}

/**
 * Runs the operator control code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the operator
 * control mode.
 *
 * If no competition control is connected, this function will run immediately
 * following initialize().
 *
 * If the robot is disabled or communications is lost, the
 * operator control task will be stopped. Re-enabling the robot will restart the
 * task, not resume it from where it left off.
 */


bool colorSort = true;
bool descoreState = false;
bool middleState = false;
bool matchloaderState = false;
bool downPressed = false;
bool middlePressed = false;
bool upPressed = false;

void opcontrol() {
  // This is preference to what you like to drive on
  chassis.drive_brake_set(MOTOR_BRAKE_COAST);

  while (true) {
    // Gives you some extras to make EZ-Template ezier

            //  ez::screen_print("x: " + util::to_string_with_precision(chassis.odom_x_get()) +
            //                    "\ny: " + util::to_string_with_precision(chassis.odom_y_get()) +
            //                    "\na: " + util::to_string_with_precision(chassis.odom_theta_get()),
            //                1);  // Don't override the top Page line

    // ez_template_extras();
    // printf("Distance: %d mm\n", DistanceSensor.get());
    // if (DistanceSensor.get() > 500) {
    //   MatchLoad.set_value(true);
    // }                                                               

    // chassis.opcontrol_tank();  // Tank control
    chassis.opcontrol_arcade_standard(ez::SPLIT);   // Standard split arcade
    // chassis.opcontrol_arcade_standard(ez::SINGLE);  // Standard single arcade
    // chassis.opcontrol_arcade_flipped(ez::SPLIT);    // Flipped split arcade
    // chassis.opcontrol_arcade_flipped(ez::SINGLE);   // Flipped single arcade

    if (master.get_digital(DIGITAL_X)) {
            if (!upPressed) {
                descoreState = !descoreState;
                Descore.set_value(descoreState);
                upPressed = true;
            }
        } else {
            upPressed = false;
        }
      
      if (master.get_digital(DIGITAL_B)) {
            if (!downPressed) {
                matchloaderState = !matchloaderState;
                MatchLoad.set_value(matchloaderState);
                downPressed = true;
            }
        } else {
            downPressed = false;
        }

        if (master.get_digital(DIGITAL_A)) {
            if (!middlePressed) {
                middleState = !middleState;
                CenterGoal.set_value(middleState);
                middlePressed = true;
            }
        } else {
            middlePressed = false;
        }

        // ---------------------------------------
        //              INTAKES
        // ---------------------------------------

        // L1 + L2 = Detener + lógica descore de seguridad
        if (master.get_digital(DIGITAL_L1) && master.get_digital(DIGITAL_L2)) {

            Intake1.move(0);
            Intake2.move(0);

            if (master.get_digital(DIGITAL_R1))
                Descore.set_value(false);
            else
                Descore.set_value(true);
        }

        // L1 + R1 = Match Load + Intake1 forward / Intake2 reverse suave
        else if (master.get_digital(DIGITAL_L1) && master.get_digital(DIGITAL_R1)) {
            // MatchLoad.set_value(true);

            Intake1.move(127);
            Intake2.move(-35);
        }

        // Solo L1 = Intake1 forward / Intake2 reverse suave
        else if (master.get_digital(DIGITAL_L1)) {
            Intake1.move(127);
            Intake2.move(90);
            CenterGoal.set_value(true);
        }

        // Solo L2 = ambos intake reverse
        else if (master.get_digital(DIGITAL_L2)) {
            Intake1.move(-127);
            Intake2.move(-127);
        }

        // R2 = Intake1 forward / Intake2 forward
        else if (master.get_digital(DIGITAL_R2)) {
            Intake1.move(127);
            Intake2.move(127);
        }

        // R1 = Intake1 forward + Intake2 reverse + CenterGoal on
        else if (master.get_digital(DIGITAL_R1)) {
            Intake1.move(127);
            Intake2.move_velocity(0);
            // CenterGoal.set_value(true);
        }

        // Nada presionado = detener intakes y actuadores
        else {
            Intake1.move_velocity(0);
            Intake2.move_velocity(0);
            CenterGoal.set_value(false);
            // MatchLoad.set_value(false);
        }

        // ---------------------------------------
        //  BOTÓN LEFT → rutina de empuje
        // ---------------------------------------
        // if (master.get_digital(DIGITAL_LEFT)) {

        //     // Impulso hacia adelante
        //    chassis.drive_set(127,127);
        //     pros::delay(150);
        //     chassis.drive_set(0,0);
        //     pros::delay(300);

        //     // Frenado progresivo
        //     for (int i = 0; i <= 15; i++) {
        //         int power = i * 9;
        //         chassis.drive_set(-power,-power);

        //         pros::delay(20);
        //     }

        //     chassis.drive_set(0,0);
        // }

    pros::delay(ez::util::DELAY_TIME);  // This is used for timer calculations!  Keep this ez::util::DELAY_TIME
  }
}