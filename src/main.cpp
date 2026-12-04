/*----------------------------------------------------------------------------*/
/*                                                                            */
/*    Module:       main.cpp                                                  */
/*    Author:       errortoast                                                */
/*    Created:      12/4/2026, 3:59:41 PM                                     */
/*    Description:  V5 project                                                */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"

using namespace vex;

competition Competition;

brain Brain;
controller Controller1 = controller(primary);

// Drive
motor DriveLeft1(PORT15, ratio18_1, false);   // left back
motor DriveLeft2(PORT13, ratio18_1, false);   // left front
motor DriveRight1(PORT14, ratio18_1, true);   // right back
motor DriveRight2(PORT12, ratio18_1, true);  // right front

// Lift
motor RightLift(PORT19, ratio18_1, false);
motor LeftLift(PORT20, ratio18_1, false);

// Claw
motor ClawInOut(PORT17, ratio6_1, false);
motor ClawUpDownMotor(PORT18, ratio36_1, false);

motor AutoToggleMotor(PORT11, ratio18_1, false);

double GpsXOffset = -220.0;
double GpsYOffset = -110.0;
double gpsHeadingOffset = 180.0;

bool slowModeEnabled = false;
bool slowModePressed = false;

gps position(PORT16, GpsXOffset, GpsYOffset, distanceUnits::mm, gpsHeadingOffset, turnType::right);

constexpr int driveSpeed = 75;
constexpr int slowDriveSpeed = 45;

static double clamp(double value, double min, double max) {
  if (value < min) {
    return min;
  }
  if (value > max) {
    return max;
  }
  return value;
}

static void driveTank(int forward, int turn, bool slowMode) {
  const double scale = slowMode
      ? slowDriveSpeed / 100.0
      : driveSpeed / 100.0;

  const double leftSpeed = clamp((forward + turn) * scale, -100, 100);
  const double rightSpeed = clamp((forward - turn) * scale, -100, 100);

  DriveLeft1.spin(directionType::fwd, leftSpeed, velocityUnits::pct);
  DriveLeft2.spin(directionType::fwd, leftSpeed, velocityUnits::pct);
  DriveRight1.spin(directionType::fwd, rightSpeed, velocityUnits::pct);
  DriveRight2.spin(directionType::fwd, rightSpeed, velocityUnits::pct);
}

void pre_auton(void) {
  DriveLeft1.setStopping(brakeType::brake);
  DriveRight1.setStopping(brakeType::brake);
  DriveLeft2.setStopping(brakeType::brake);
  DriveRight2.setStopping(brakeType::brake);
  
  LeftLift.setStopping(vex::brakeType::hold);
  RightLift.setStopping(vex::brakeType::hold);
  
  ClawInOut.setStopping(brakeType::hold);
  ClawUpDownMotor.setStopping(brakeType::hold);

  AutoToggleMotor.stop(brakeType::hold);
}

void autonomous(void) {

}

void usercontrol(void) {
  while (true) {
    int driveY = Controller1.Axis3.position();
    int turnX = Controller1.Axis1.position();

    if (Controller1.ButtonRight.pressing() && !slowModePressed) {
      slowModePressed = true;
      slowModeEnabled = !slowModeEnabled;
    } else if (!Controller1.ButtonRight.pressing()) {
      slowModePressed = false;
    }

    driveTank(driveY, turnX, slowModeEnabled);
    wait(20, msec);
  }
}

void displayMotorTemperatures() {
  Controller1.Screen.clearScreen();
  Controller1.Screen.setCursor(1, 1);
  Controller1.Screen.print("DrL:%.0f DrR:%.0f",
                            (DriveLeft1.temperature(temperatureUnits::celsius)+DriveLeft2.temperature(temperatureUnits::celsius))/2,
                            (DriveRight1.temperature(temperatureUnits::celsius)+DriveRight2.temperature(temperatureUnits::celsius))/2);
  Controller1.Screen.setCursor(2, 1);
  Controller1.Screen.print("LLift:%.0f RLift:%.0f",
                            LeftLift.temperature(temperatureUnits::celsius),
                            RightLift.temperature(temperatureUnits::celsius));
  Controller1.Screen.setCursor(3, 1);
  Controller1.Screen.print("ClawIO:%.0f ClawUD:%.0f C",
                            ClawInOut.temperature(temperatureUnits::celsius),
                            ClawUpDownMotor.temperature(temperatureUnits::celsius));
}

int main() {
  Competition.autonomous(autonomous);
  Competition.drivercontrol(usercontrol);

  pre_auton();

  Brain.Screen.clearScreen();

  while (true) {
    displayMotorTemperatures();
    wait(1000, msec);
  }
}
