/*----------------------------------------------------------------------------*/
/*                                                                            */
/*    Module:       main.cpp                                                  */
/*    Author:       errortoast                                                */
/*    Created:      12/4/2026, 3:59:41 PM                                     */
/*    Description:  V5 project                                                */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include <cmath>

using namespace vex;

competition Competition;

brain Brain;
controller Controller1 = controller(primary);

// Drive
motor DriveLeft1(PORT15, ratio18_1, false); // left back
motor DriveLeft2(PORT13, ratio18_1, false); // left front
motor DriveRight1(PORT14, ratio18_1, true); // right back
motor DriveRight2(PORT12, ratio18_1, true); // right front

// Lift
motor RightLift(PORT19, ratio18_1, false);
motor LeftLift(PORT20, ratio18_1, false);

// Claw
motor ClawInOut(PORT17, ratio6_1, false);
motor ClawUpDownMotor(PORT18, ratio36_1, false); // ts doesnt exist anymore

// Toggle
motor AutoToggleMotor(PORT11, ratio18_1, false);

constexpr double GpsXOffset = -3350.0;     // 220mm left of robot center
constexpr double GpsYOffset = -140.0;      // 110mm behind robot center
constexpr double gpsHeadingOffset = 180.0; // 180 degrees offset to match robot forward direction

bool slowModeEnabled = false;
bool slowModePressed = false;

gps transform(PORT16, GpsXOffset, GpsYOffset, distanceUnits::mm, gpsHeadingOffset, turnType::right);

// Speed settings (in %)
constexpr int driveSpeed = 80;
constexpr int slowDriveSpeed = 40;
constexpr int liftUpSpeed = 100;
constexpr int liftDownSpeed = 70;
constexpr int clawUpDownSpeed = 40;

// Autonomous Rotation Settings
constexpr double rotationTolerance = 3.0; // in degrees
// Autonomous Movement Settings
constexpr double positionTolerance = 30.0; // in mm

inline double clamp(double value, double min, double max)
{
  if (value < min)
  {
    return min;
  }
  if (value > max)
  {
    return max;
  }
  return value;
}

static void drive(int forward, int turn, bool slowMode)
{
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

// Move lift: positive speed = up, negative speed = down, 0 = stop (hold)
static void moveLift(int speed)
{
  if (speed > 0)
  {
    LeftLift.spin(directionType::fwd, speed, velocityUnits::pct);
    RightLift.spin(directionType::rev, speed, velocityUnits::pct);
  }
  else if (speed < 0)
  {
    LeftLift.spin(directionType::rev, -speed, velocityUnits::pct);
    RightLift.spin(directionType::fwd, -speed, velocityUnits::pct);
  }
  else
  {
    LeftLift.stop(brakeType::hold);
    RightLift.stop(brakeType::hold);
  }
}

void pre_auton(void)
{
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

void autonomous(void)
{
  const int autoDriveSpeed = 70;  

  moveLift(liftUpSpeed);
  wait(100, msec);
  moveLift(0);

  drive(autoDriveSpeed, 0, false);
  wait(800, msec);
  drive(0, 0, false);

  drive(0, 100, false);
  wait(400, msec);
  drive(0, 0, false);

  drive(autoDriveSpeed, 0, false);
  wait(900, msec);
  drive(0, 0, false);
}

void usercontrol(void)
{
  while (true)
  {
    // DRIVE
    drive(Controller1.Axis3.position(), Controller1.Axis1.position(), slowModeEnabled);

    // SLOWMODE
    if (Controller1.ButtonRight.pressing() && !slowModePressed)
    {
      slowModePressed = true;
      slowModeEnabled = !slowModeEnabled;
    }
    else if (!Controller1.ButtonRight.pressing())
    {
      slowModePressed = false;
    }

    // LIFT
    if (Controller1.ButtonR1.pressing())
    {
      moveLift(liftUpSpeed);
    }
    else if (Controller1.ButtonR2.pressing())
    {
      moveLift(-liftDownSpeed);
    }
    else
    {
      if (Controller1.ButtonA.pressing())
      {
        LeftLift.spin(directionType::fwd, liftUpSpeed / 2, velocityUnits::pct);
      }
      else if (Controller1.ButtonB.pressing())
      {
        LeftLift.spin(directionType::rev, liftUpSpeed / 2, velocityUnits::pct);
      }
      else
      {
        LeftLift.stop(brakeType::hold);
      }
      if (Controller1.ButtonX.pressing())
      {
        RightLift.spin(directionType::rev, liftUpSpeed / 2, velocityUnits::pct);
      }
      else if (Controller1.ButtonY.pressing())
      {
        RightLift.spin(directionType::fwd, liftUpSpeed / 2, velocityUnits::pct);
      }
      else
      {
        RightLift.stop(brakeType::hold);
      }
    }

    // CLAW
    if (Controller1.ButtonL1.pressing())
    {
      ClawInOut.spin(directionType::fwd, 100, velocityUnits::pct);
    }
    else if (Controller1.ButtonL2.pressing())
    {
      ClawInOut.spin(directionType::rev, 100, velocityUnits::pct);
    }
    else
    {
      ClawInOut.stop(brakeType::hold);
    }
    if (Controller1.ButtonUp.pressing())
    {
      ClawUpDownMotor.spin(directionType::fwd, clawUpDownSpeed, velocityUnits::pct);
    }
    else if (Controller1.ButtonDown.pressing())
    {
      ClawUpDownMotor.spin(directionType::rev, clawUpDownSpeed, velocityUnits::pct);
    }
    else
    {
      ClawUpDownMotor.stop(brakeType::hold);
    }

    wait(20, msec);
  }
}

inline void displayMotorTemperatures()
{
  Controller1.Screen.clearScreen();
  Controller1.Screen.setCursor(1, 1);
  if (slowModeEnabled)
  {
    Controller1.Screen.print("(S) DrL:%.0f (S) DrR:%.0f",
                             (DriveLeft1.temperature(temperatureUnits::celsius) + DriveLeft2.temperature(temperatureUnits::celsius)) / 2,
                             (DriveRight1.temperature(temperatureUnits::celsius) + DriveRight2.temperature(temperatureUnits::celsius)) / 2);
  }
  else
  {
    Controller1.Screen.print("DrL:%.0f DrR:%.0f",
                             (DriveLeft1.temperature(temperatureUnits::celsius) + DriveLeft2.temperature(temperatureUnits::celsius)) / 2,
                             (DriveRight1.temperature(temperatureUnits::celsius) + DriveRight2.temperature(temperatureUnits::celsius)) / 2);
  }
  Controller1.Screen.setCursor(2, 1);
  Controller1.Screen.print("LLift:%.0f RLift:%.0f",
                           LeftLift.temperature(temperatureUnits::celsius),
                           RightLift.temperature(temperatureUnits::celsius));
  Controller1.Screen.setCursor(3, 1);
  Controller1.Screen.print("ClawIO:%.0f",
                           ClawInOut.temperature(temperatureUnits::celsius));
}

int main()
{
  Competition.autonomous(autonomous);
  Competition.drivercontrol(usercontrol);

  pre_auton();

  Controller1.Screen.clearScreen();

  while (true)
  {
    // displayMotorTemperatures();
    wait(1000, msec);
  }
}
