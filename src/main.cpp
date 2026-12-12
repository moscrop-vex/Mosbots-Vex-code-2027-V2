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

// Toggle
motor AutoToggleMotor(PORT11, ratio18_1, false);

bool slowModeEnabled = false;
bool slowModePressed = false;

// Speed settings (in %)
constexpr int driveSpeed = 80;
constexpr int slowDriveSpeed = 40;
constexpr int liftUpSpeed = 100;
constexpr int liftDownSpeed = 70;
constexpr int clawUpDownSpeed = 40;

// Auton settings
constexpr int autoDriveSpeed = 70;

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

  AutoToggleMotor.stop(brakeType::hold);
}

void autonToggle(){
  drive(100,0,false);
  wait(400,msec);
  drive(-100,0,false);
  wait(700,msec);
  drive(0,0,false);
  wait(300,msec);
}

void autonRight(void)
{
  moveLift(liftUpSpeed);
  wait(800, msec);
  moveLift(0);

  autonToggle();
  autonToggle();

  drive(autoDriveSpeed, 0, false);
  wait(800, msec);
  drive(0, 0, false);

  drive(0, 65, false);
  wait(625, msec);
  drive(0, 0, false);

  drive(autoDriveSpeed, 0, false);
  wait(1600, msec);
  drive(0, 0, false);

  moveLift(-liftDownSpeed);
  wait(700, msec);
  moveLift(0);

  ClawInOut.spin(directionType::rev, 100, velocityUnits::pct);
  wait(300,msec);
  ClawInOut.stop(brakeType::hold);

  drive(-100, 0 ,false);
  wait(300,msec);
  drive(0, 0, false);
}

void autonLeft(void)
{
  moveLift(liftUpSpeed);
  wait(800, msec);
  moveLift(0);

  autonToggle();
  autonToggle();

  drive(autoDriveSpeed, 0, false);
  wait(800, msec);
  drive(0, 0, false);

  drive(0, -65, false);
  wait(625, msec);
  drive(0, 0, false);

  drive(autoDriveSpeed, 0, false);
  wait(1600, msec);
  drive(0, 0, false);

  moveLift(-liftDownSpeed);
  wait(700, msec);
  moveLift(0);

  ClawInOut.spin(directionType::rev, 100, velocityUnits::pct);
  wait(300,msec);
  ClawInOut.stop(brakeType::hold);

  drive(-100, 0 ,false);
  wait(300,msec);
  drive(0, 0, false);
}

struct AutonRoutine
{
  const char *name;
  void (*run)(void);
};

const AutonRoutine autons[] = {
    {"Right", autonRight},
    {"Left", autonLeft},
};

constexpr int autonCount = sizeof(autons) / sizeof(autons[0]);
int autonIndex = 0;
bool autonUpPressed = false;
bool autonDownPressed = false;
bool brainTouchPressed = false;

// Brain touchscreen selector layout (V5 screen is 480 x 272)
constexpr int selectorTitleY = 40;
constexpr int selectorLeft = 20;
constexpr int selectorTopY = 60;
constexpr int selectorWidth = 440;
constexpr int selectorRowHeight = 50;
constexpr int selectorGap = 12;

void autonomous(void)
{
  autons[autonIndex].run();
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
  Controller1.Screen.print("Claw:%.0f Auton:%s",
                           ClawInOut.temperature(temperatureUnits::celsius),
                           autons[autonIndex].name);
}

void drawAutonSelector()
{
  Brain.Screen.clearScreen();
  Brain.Screen.setFont(mono30);
  Brain.Screen.setPenColor(white);
  Brain.Screen.setFillColor(black);
  Brain.Screen.printAt(selectorLeft, selectorTitleY, "Select Autonomous");

  for (int i = 0; i < autonCount; i++)
  {
    const int rowY = selectorTopY + i * (selectorRowHeight + selectorGap);
    const bool selected = (i == autonIndex);
    Brain.Screen.drawRectangle(selectorLeft, rowY, selectorWidth, selectorRowHeight,
                               selected ? blue : black);
    Brain.Screen.setPenColor(white);
    Brain.Screen.setFillColor(selected ? blue : black);
    Brain.Screen.printAt(selectorLeft + 15, rowY + 35, false, "%s", autons[i].name);
  }

  Brain.Screen.setPenColor(white);
  Brain.Screen.setFillColor(black);
  Brain.Screen.printAt(selectorLeft, 250, "Tap a name to select");
}

void displayAutonSelection()
{
  Controller1.Screen.clearScreen();
  Controller1.Screen.setCursor(1, 1);
  Controller1.Screen.print("Auton: %s", autons[autonIndex].name);
  Controller1.Screen.setCursor(2, 1);
  Controller1.Screen.print("Select on Brain");
}

bool updateAutonSelector()
{
  if (Competition.isAutonomous())
  {
    return false;
  }

  const int previousIndex = autonIndex;

  // Brain touchscreen always responds, even while disabled by field control.
  if (Brain.Screen.pressing())
  {
    if (!brainTouchPressed)
    {
      brainTouchPressed = true;
      const int x = Brain.Screen.xPosition();
      const int y = Brain.Screen.yPosition();
      for (int i = 0; i < autonCount; i++)
      {
        const int rowY = selectorTopY + i * (selectorRowHeight + selectorGap);
        if (x >= selectorLeft && x <= selectorLeft + selectorWidth &&
            y >= rowY && y <= rowY + selectorRowHeight)
        {
          autonIndex = i;
          break;
        }
      }
    }
  }
  else
  {
    brainTouchPressed = false;
  }

  // Controller arrows only work when the robot is not field-disabled.
  if (Controller1.ButtonUp.pressing())
  {
    if (!autonUpPressed)
    {
      autonUpPressed = true;
      autonIndex = (autonIndex + autonCount - 1) % autonCount;
    }
  }
  else
  {
    autonUpPressed = false;
  }

  if (Controller1.ButtonDown.pressing())
  {
    if (!autonDownPressed)
    {
      autonDownPressed = true;
      autonIndex = (autonIndex + 1) % autonCount;
    }
  }
  else
  {
    autonDownPressed = false;
  }

  return autonIndex != previousIndex;
}

int main()
{
  Competition.autonomous(autonomous);
  Competition.drivercontrol(usercontrol);

  pre_auton();

  Controller1.Screen.clearScreen();
  drawAutonSelector();

  bool selectorVisible = false;
  bool wasEnabled = false;
  int tempDisplayTimer = 0;

  while (true)
  {
    const bool enabled = Competition.isEnabled();
    const bool changed = updateAutonSelector();

    if (changed)
    {
      drawAutonSelector();
    }

    if (!enabled)
    {
      if (!selectorVisible || changed)
      {
        displayAutonSelection();
        selectorVisible = true;
      }
    }
    else
    {
      selectorVisible = false;
      if (!wasEnabled || tempDisplayTimer <= 0 || changed)
      {
        displayMotorTemperatures();
        tempDisplayTimer = 1000 / 20;
      }
    }

    wasEnabled = enabled;

    if (tempDisplayTimer > 0)
    {
      tempDisplayTimer--;
    }

    wait(20, msec);
  }
}
