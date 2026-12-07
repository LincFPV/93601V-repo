/*----------------------------------------------------------------------------*/
/*                                                                            */
/*    Team 93601V - Tank drive competition code for VEX V5 Override          */
/*                                                                            */
/*    Ports (same as TankDrive.cpp):                                          */
/*      Drive (4 x 11W = 44W): left 3 (front) + 11 (back),                    */
/*                             right 8 (front) + 20 (back)                    */
/*      Inertial 16, Radio: any free port   Drive geared 36:60 (motor:wheel)  */
/*      Lift 1, 10        Side toggles: left 2, right 9 (5.5W motors)         */
/*      Claw piston: 3-wire port A                                            */
/*      Drive and side toggles run on voltage (12 V = full power). The lift   */
/*      runs at 75% speed going up and 50% going down.                        */
/*                                                                            */
/*    Driver controls:                                                        */
/*      Left stick up/down = forward / back    Right stick X = turn           */
/*      R1 / R2 = lift up / down         L1 / L2 = claw open / close          */
/*      A (hold) = spin both side toggles                                     */
/*      Up arrow (hold) = spin both side toggles the other way                */
/*      B = switch arcade / tank controls (practice only, not on a field)     */
/*      Down arrow = reverse the drive: the back of the robot becomes the     */
/*                   front. Press it again to switch back.                    */
/*      Driving with the turn stick centred, the inertial keeps the robot     */
/*      straight (drive-straight assist). Right arrow switches it on / off.   */
/*      X + Y together = test-run your auton (only when NOT plugged into      */
/*                       field control). Down arrow stops it.                 */
/*                                                                            */
/*    AUTON: write your own in myAuton(), in the "YOUR AUTON" section below.  */
/*                                                                            */
/*    PICTURES: put frame0.png (and frame1.png, frame2.png ... for an         */
/*    animation) on a micro SD card in the brain. See "Brain screen".         */
/*                                                                            */
/*    Keep the robot still for 2 seconds after the program starts while the   */
/*    inertial calibrates.                                                    */
/*                                                                            */
/*    Keep the VEXcode Devices panel EMPTY and do not add "brain Brain;".     */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include <cmath>

using namespace vex;

competition Competition;
controller Controller1 = controller(primary);

// 44W tank drive: two 11W motors per side.
// Right side is reversed so positive power drives both sides forward.
motor FrontLeft  = motor(PORT3,  ratio18_1, false);
motor BackLeft   = motor(PORT11, ratio18_1, false);
motor FrontRight = motor(PORT8,  ratio18_1, true);
motor BackRight  = motor(PORT20, ratio18_1, true);
motor_group LeftDrive  = motor_group(FrontLeft, BackLeft);
motor_group RightDrive = motor_group(FrontRight, BackRight);

inertial Inertial = inertial(PORT16);

// 22W cascade lift (two 11W motors). If they fight each other, flip one true/false.
motor LiftMotorA = motor(PORT1,  ratio18_1, false);
motor LiftMotorB = motor(PORT10, ratio18_1, true);
motor_group Lift = motor_group(LiftMotorA, LiftMotorB);

digital_out Claw = digital_out(Brain.ThreeWirePort.A);

// Side toggle mechanisms: one 5.5W motor on each side of the robot.
// (5.5W motors always run at 200 RPM, so ratio18_1 is correct for them.)
// If one spins the wrong way, flip its true/false.
motor ToggleLeft  = motor(PORT2, ratio18_1, false);
motor ToggleRight = motor(PORT9, ratio18_1, true);

/*---------------------------------------------------------------------------*/
/*                             NUMBERS TO TUNE                               */
/*---------------------------------------------------------------------------*/

// ---- Driver ----
const int DEADBAND = 5;                 // joystick values below this count as 0

// ---- Drive-straight assist (driver control, arcade) ----
// While you drive with the turn stick centred, the inertial holds the heading
// the robot had, so it doesn't drift to one side. This is whether it starts
// on; the Right arrow switches it on / off while driving.
const bool   DRIVE_STRAIGHT_ASSIST = true;
const double HOLD_KP       = 1.5;   // turn power per degree off course (raise if it still drifts)
const double HOLD_MAX      = 40;    // most turn power the assist adds, percent
const int    HOLD_DELAY_MS = 250;   // wait after you stop turning before holding

// Drive and side toggles are driven by voltage: 100% = 12 V.
const double VOLTS_PER_PERCENT = 12.0 / 100.0;

// ---- Drive base ----
const double WHEEL_DIAMETER = 3.25;     // inches. MEASURE YOUR WHEELS (used by driveInches)
// Drive gearing: a 36-tooth gear on each motor turns a 60-tooth gear on the
// wheel, so the wheel turns 0.6 times for every motor turn.
// If it is the other way round (60 on the motor), swap to 60.0 / 36.0.
const double DRIVE_GEAR_RATIO = 36.0 / 60.0;
// The drivetrain is inverted: -1 flips forward/back (DRIVE_SIGN) and turning
// (TURN_SIGN). If one of them goes the wrong way, change it back to 1.
const double DRIVE_SIGN  = -1;
const double TURN_SIGN   = -1;

// ---- Lift and side toggles ----
const double LIFT_UP_SPEED   = 75;      // lift going up, percent of full speed
const double LIFT_DOWN_SPEED = 50;      // lift going down, percent of full speed
const int    TOGGLE_SPEED    = 50;      // percent. Lower = slower toggles

// ---- Brain screen pictures ----
// Put PNG or BMP pictures on a micro SD card in the brain, named frame0.png,
// frame1.png, frame2.png ... (numbers in order, no gaps). One picture shows
// as a still image; several play as an animation that loops. Make each one
// 480 x 240 pixels or smaller (the part of the screen a program can use) and
// under 512 KB. To use BMP files, change FRAME_EXT to ".bmp".
const char FRAME_PREFIX[] = "frame";
const char FRAME_EXT[]    = ".png";
const int  FRAME_MS       = 100;        // time on each frame (100 = 10 frames a second)
const int  MAX_FRAMES     = 300;

/*---------------------------------------------------------------------------*/
/*                                   State                                   */
/*---------------------------------------------------------------------------*/
bool imuReady = false;          // set at the end of pre_auton, after calibrating
bool clawClosed = false;

int nowMs() {
  return (int)Brain.Timer.time(msec);
}

int applyDeadband(int value) {
  return (std::abs(value) < DEADBAND) ? 0 : value;
}

double wrap180(double a) {
  while (a > 180) a -= 360;
  while (a < -180) a += 360;
  return a;
}

// Heading in degrees, clockwise, not wrapped.
double robotHeading() {
  return Inertial.rotation(degrees);
}

/*---------------------------------------------------------------------------*/
/*                                   Drive                                   */
/*---------------------------------------------------------------------------*/
// forward and turn (clockwise) are -100..100 percent.
void tankDrive(double forward, double turn) {
  forward = DRIVE_SIGN * forward;
  turn    = TURN_SIGN  * turn;

  double left  = forward + turn;
  double right = forward - turn;

  // Scale both sides down together if either is asked for more than 100%.
  double maxPower = std::fmax(std::fabs(left), std::fabs(right));
  if (maxPower > 100) {
    left  = left  / maxPower * 100;
    right = right / maxPower * 100;
  }

  LeftDrive.spin(fwd, left * VOLTS_PER_PERCENT, volt);
  RightDrive.spin(fwd, right * VOLTS_PER_PERCENT, volt);
}

void stopDrive() {
  LeftDrive.stop(brake);
  RightDrive.stop(brake);
}

/*---------------------------------------------------------------------------*/
/*                         Claw and side toggles                             */
/*---------------------------------------------------------------------------*/
// true = closed (grab), false = open.
void setClaw(bool closed) {
  clawClosed = closed;
  Claw.set(closed);
}

// Spin both side toggles: fwd, or reverse for the other way.
void spinToggles(directionType dir) {
  ToggleLeft.spin(dir, TOGGLE_SPEED * VOLTS_PER_PERCENT, volt);
  ToggleRight.spin(dir, TOGGLE_SPEED * VOLTS_PER_PERCENT, volt);
}

void stopToggles() {
  ToggleLeft.stop(hold);
  ToggleRight.stop(hold);
}

/*---------------------------------------------------------------------------*/
/*                         Drive-straight assist                             */
/*---------------------------------------------------------------------------*/
// Takes the arcade stick values and gives back the turn to use: the driver's
// own turn while they are turning, or a small correction back to the held
// heading while they drive with the turn stick centred.
bool   assistOn = DRIVE_STRAIGHT_ASSIST;   // the Right arrow switches it
bool   holdingHeading = false;
double heldHeading = 0;
int    holdFromMs = 0;

double straightAssist(double forward, double turn) {
  if (!assistOn || !imuReady || forward == 0 || turn != 0) {
    holdingHeading = false;
    return turn;
  }
  double now = robotHeading();
  if (!holdingHeading) {
    holdingHeading = true;
    holdFromMs = nowMs() + HOLD_DELAY_MS;   // let the robot stop turning first
  }
  if (nowMs() < holdFromMs) {
    heldHeading = now;                      // still settling: keep updating
    return 0;
  }
  double err = wrap180(heldHeading - now);
  if (std::fabs(err) > 30) {                // knocked well off course: don't fight it
    heldHeading = now;
    return 0;
  }
  double correction = HOLD_KP * err;
  if (correction > HOLD_MAX) correction = HOLD_MAX;
  if (correction < -HOLD_MAX) correction = -HOLD_MAX;
  return correction;
}

/*---------------------------------------------------------------------------*/
/*                    Helpers for your auton (optional)                      */
/*---------------------------------------------------------------------------*/
// These already handle the inverted drivetrain, and each gives up after a few
// seconds so a stuck robot can't hang the auton.

// Drive straight for a distance in inches (negative = backwards), at a speed
// in percent. Uses the motors' own position control, so it stops on the spot.
// If it goes too far or not far enough, check WHEEL_DIAMETER.
void driveInches(double inches, double speed = 50) {
  double motorDeg = inches / (M_PI * WHEEL_DIAMETER * DRIVE_GEAR_RATIO) * 360.0 * DRIVE_SIGN;
  LeftDrive.spinFor(fwd, motorDeg, degrees, speed, velocityUnits::pct, false);
  RightDrive.spinFor(fwd, motorDeg, degrees, speed, velocityUnits::pct, false);
  int end = nowMs() + 5000;
  while (!(LeftDrive.isDone() && RightDrive.isDone()) && nowMs() < end) {
    wait(10, msec);
  }
  stopDrive();
}

// Turn on the spot until the robot faces `heading` degrees, clockwise, where
// 0 is the way it faced when the auton started (90 = a right turn from there).
void turnToHeading(double heading, double maxSpeed = 40) {
  int end = nowMs() + 3000;
  while (nowMs() < end) {
    double err = wrap180(heading - robotHeading());
    if (std::fabs(err) < 1.5) break;
    double speed = std::fmin(maxSpeed, std::fmax(6.0, std::fabs(err)));
    double turn = (err > 0) ? speed : -speed;
    // Same directions as tankDrive(0, turn), with the motors' speed control.
    LeftDrive.spin(fwd, TURN_SIGN * turn, percent);
    RightDrive.spin(fwd, -TURN_SIGN * turn, percent);
    wait(10, msec);
  }
  stopDrive();
}

// Move the lift to a height in motor degrees (0 = all the way down when the
// program started). Waits until it gets there (up to 3 seconds) unless
// waitForIt is false.
void liftToDegrees(double height, bool waitForIt = true) {
  double speed = (height > LiftMotorA.position(degrees)) ? LIFT_UP_SPEED : LIFT_DOWN_SPEED;
  Lift.spinToPosition(height, degrees, speed, velocityUnits::pct, false);
  if (!waitForIt) return;
  int end = nowMs() + 3000;
  while (!Lift.isDone() && nowMs() < end) {
    wait(10, msec);
  }
}

/*---------------------------------------------------------------------------*/
/*                                YOUR AUTON                                 */
/*---------------------------------------------------------------------------*/
// Runs in the 15 second autonomous period (and in Autonomous Coding Skills).
// Write your steps inside myAuton(). Test it off the field with X + Y on the
// controller; the Down arrow stops it. For example:
//
//   driveInches(24);              // forward 24 inches (-24 = backwards)
//   driveInches(12, 30);          // forward 12 inches at 30% speed
//   turnToHeading(90);            // turn to face 90 degrees right of the start
//   liftToDegrees(500);           // lift up to 500 motor degrees
//   setClaw(false);               // open the claw (true = close)
//   spinToggles(fwd);             // spin the side toggles...
//   wait(500, msec);              // ...for half a second...
//   stopToggles();                // ...then stop them
//   tankDrive(50, 0);             // drive forward at 50% (like the sticks)...
//   wait(1000, msec);             // ...for one second...
//   stopDrive();                  // ...then stop
void myAuton() {
  // ---- write your auton here ----

}

void autonomous(void) {
  while (!imuReady) {               // inertial still calibrating? wait for it
    wait(10, msec);
  }
  Inertial.resetRotation();         // 0 degrees = the way the robot faces now
  myAuton();
  stopDrive();                      // make sure nothing keeps moving afterwards
  stopToggles();
}

/*---------------------------------------------------------------------------*/
/*                               Brain screen                                */
/*---------------------------------------------------------------------------*/
// Shows frame0.png, frame1.png ... from the SD card (an animation if there is
// more than one). With no SD card or no pictures, shows status text instead.
int  frameCount = 0;            // how many pictures are on the SD card
int  nextFrame = 0;
bool stillShown = false;        // the single picture has been drawn
bool pictureFailed = false;     // a picture wouldn't draw (too big? wrong format?)
char failedName[32] = "";

void frameName(int n, char *name, int len) {
  snprintf(name, len, "%s%d%s", FRAME_PREFIX, n, FRAME_EXT);
}

// Counts frame0, frame1 ... on the SD card, stopping at the first one missing.
int countFrames() {
  if (!Brain.SDcard.isInserted()) return 0;
  char name[32];
  int n = 0;
  while (n < MAX_FRAMES) {
    frameName(n, name, sizeof(name));
    if (!Brain.SDcard.exists(name)) break;
    n++;
  }
  return n;
}

// Draws the next picture. Returns false if it couldn't be drawn.
bool drawNextFrame() {
  char name[32];
  frameName(nextFrame, name, sizeof(name));
  if (!Brain.Screen.drawImageFromFile(name, 0, 0)) {
    snprintf(failedName, sizeof(failedName), "%s", name);
    return false;
  }
  nextFrame = (nextFrame + 1) % frameCount;
  return true;
}

// Status text, shown when there are no pictures to play.
void showStatus() {
  Brain.Screen.setFillColor(color::black);
  Brain.Screen.setPenColor(color::white);
  Brain.Screen.printAt(10, 30, true, "93601V tank drive");
  Brain.Screen.printAt(10, 60, true, "Inertial %s  heading %7.1f   ",
                       imuReady ? "ready      " : "calibrating", robotHeading());
  Brain.Screen.printAt(10, 90, true, "Lift %6.0f deg   Claw %s   ",
                       LiftMotorA.position(degrees), clawClosed ? "closed" : "open  ");
  Brain.Screen.printAt(10, 120, true, "Drive-straight assist %s ", assistOn ? "ON " : "OFF");
  if (pictureFailed) {
    Brain.Screen.printAt(10, 180, true, "Couldn't show %s on the screen:", failedName);
    Brain.Screen.printAt(10, 205, true, "use PNG/BMP, 480x240 or smaller, < 512 KB");
  } else {
    Brain.Screen.printAt(10, 180, true, "No pictures on the SD card (frame0.png...)");
  }
}

/*---------------------------------------------------------------------------*/
/*                             Pre-Autonomous                                */
/*---------------------------------------------------------------------------*/
void pre_auton(void) {
  Lift.setStopping(hold);
  Lift.setPosition(0, degrees);       // the lift must be fully down at power-on
  ToggleLeft.setStopping(hold);
  ToggleRight.setStopping(hold);
  setClaw(true);                      // closed, so it keeps hold of the preload

  Brain.Screen.clearScreen();
  Brain.Screen.printAt(10, 30, true, "Calibrating inertial... don't move!");
  Inertial.calibrate();
  while (Inertial.isCalibrating()) {
    wait(50, msec);
  }
  Brain.Screen.clearScreen();
  imuReady = true;
}

/*---------------------------------------------------------------------------*/
/*                              User Control                                 */
/*---------------------------------------------------------------------------*/
// X + Y test-run: runs your auton in its own thread, so Down can stop it.
volatile bool testAutonRunning = false;

void testAutonTask() {
  autonomous();
  testAutonRunning = false;
}

void usercontrol(void) {
  stopToggles();
  Controller1.Screen.clearLine(1);
  Controller1.Screen.setCursor(1, 1);
  Controller1.Screen.print("93601V tank drive");

  // Without a field or switch, driver control starts while the inertial is
  // still calibrating. Moving the robot then would spoil the calibration.
  while (!imuReady) {
    wait(20, msec);
  }

  bool tankMode = false;          // practice only: B switches to tank controls
  bool bWasPressed = false;
  bool shownTank = true;          // forces the first controller-screen update
  bool rightWasPressed = false;
  bool shownAssist = assistOn;
  bool reversed = false;          // Down: the back of the robot becomes the front
  bool downWasPressed = false;
  bool shownReversed = false;

  while (true) {
    // X + Y: test-run your auton. Never on a real field. Down stops it.
    if (Controller1.ButtonX.pressing() && Controller1.ButtonY.pressing() &&
        !Competition.isFieldControl() && !Competition.isCompetitionSwitch()) {
      testAutonRunning = true;
      thread autonThread(testAutonTask);
      while (testAutonRunning) {
        if (Controller1.ButtonDown.pressing()) {
          autonThread.interrupt();
          testAutonRunning = false;
        }
        wait(20, msec);
      }
      stopDrive();
      Lift.stop(hold);
      stopToggles();
      holdingHeading = false;       // grab a fresh heading after the run
      // Wait for X and Y to be let go, so one press runs it once.
      while (Controller1.ButtonX.pressing() || Controller1.ButtonY.pressing()) {
        wait(20, msec);
      }
      downWasPressed = true;        // a Down press that stopped the run doesn't reverse the drive
    }

    // Practice only: B switches between arcade and tank controls. On a field
    // (field control or competition switch) it is always arcade.
    bool onField = Competition.isFieldControl() || Competition.isCompetitionSwitch();
    bool bPressed = Controller1.ButtonB.pressing();
    if (bPressed && !bWasPressed && !onField) tankMode = !tankMode;
    bWasPressed = bPressed;
    if (onField) tankMode = false;

    // Right arrow: switch the drive-straight assist on / off (works any time).
    // One buzz = on, two buzzes = off.
    bool rightPressed = Controller1.ButtonRight.pressing();
    if (rightPressed && !rightWasPressed) {
      assistOn = !assistOn;
      holdingHeading = false;
      Controller1.rumble(assistOn ? "." : "..");
    }
    rightWasPressed = rightPressed;

    // Down arrow: reverse the drive, so the back of the robot becomes the
    // front. Only forward/back needs flipping: a right turn is the same
    // clockwise spin whichever end is the front, so the turn stick still
    // turns the new front the way you push it. Press again to switch back.
    // One long buzz = reversed, two short buzzes = normal.
    bool downPressed = Controller1.ButtonDown.pressing();
    if (downPressed && !downWasPressed) {
      reversed = !reversed;
      holdingHeading = false;
      Controller1.rumble(reversed ? "-" : "..");
    }
    downWasPressed = downPressed;

    if (reversed != shownReversed) {
      shownReversed = reversed;
      Controller1.Screen.clearLine(2);
      if (reversed) {
        Controller1.Screen.setCursor(2, 1);
        Controller1.Screen.print("REVERSED");
      }
    }

    if (tankMode != shownTank || assistOn != shownAssist) {
      shownTank = tankMode;
      shownAssist = assistOn;
      Controller1.Screen.clearLine(3);
      Controller1.Screen.setCursor(3, 1);
      Controller1.Screen.print("%s  assist %s", tankMode ? "TANK" : "ARCADE", assistOn ? "ON" : "OFF");
    }

    if (tankMode) {
      // Tank: left stick drives the left side, right stick the right side.
      holdingHeading = false;
      double left  = applyDeadband(Controller1.Axis3.position());
      double right = applyDeadband(Controller1.Axis2.position());
      if (left == 0 && right == 0) {
        stopDrive();
      } else {
        double forward = (left + right) / 2;
        if (reversed) forward = -forward;   // reversed: each stick drives the new side
        tankDrive(forward, (left - right) / 2);
      }
    } else {
      // Arcade: left stick up/down drives, right stick left/right turns.
      // straightAssist() stops the robot drifting while the turn stick is centred.
      double forward = applyDeadband(Controller1.Axis3.position());
      if (reversed) forward = -forward;
      double turn    = straightAssist(forward, applyDeadband(Controller1.Axis1.position()));
      if (forward == 0 && turn == 0) {
        stopDrive();
      } else {
        tankDrive(forward, turn);
      }
    }

    // Lift: hold R1 to go up, R2 to go down, holds position when released.
    // Uses the motors' speed control (LIFT_UP_SPEED / LIFT_DOWN_SPEED), so the
    // lift keeps its full strength but never goes faster than those speeds.
    if (Controller1.ButtonR1.pressing()) {
      Lift.spin(fwd, LIFT_UP_SPEED, percent);
    } else if (Controller1.ButtonR2.pressing()) {
      Lift.spin(reverse, LIFT_DOWN_SPEED, percent);
    } else {
      Lift.stop(hold);
    }

    // Claw: L1 opens it (let go), L2 closes it (grab).
    if (Controller1.ButtonL1.pressing()) {
      setClaw(false);
    } else if (Controller1.ButtonL2.pressing()) {
      setClaw(true);
    }

    // Side toggles: hold A to spin both. Hold the Up arrow to spin both
    // the other way.
    if (Controller1.ButtonA.pressing()) {
      spinToggles(fwd);
    } else if (Controller1.ButtonUp.pressing()) {
      spinToggles(reverse);
    } else {
      stopToggles();
    }

    wait(20, msec);
  }
}

int main() {
  Competition.autonomous(autonomous);
  Competition.drivercontrol(usercontrol);

  pre_auton();

  // The brain screen: pictures from the SD card if there are any, otherwise
  // status text. All screen drawing happens here, in one place.
  frameCount = countFrames();
  while (true) {
    if (frameCount > 0 && !pictureFailed) {
      if (!(frameCount == 1 && stillShown)) {
        if (drawNextFrame()) {
          stillShown = true;
        } else {
          pictureFailed = true;
          Brain.Screen.clearScreen();
        }
      }
      wait(FRAME_MS, msec);
    } else {
      showStatus();
      wait(100, msec);
    }
  }
}
