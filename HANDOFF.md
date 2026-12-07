# Switching devices: start here

This repo is how the team moves work between computers. Everything you need is
in GitHub, so any computer can pick up where the last one stopped. No zip files,
no copying code by hand.

## Every time

**When you sit down at a computer**, get the latest code first:

```bash
./scripts/sync.sh
```

**When you finish**, update "Where we're up to" below, then save everything to
GitHub with a short note about what you did:

```bash
./scripts/sync.sh "tuned TankComp turn speed"
```

`sync.sh` does four things: makes each `.cpp` match its `.v5cpp`, commits your
changes, pulls everyone else's on top, and pushes. If two people changed the
same lines it stops and tells you what to do; nothing gets lost.

Run these from the repo folder: in VS Code, open **Terminal → New Terminal**.

## First time on a new computer

**Mac:** open Terminal and paste this one line. It installs git, the GitHub
tool, VS Code and the VEX extension, signs you in to GitHub, and puts the repo
in `~/Robotics/93601V-repo`. It is safe to run again later to update everything.

```bash
curl -fsSL https://raw.githubusercontent.com/LincFPV/93601V-repo/main/scripts/setup-mac.sh | bash
```

**Windows:**

1. Install [Git for Windows](https://git-scm.com/download/win) (pick the
   defaults; it includes *Git Bash*), [Python](https://www.python.org/downloads/)
   (tick "Add python.exe to PATH") and [VS Code](https://code.visualstudio.com/).
2. In VS Code, install the **VEX Robotics** extension (VS Code also offers it
   when you open the repo, because `.vscode/extensions.json` recommends it).
3. In VS Code press **Ctrl+Shift+P → Git: Clone**, paste
   `https://github.com/LincFPV/93601V-repo.git`, and sign in to GitHub when asked.
4. Use the sync script from a *Git Bash* terminal (VS Code: Terminal → New
   Terminal → the **+** dropdown → Git Bash).

## Editing the code

Every program is kept twice: `Name.cpp` (plain C++, edit this in VS Code or read
it on GitHub) and `Name.v5cpp` (the same code as a VEXcode V5 project, open this
in VEXcode to download to the robot).

- Edit either one. `sync.sh` copies your change into the other.
- To check them without saving: `python3 scripts/v5cpp_sync.py --check`

### Downloading to the robot

**From VS Code (TankComp):** the repo folder is a VEX VS Code project. Open the
repo folder in VS Code, plug in the brain or controller, then use the VEX
buttons at the bottom of the window (or the VEX icon in the left bar): **Build**,
then **Download**. It goes to slot 1 as "TankComp".
- Edit `TankComp.cpp` in the main folder. `src/main.cpp` creates the brain and
  then includes it (VEXcode does the same by itself), so VS Code and VEXcode
  always build exactly the same program.
- The first time, the VEX extension may download its SDK and compiler; let it.

**From VEXcode V5:** open `TankComp.v5cpp` (or `TankDrive.v5cpp` for driver
practice only) and download as usual.
- In VEXcode, keep the **Devices panel empty** and never add `brain Brain;`.
  Every device is declared in the code; doing either gives "redefinition" errors.

## Using Claude on another computer

Open this repo folder in Claude Code (desktop app: choose the folder; terminal:
`cd ~/Robotics/93601V-repo` then `claude`). Claude reads `CLAUDE.md`, which
points it here, so it starts with the full picture. Ask it to
"update HANDOFF.md and sync" when you're done.

## Where we're up to

Newest entry first. Add a line whenever something changes or gets tested.

- **7 Dec 2026:** Down arrow reverses the drive in `TankComp` and `TankDrive`:
  the back of the robot becomes the front (forward/back swap, and steering
  swaps with them so turning still goes the way you push). Press again to
  switch back; one long buzz = reversed, two short = normal, and the
  controller's second line shows REVERSED. Works on a field too. Down still
  stops an X + Y test-run without reversing. Checked with a test program
  (normal, reversed, tank, assist); not tried on the robot yet.
- **6 Dec 2026:** Drive-straight assist: `HOLD_MAX` raised from 20 to 40 (the
  most turn power it can add). In the simulator this only matters when the
  robot pulls very hard to one side; for a tighter hold in general, raise
  `HOLD_KP` (3.0 halved the drift with no wobble).
- **6 Dec 2026:** All autons removed from `TankComp` (routines, selector,
  odometry). Write your own in `myAuton()`; helpers `driveInches`,
  `turnToHeading` and `liftToDegrees` handle the inverted drivetrain. X + Y
  test-runs it off the field, Down stops it. The brain screen plays
  frame0.png, frame1.png ... from the SD card (a still picture or a looping
  animation), or shows status text without one. Driver control unchanged
  (checked in the simulator). `TankDrive`'s placeholder auton removed too.
- **28 Nov 2026:** Driver-control lift slowed: 75% speed going up, 50% going
  down (`LIFT_UP_SPEED`, `LIFT_DOWN_SPEED`), using the motors' speed control
  instead of full voltage. Published `TankComp.v5cpp` as the GitHub release
  "larry please flash this".
- **27 Nov 2026:** Claw buttons swapped: L1 opens, L2 closes. Driver-control
  lift confirmed on voltage at the maximum 12 V (`LIFT_VOLTS`). The auton lift
  in `TankComp` still uses the motor's speed control at 100% (`LIFT_SPEED`).
- **27 Nov 2026:** Drive-straight assist in `TankComp` and `TankDrive`: while
  driving in arcade with the turn stick centred, the inertial holds the heading
  so the robot doesn't drift to one side. Simulated on a robot with a 6% weaker
  left side: drift over 4 s of straight driving went from 18 degrees to 2.4.
  The Right arrow switches it on / off while driving (one buzz = on, two =
  off; the controller's third line shows it). `DRIVE_STRAIGHT_ASSIST` sets
  whether it starts on. Raise `HOLD_KP` (to about
  2.5) if it still drifts. `TankDrive` now calibrates the inertial at start-up
  (keep the robot still for 2 seconds).
- **27 Nov 2026:** Auton fixes from 26 Nov reverted (back to the version after
  the memory error fix). Drivetrain inverted in `TankComp` and `TankDrive`
  (`DRIVE_SIGN` and `TURN_SIGN` are -1, for driver control and the autons).
  New controls: R1/R2 lift up/down, L1 claw close, L2 claw open, hold A for the
  side toggles (hold Up to reverse them). For practice, B switches to tank
  controls (left stick = left side, right stick = right side); always arcade
  on a field.
- **26 Nov 2026:** Fixed "memory permission error 0380619C" on the brain when
  downloading from VS Code. The brain object was created after the claw (which
  uses `Brain.ThreeWirePort.A`), because it was in a separate file. It is now
  created at the top of `src/main.cpp`, before `TankComp.cpp` is included.
  Checked in the built program: the brain is now set up first.
- **26 Nov 2026:** The repo is now a VEX VS Code project for TankComp
  (`makefile`, `vex/`, `include/vex.h`, `src/`, `.vscode/vex_project_settings.json`).
  Built with the VEX toolchain: same program size as the VEXcode build, no errors.
- **26 Nov 2026:** Both tank programs built with VEXcode's own compiler: no
  errors or warnings. VS Code's red underlines were it not finding `vex.h`;
  the VEX extension sets that up itself once the repo is a VEX project (it
  writes `.vscode/c_cpp_properties.json` on each computer; don't hand-edit it,
  a wrong format stops downloads with "Cannot read properties of undefined").
- **26 Nov 2026:** Side toggles slowed to 50% (`TOGGLE_SPEED`). Cleaned up
  `main`: old robot and X-drive code moved to the `deprecated` branch. Added
  `.github/copilot-instructions.md` so GitHub Copilot in VS Code knows the project.
- **25 Nov 2026:** Added this handoff setup (`HANDOFF.md`, `CLAUDE.md`,
  `scripts/`). VS Code and the VEX extension are set up on Lincoln's Mac.
- **24 Nov 2026:** Tank drive moved to new ports (drive 3, 11, 8, 20; inertial
  16; lift 1 and 10; side toggles 2 and 9) and to voltage control. Auton
  minimum powers raised to `MIN_MOVE` 20, `MIN_TURN` 15; retune on the robot.
- **19 Nov 2026:** Robot changed from X-drive to a 44W tank drive.

### The current robot

Tank drive. Use **`TankDrive.v5cpp`** for driver practice and
**`TankComp.v5cpp`** for matches and skills. Ports are in the header at the top
of each file and in `README.md`.

### Not done yet

- [ ] Write the auton in `myAuton()` in `TankComp.cpp` (helpers and examples
      are right above it) and test it with X + Y on the controller.
- [ ] Measure the wheel diameter (`WHEEL_DIAMETER`) so `driveInches` is accurate.
- [ ] Optional: put pictures on a micro SD card for the brain screen
      (frame0.png, frame1.png ...; 480 x 240 or smaller, under 512 KB each).
- [ ] Nothing else. Old code (X-drive and the earlier robot) is archived on the
      `deprecated` branch if it's ever needed again.
