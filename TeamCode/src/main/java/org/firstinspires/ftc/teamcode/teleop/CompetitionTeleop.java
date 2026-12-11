package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.teleop.systems.Drive;
import org.firstinspires.ftc.teamcode.teleop.systems.Intake;
import org.firstinspires.ftc.teamcode.teleop.systems.Shooter.Shooter;
import org.firstinspires.ftc.teamcode.teleop.systems.Shooter.LimelightAim;
import org.firstinspires.ftc.teamcode.teleop.systems.Shooter.ShootOnTheMove;
import org.firstinspires.ftc.teamcode.teleop.systems.utils.BatteryVoltage;
import org.firstinspires.ftc.teamcode.teleop.systems.utils.BulkReads;
import org.firstinspires.ftc.teamcode.teleop.systems.utils.FollowerPose;
import org.firstinspires.ftc.teamcode.teleop.systems.utils.GlobalVars;
import org.firstinspires.ftc.teamcode.teleop.systems.utils.GoalTargets;

import java.util.List;

/**
 * Competition teleop. RedTeleop and BlueTeleop only pick the alliance.
 *
 * Subsystems:
 *   Drive ..... Pedro follower: field-centric driving + Pinpoint localization (pedro/Constants). Starts at the
 *               pose the auto ended at, or the middle of the field at 0 deg if no auto ran.
 *   Intake .... intake / transfer rollers, gate, flower wedge
 *   Shooter ... turret + hood aimed from the LUTs at the GoalTargets point for the current side; flywheel always at
 *               the LUT speed for the current distance (plus the rpm offset), so it's ready to shoot.
 *               Inside a LimelightAim zone with the tag in view, the turret angle and LUT distance come from the
 *               Limelight instead of odometry ("Aim" line in telemetry)
 *
 * States (picked from gamepad1 every loop):
 *   SHOOTING .. right bumper held and the flywheel has reached its target (+-gateToleranceRpm): gate open,
 *               Intake.runFeed (no transfer stall check), flywheel P from the shooting kP table
 *               (Shooter.config().lutShootingKps) if useShootingKpLut. Stays SHOOTING until the bumper is released,
 *               even when the flywheel slows as balls go through.
 *   INTAKING .. right trigger (not shooting, including bumper held while the flywheel is still getting to speed):
 *               Intake.runIntake (stops the transfer when it stalls), flywheel P = shooterP
 *   IDLING .... anything else (just driving): left trigger outtakes, flywheel P = shooterP
 *
 * gamepad1 (driver):
 *   left stick / right stick .... drive (field-centric) / turn
 *   right trigger ............... intake
 *   left trigger ................ outtake
 *   right bumper (hold) ......... shoot: gate opens once the flywheel is at speed, feeds until released (rumbles while open)
 *   x / b ....................... aim at the LEFT / RIGHT goal point (also works during init)
 *   dpad down ................... reset heading only (keeps x/y)
 *   dpad up ..................... relocalize x/y to the current goal point (keeps heading)
 *
 * gamepad2 (operator), also works during init:
 *   start ....................... relocalize to the GoalTargets relocalize pose (configurable, blue mirrored)
 *   right bumper / left bumper .. flywheel offset +10 / -10 rpm
 *   right trigger / left trigger  hood offset +0.01 / -0.01 (servo position, added to the LUT hood)
 *   dpad right / dpad left ...... turret offset 3 degrees right / left
 *   dpad up ..................... heading only: back against a wall, facing +y (heading = 90 deg)
 *   a ........................... reset the offsets (turret to 0, rpm and hood to the Robot Settings defaults)
 *   y ........................... toggle the flower wedge up / down (positions: Intake left/right WedgeUp / WedgeDown)
 *
 * Loop time: manual bulk reads (one read per hub per loop), battery voltage read every
 * Robot.voltageReadIntervalMs, transfer current read every few loops and only while intaking, rumble only
 * sent when it changes, and telemetry built only when it is sent (no FTC Dashboard telemetry).
 */
public abstract class CompetitionTeleop extends OpMode {
    /** true for RedTeleop, false for BlueTeleop. */
    protected abstract boolean isRedAlliance();

    public enum State { INTAKING, IDLING, SHOOTING }
    private State state = State.IDLING;

    // ------------- DRIVER ADJUSTMENTS -------------
    public static final double turretOffsetStepDeg = 3;
    public static final double rpmOffsetStep = 10;
    public static final double hoodOffsetStep = 0.01;
    public static final double wallHeadingDeg = 90; // gamepad2 dpad up: back against a wall, facing +y
    public static final double triggerThreshold = 0.1;
    // Gate opens when the flywheel is within +- this of its target. Motor rpm: 30 rpm = 14 ticks/s (28 ticks per rev).
    public static final double gateToleranceRpm = 30;

    // ------------- SUBSYSTEMS -------------
    private List<LynxModule> hubs;
    private Drive drive;
    private Intake intake;
    private Shooter shooter;
    private BatteryVoltage battery;

    private boolean rumbling = false;
    private boolean shooting = false; // gate latched open: set once the flywheel is at speed, cleared on bumper release
    private boolean flowerWedgeDown = false;
    // gamepad2 triggers are analog (no WasPressed), so track presses here: one step per pull
    private boolean hoodUpHeld = false, hoodDownHeld = false;

    @Override
    public void init() {
        // Teleop goal points (red, blue mirrors them). Set every init, because autos change these statics
        // (e.g. RedSolo2Flower sets redRightY / redLeftY) and statics keep their value into the next opmode.
        GoalTargets.redRightX = 60;
        GoalTargets.redRightY = 58;
        GoalTargets.redLeftX = 58;
        GoalTargets.redLeftY = 85;
        GoalTargets.resetGoalTargets();

        hubs = BulkReads.enableManual(hardwareMap); // one bulk read per hub per loop
        GlobalVars.isRed = isRedAlliance();
        GlobalVars.inAuto = false;
        Shooter.useTargetOverride = false;

        drive = new Drive(hardwareMap, true, true);
        intake = new Intake(hardwareMap);   // gate closed, wedge up
        shooter = new Shooter(hardwareMap); // also resets the offsets and the side to RIGHT
        battery = new BatteryVoltage(hardwareMap);

        // Items are added once and their values are only computed when telemetry is actually sent
        telemetry.setAutoClear(false);
        telemetry.addData("Side", () -> GoalTargets.leftSide ? "LEFT" : "RIGHT");
        telemetry.addData("Robot x / y (in) / heading (deg)", () -> String.format("%.1f / %.1f / %.1f",
                FollowerPose.botX, FollowerPose.botY, FollowerPose.botHeading));
        telemetry.addData("Turret offset (deg)", () -> String.format("%+.0f", Shooter.turretAngleOffset));
        telemetry.addData("RPM offset", () -> String.format("%+.0f", Shooter.velocityOffsetRpm));
        telemetry.addData("Hood offset / hood position", () -> String.format("%+.2f / %.2f",
                Shooter.hoodOffset, Shooter.hoodPollenPosition));
        telemetry.addData("SOTM vel x/y (in/s) turn (deg/s)", () -> String.format("%.1f / %.1f / %.0f %s",
                ShootOnTheMove.velX, ShootOnTheMove.velY, ShootOnTheMove.turnRate,
                ShootOnTheMove.usingPinpoint ? "pinpoint" : "pose diff"));
        telemetry.addData("SOTM aim shift (deg) / dist shift (in)", () -> String.format("%+.1f / %+.1f",
                ShootOnTheMove.aimShiftDeg, ShootOnTheMove.distanceShift));
        telemetry.addData("Aim", () -> LimelightAim.active ? "LIMELIGHT" : "odometry (" + LimelightAim.status + ")");
        // The gate tolerance is in rpm and the speeds in ticks/s, so also show the error in rpm to compare with it
        telemetry.addData("Flywheel target / actual (ticks/s), error (rpm)", () -> String.format("%.0f / %.0f, %+.0f rpm %s",
                Shooter.shooterVelocityTarget, Shooter.shooterVelocity,
                (Shooter.shooterVelocity - Shooter.shooterVelocityTarget) / Shooter.rpmToTicksPerSecond(1),
                shooter.inRange(gateToleranceRpm) ? "IN RANGE" : ""));
        telemetry.addData("Distance to target (in)",() -> String.format("%.1f", Shooter.distanceFromLimelightToTagInches));
        telemetry.update();
    }

    @Override
    public void init_loop() {
        updateControls();
        telemetry.update();
        drive.setPose(FollowerPose.botX, FollowerPose.botY, FollowerPose.botHeading);
    }

    @Override
    public void loop() {
        BulkReads.clear(hubs); // before any hardware read this loop

        // ================= DRIVER BUTTONS + OPERATOR =================
        if (gamepad1.dpadDownWasPressed()) drive.resetHeading();
        // Robot is sitting on the goal point: snap x/y there, leave the heading alone
        if (gamepad1.dpadUpWasPressed()) drive.setPosition(GoalTargets.goalX(), GoalTargets.goalY());
        updateControls();

        // ================= DRIVE (also updates the pose the Shooter aims from) =================
        drive.drive(gamepad1);

        // ================= GATE =================
        // Right bumper held: wait until the flywheel is within +-gateToleranceRpm of its target, then open the gate
        // and keep shooting until the bumper is released. Latched, so the speed dip from each ball leaving doesn't
        // close the gate mid-volley. shooter.inRange uses the speeds from last loop's runLutFlywheel.
        if (!gamepad1.right_bumper) shooting = false;
        else if (!shooting && shooter.inRange(gateToleranceRpm)) shooting = true;
        boolean gateOpen = shooting;
        intake.setGateOpen(gateOpen);
        rumbleWhile(gateOpen);

        // ================= SHOOTING SIDE =================
        // Automatically change the target based on which side the robot is on
        // Different values (70 +- 2) for a buffer
        if (FollowerPose.botY < 68) {
            GoalTargets.leftSide = false;
        } else if (FollowerPose.botY > 72) {
            GoalTargets.leftSide = true;
        }

        // ================= STATE =================
        boolean rightTrigger = gamepad1.right_trigger > triggerThreshold;
        if (shooting) state = State.SHOOTING;
        else if (rightTrigger) state = State.INTAKING;
        else state = State.IDLING;

        switch (state) {
            case SHOOTING:
                intake.runFeed();
                break;
            case INTAKING:
                intake.runIntake();
                break;
            case IDLING:
            default:
                if (gamepad1.left_trigger > triggerThreshold) intake.runOuttake();
                else intake.stopRollers();
                break;
        }
        intake.setFlowerWedgeDown(flowerWedgeDown);

        // ================= SHOOTER =================
        shooter.updateAim(); // turret, hood and the LUT lookups, in every state
        shooter.runLutFlywheel(state == State.SHOOTING, battery.multiplier());

        telemetry.update(); // only actually sends every transmission interval
    }

    // ------------------------------------------------------------------
    // Controls that also work during init
    // ------------------------------------------------------------------

    /**
     * Every gamepad input this teleop reads, including the ones read inside subsystems. Only Drive.drive(gamepad1)
     * reads a gamepad itself; Intake / Shooter / BatteryVoltage don't. Drive.update(gamepad) and
     * Intake.update(gamepad1, gamepad2) also read buttons but are only used by Robot (autos), not here.
     * [init] = in updateControls(), so it also works during init. [run] = only after START.
     * Relocalize poses below are red; blue mirrors them (x -> 141.5 - x, heading -> 180 - heading).
     *
     * gamepad1 (driver):
     *   left stick x / y ..... [run]  drive, field-centric (Drive.drive)
     *   right stick x ........ [run]  turn (Drive.drive)
     *   right trigger ........ [run]  intake (> triggerThreshold, INTAKING)
     *   left trigger ......... [run]  outtake, only while IDLING (> triggerThreshold)
     *   right bumper (hold) .. [run]  shoot: gate opens once the flywheel is in range, feeds until released
     *   left bumper .......... [init] toggle the flower wedge up / down (same as gamepad2 y)
     *   dpad up .............. [run]  set x/y to the current goal point (GoalTargets.goalX/goalY), keeps heading
     *   dpad down ............ [run]  reset heading to the driver heading (red 0, blue 180), keeps x/y
     *   x .................... [init] relocalize to the left corner pose (7, 135.5, 0 deg)
     *   b .................... [init] relocalize to the right corner pose (7, 6, 0 deg)
     *   back ................. [init] relocalize to the on-goal pose (40.25, 70.75, 0 deg)
     *   start ................ [init] relocalize to the relocalize pose (7, 70.75, 0 deg) (same as gamepad2 start)
     *   rumble (output) ...... continuous while the gate is open (rumbleWhile)
     *   unused: a, y, dpad left / right, right stick y, left / right stick buttons
     *
     * gamepad2 (operator):
     *   right bumper ......... [init] flywheel offset +rpmOffsetStep (10 rpm)
     *   left bumper .......... [init] flywheel offset -rpmOffsetStep (10 rpm)
     *   right trigger ........ [init] hood offset +hoodOffsetStep (0.01), one step per pull (past 0.5, release below 0.3)
     *   left trigger ......... [init] hood offset -hoodOffsetStep (0.01), one step per pull
     *   dpad right ........... [init] turret offset turretOffsetStepDeg (3 deg) right
     *   dpad left ............ [init] turret offset turretOffsetStepDeg (3 deg) left
     *   dpad up .............. [init] heading only = wallHeadingDeg (90 deg, back against a wall facing +y)
     *   a .................... [init] reset turret offset to 0, rpm / hood offsets to Shooter.defaultVelocityOffsetRpm / defaultHoodOffset
     *   y .................... [init] toggle the flower wedge up / down (same as gamepad1 left bumper)
     *   start ................ [init] relocalize to the relocalize pose (same as gamepad1 start)
     *   unused: b, x, back, dpad down, both sticks, stick buttons
     */
    private void updateControls() {
        // ----- relocalization -----
        if (gamepad2.startWasPressed() || gamepad1.startWasPressed()) drive.relocalize();
        if (gamepad2.dpadUpWasPressed()) drive.setHeading(wallHeadingDeg); // field heading, same for both alliances

        if (gamepad1.xWasPressed()) drive.relocalizeLeftCorner();
        if (gamepad1.bWasPressed()) drive.relocalizeRightCorner();
        if (gamepad1.backWasPressed()) drive.relocalizeOnGoal();

        // ----- gamepad2: offsets -----
        if (gamepad2.rightBumperWasPressed()) Shooter.velocityOffsetRpm += rpmOffsetStep;
        if (gamepad2.leftBumperWasPressed()) Shooter.velocityOffsetRpm -= rpmOffsetStep;
        if (triggerPulled(gamepad2.right_trigger, hoodUpHeld)) Shooter.hoodOffset += hoodOffsetStep;
        if (triggerPulled(gamepad2.left_trigger, hoodDownHeld)) Shooter.hoodOffset -= hoodOffsetStep;
        hoodUpHeld = triggerHeld(gamepad2.right_trigger, hoodUpHeld);
        hoodDownHeld = triggerHeld(gamepad2.left_trigger, hoodDownHeld);
        // Turret angles are counterclockwise positive, so right is negative
        if (gamepad2.dpadRightWasPressed()) Shooter.turretAngleOffset -= turretOffsetStepDeg;
        if (gamepad2.dpadLeftWasPressed()) Shooter.turretAngleOffset += turretOffsetStepDeg;
        if (gamepad2.aWasPressed()) {
            Shooter.turretAngleOffset = 0;
            Shooter.velocityOffsetRpm = Shooter.defaultVelocityOffsetRpm;
            Shooter.hoodOffset = Shooter.defaultHoodOffset;
        }

        // ----- gamepad2: flower wedge (the servos are set in loop()) -----
        if (gamepad2.yWasPressed() || gamepad1.leftBumperWasPressed()) flowerWedgeDown = !flowerWedgeDown;
    }

    /**
     * Trigger as a button: held past 0.5, released below 0.3. The gap stops a trigger resting near one value from
     * counting as many presses.
     */
    private static boolean triggerHeld(double trigger, boolean wasHeld) {
        return wasHeld ? trigger > 0.3 : trigger > 0.5;
    }

    /** True on the loop the trigger becomes held (one step per pull). */
    private static boolean triggerPulled(double trigger, boolean wasHeld) {
        return !wasHeld && triggerHeld(trigger, false);
    }

    /** Rumbles gamepad1 the whole time `on` is true, only sending a command when it changes. */
    private void rumbleWhile(boolean on) {
        if (on == rumbling) return;
        if (on) gamepad1.rumble(Gamepad.RUMBLE_DURATION_CONTINUOUS);
        else gamepad1.stopRumble();
        rumbling = on;
    }
}
