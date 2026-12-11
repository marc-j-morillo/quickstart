package org.firstinspires.ftc.teamcode.teleop;

import static org.firstinspires.ftc.teamcode.teleop.systems.utils.GlobalVars.isRed;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.teleop.systems.Intake;
import org.firstinspires.ftc.teamcode.teleop.systems.Robot;
import org.firstinspires.ftc.teamcode.teleop.systems.Shooter.Shooter;
import org.firstinspires.ftc.teamcode.teleop.systems.Shooter.ShootOnTheMove;
import org.firstinspires.ftc.teamcode.teleop.systems.Shooter.TurretPollen;
import org.firstinspires.ftc.teamcode.teleop.systems.Shooter.config.ShooterConfig;
import org.firstinspires.ftc.teamcode.teleop.systems.utils.FollowerPose;
import org.firstinspires.ftc.teamcode.teleop.systems.utils.GlobalVars;
import com.qualcomm.hardware.lynx.LynxModule;
import org.firstinspires.ftc.teamcode.teleop.systems.utils.BulkReads;
import org.firstinspires.ftc.teamcode.teleop.systems.utils.LoopTimer;
import java.util.List;

/**
 * LUT shooter test: the real Shooter class sets the turret, hood and flywheel velocity from the
 * localizer pose using its InterpLUTs (Shooter.velocityLut / Shooter.hoodAngleLut). The LUTs are
 * SafeLuts, so a distance outside the table is clamped to the nearest end instead of throwing.
 * Telemetry shows the table range and whether the current distance is clamped.
 *
 * Aim point:
 *   useCustomTarget = false -> the goal, exactly as the Shooter class computes it
 *   useCustomTarget = true  -> the fixed field point (targetX, targetY), in inches, used for turret
 *                              aim AND for the distance fed to both LUTs
 *
 * Alliance: isRedAlliance in Panels, or press x during init.
 *
 * Controls (gamepad1):
 *   left stick / right stick .... drive (field-centric, see fieldCentric) / turn
 *   right trigger ............... intake (Intake.runIntake, transfer stall check)
 *   left trigger ................ outtake (Intake.runOuttake)
 *   right bumper (hold) ......... shoot, same as CompetitionTeleop: gate opens once the flywheel is within
 *                                 +-CompetitionTeleop.gateToleranceRpm, feeds (Intake.runFeed) until released,
 *                                 rumbles while open
 *   share ....................... reset x/y to your alliance's corner (keeps heading)
 *   dpad up ..................... heading only = 90 deg, facing +y (keeps x/y)
 *   dpad right .................. x/y only = relocalizePositionX/Y (70.75, 70.75, keeps heading)
 *   dpad down ................... flywheel power on / off (the target keeps being computed, only the motor power is cut)
 *   dpad left ................... turret servos on / off (off = limp, aiming keeps running)
 *   a ........................... drivetrain on / off (off = 0 power and FLOAT, so it can be pushed by hand)
 *                                 Flywheel, turret and drivetrain all start OFF: dpad down / dpad left / a turn them on.
 *
 * gamepad2:
 *   dpad up ..................... heading only = 90 deg (same as gamepad1 dpad up)
 *   y ........................... toggle the flower wedge up / down
 *   dpad right / left ........... time of flight trim +/- tofTrimStep (shoot on the move)
 *   a ........................... bake the trim into the time-of-flight slot nearest the current distance, trim -> 0
 *   left / right bumper (hold) .. strafe left / right at tofTestStrafePower, robot-centric (needs the drivetrain on)
 *
 * Tuning time of flight (shoot on the move), active config's lutTimesOfFlight:
 *   1. Park at a table distance (e.g. 45 in) with the robot's side facing the goal, so strafing moves it
 *      sideways across the shot. Drivetrain, flywheel and turret on.
 *   2. Hold a gamepad2 bumper to strafe, and hold gamepad1 right bumper to shoot while moving.
 *   3. Balls land BEHIND the motion (toward where the robot came from): time of flight too short -> dpad right.
 *      Balls land AHEAD of the motion: too long -> dpad left. Repeat both directions until they go in.
 *   4. gamepad2 a bakes it into the slot; copy the printed table into UnderShooter (Panels edits don't persist).
 *   Check first: standing still should still score (ShootOnTheMove.enabled off/on makes no difference when still).
 *
 * Notes:
 *   - Like CompetitionTeleop, the flywheel always runs at the LUT speed for the current distance (no idle speed),
 *     with the shooting kP table while shooting.
 */
@TeleOp(name = "ActuallyEverythingLutTest", group = "TeleOp")
@Configurable
public class ActuallyEverythingLutTest extends OpMode {
    //  ------------- INTAKE (Intake subsystem: rollers, gate, flower wedge) -------------
    // Same values and behavior as the competition teleop: Intake's directIntake* / directFeed* / directOuttake*
    // powers or velocities (Intake.useVelocity), its transfer stall check, motor directions, gate and wedge positions.
    private Intake intake;
    private boolean shooting = false; // gate latched open: set once the flywheel is at speed, cleared on bumper release
    private boolean flowerWedgeIsDown = false;
    private boolean rumbling = false;

    private List<LynxModule> hubs;
    private final LoopTimer loopTimer = new LoopTimer();
    private double voltage = 0;
    private final ElapsedTime voltageTimer = new ElapsedTime();


    // ------------- DRIVETRAIN (plain mecanum, no Pedro) -------------
    private DcMotorEx leftFront, leftRear, rightFront, rightRear;

    public boolean isDriving = false;
    private boolean drivetrainEnabled = false; // gamepad1 a toggles; starts off
    public static final double stickThreshold = 0.05; // for isDriving calcs

    // Field-centric: the left stick drives relative to the driver, not the robot.
    // "Away from the driver" is this field heading (deg), same headings dpad down resets to.
    public static boolean fieldCentric = true;
    public static double redDriverHeading = 0;
    public static double blueDriverHeading = 180;


    // ------------- PINPOINT LOCALIZER -------------
    private GoBildaPinpointDriver pinpoint;
    private boolean pinpointSeeded = false;
    private final ElapsedTime pinpointTimer = new ElapsedTime();

    // EDIT THESE to match your robot (use the same numbers as your Pedro Pinpoint config).
    // Offsets are from the robot's tracking center, in inches (Pinpoint convention):
    //   X offset = how far left (+) of center the X (forward) pod sits
    //   Y offset = how far forward (+) of center the Y (strafe) pod sits
    public static final double pinpointXOffsetIn = 2.18;
    public static final double pinpointYOffsetIn = -5.76;

    // ------------- SHOOTER CLASS (turret / hood / flywheel from the LUTs) -------------
    Shooter shooter;
    VoltageSensor voltageSensor;


    // ------------- ALLIANCE -------------
    // Change in Panels, or press x during init. Copied into GlobalVars.isRed every loop.
    public static boolean isRedAlliance = true;


    // ------------- AIM TARGET -------------
    public static boolean useCustomTarget = true;
    // Default = center of the field (141.5 x 141.5 in field, so the middle is 70.75, 70.75).
    // Same frame as the localizer: inches, corner origin, 0 deg = +x, counterclockwise positive.
    public static double targetX = 60;
    public static double targetY = 83;

    // gamepad1 dpad right sets x/y here (keeps heading). Default = middle of the field.
    public static double relocalizePositionX = 70.75;
    public static double relocalizePositionY = 70.75;


    // ------------- TIME OF FLIGHT TUNING (gamepad2) -------------
    public static double tofTrimStep = 0.02;        // seconds per dpad press
    public static double tofTestStrafePower = 0.3;  // ~25-30 in/s; the correction is capped at ShootOnTheMove.maxSpeed


    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        hubs = BulkReads.enableManual(hardwareMap); // one bulk read per hub per loop
        GlobalVars.isRed = isRedAlliance;

        // ----- Intake (gate closed, wedge up) -----
        intake = new Intake(hardwareMap);

        // ----- Drivetrain (EDIT names/directions if they differ from your Pedro Constants) -----
        leftFront = hardwareMap.get(DcMotorEx.class, "frontLeft");
        leftRear = hardwareMap.get(DcMotorEx.class, "backLeft");
        rightFront = hardwareMap.get(DcMotorEx.class, "frontRight");
        rightRear = hardwareMap.get(DcMotorEx.class, "backRight");

        leftFront.setDirection(DcMotorSimple.Direction.FORWARD);
        leftRear.setDirection(DcMotorSimple.Direction.FORWARD);
        rightFront.setDirection(DcMotorSimple.Direction.REVERSE);
        rightRear.setDirection(DcMotorSimple.Direction.REVERSE);

        for (DcMotorEx m : new DcMotorEx[]{leftFront, leftRear, rightFront, rightRear}) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        setDrivetrainEnabled(false); // starts off: gamepad1 a turns it on

        // ----- Pinpoint (EDIT pod type / encoder directions to match your hardware) -----
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.setOffsets(pinpointXOffsetIn, pinpointYOffsetIn, DistanceUnit.INCH);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD);
        pinpoint.resetPosAndIMU();
        pinpointTimer.reset(); // pose is seeded 0.5s later, after the IMU recalibrates (same wait Pedro uses)

        // ----- Shooter -----
        // transportState is static, so it survives between opmode runs - start from a known state
        Robot.transportState = Robot.TransportState.HOME;

        voltageSensor = hardwareMap.voltageSensor.iterator().next();

        shooter = new Shooter(hardwareMap);
        // Start with the flywheel power and the turret servos off: dpad down / dpad left turn them on
        shooter.setFlywheelOutputEnabled(false);
        shooter.setTurretOutputEnabled(false);
    }

    @Override
    public void init_loop() {
        if (gamepad1.xWasPressed()) isRedAlliance = !isRedAlliance;
        GlobalVars.isRed = isRedAlliance;

        seedPinpointPose();
        telemetry.addData("Alliance (x to switch)", isRedAlliance ? "RED" : "BLUE");
        telemetry.addData("Pinpoint pose seeded", pinpointSeeded);
        telemetry.update();
    }

    @Override
    public void start() {}

    @Override
    public void loop() {
        BulkReads.clear(hubs); // before any hardware read this loop
        loopTimer.update();
        GlobalVars.isRed = isRedAlliance; // so a Panels change applies right away

        // ================= LOCALIZER =================
        seedPinpointPose(); // no-op once seeded

        if (gamepad1.shareWasPressed()) {
            // x/y only: keeps the current heading
            if (isRed) setFieldPose(113.520177165, 136.4, FollowerPose.botHeading);
            else setFieldPose(31.479822835, 136.4, FollowerPose.botHeading);
        }
        if (gamepad1.dpadUpWasPressed() || gamepad2.dpadUpWasPressed()) {
            // Heading only: 90 deg (facing +y) for both alliances, x/y are left alone
            setFieldPose(FollowerPose.botX, FollowerPose.botY, 90);
        }
        if (gamepad1.dpadRightWasPressed()) {
            // x/y only: the middle of the field (relocalizePositionX/Y), keeps the heading
            setFieldPose(relocalizePositionX, relocalizePositionY, FollowerPose.botHeading);
        }
        if (gamepad1.dpadDownWasPressed()) {
            // Only the flywheel motor power turns off: the target and controller keep running
            shooter.setFlywheelOutputEnabled(!shooter.isFlywheelOutputEnabled());
        }
        if (gamepad1.aWasPressed()) setDrivetrainEnabled(!drivetrainEnabled);
        if (gamepad1.dpadLeftWasPressed()) {
            // Only the turret servo signal turns off: the Shooter keeps aiming, so it's back on target when re-enabled
            shooter.setTurretOutputEnabled(!shooter.isTurretOutputEnabled());
        }

        updateLocalizer();

        // ================= DRIVETRAIN =================
        driveMecanum();

        // ================= GATE (same as CompetitionTeleop) =================
        // Right bumper held: wait until the flywheel is within +-CompetitionTeleop.gateToleranceRpm of its target,
        // then open the gate and feed until the bumper is released (latched, so the speed dip from each ball doesn't
        // close it mid-volley). inRange uses the speeds from last loop's runLutFlywheel.
        if (!gamepad1.right_bumper) shooting = false;
        else if (!shooting && shooter.inRange(CompetitionTeleop.gateToleranceRpm)) shooting = true;
        intake.setGateOpen(shooting);

        // Rumble gamepad1 the whole time the gate is open
        if (shooting && !rumbling) gamepad1.rumble(Gamepad.RUMBLE_DURATION_CONTINUOUS);
        if (!shooting && rumbling) gamepad1.stopRumble();
        rumbling = shooting;


        // ================= INTAKE =================
        if (shooting) {
            intake.runFeed();                // feed values, no stall check
        } else if (gamepad1.right_trigger > 0.1) {
            intake.runIntake();              // stops the transfer when it stalls
        } else if (gamepad1.left_trigger > 0.1) {
            intake.runOuttake();
        } else {
            intake.stopRollers();
        }


        // ================= FLOWER WEDGE =================
        if (gamepad2.yWasPressed()) flowerWedgeIsDown = !flowerWedgeIsDown;
        intake.setFlowerWedgeDown(flowerWedgeIsDown);


        // ================= TIME OF FLIGHT TUNING =================
        if (gamepad2.dpadRightWasPressed()) Shooter.config().timeOfFlightTrim += tofTrimStep;
        if (gamepad2.dpadLeftWasPressed()) Shooter.config().timeOfFlightTrim -= tofTrimStep;
        if (gamepad2.aWasPressed()) bakeTimeOfFlightTrim(ShootOnTheMove.goalDistance);


        // ================= SHOOTER (LUT) =================
        // Aim-point override: Shooter uses this for turret aim, hood angle and flywheel velocity
        Shooter.useTargetOverride = useCustomTarget;
        Shooter.targetOverrideX = targetX;
        Shooter.targetOverrideY = targetY;

        // Voltage isn't in the bulk read, so only read it every Robot.voltageReadIntervalMs
        if (voltage == 0 || voltageTimer.milliseconds() >= Robot.voltageReadIntervalMs) {
            voltage = voltageSensor.getVoltage();
            voltageTimer.reset();
        }
        double voltageMultiplier = Robot.nominalVoltage / voltage;
        // Same as CompetitionTeleop: aim every loop, flywheel always at the LUT speed (shooting kP while shooting)
        shooter.updateAim();
        shooter.runLutFlywheel(shooting, voltageMultiplier);


        // ================= TELEMETRY =================
        telemetry.addData("Distance to target (in)", Shooter.distanceFromLimelightToTagInches);
        telemetry.addData("LUT indexes", lutIndexes(Shooter.distanceFromLimelightToTagInches));
        telemetry.addData("Flywheel velocity", Shooter.shooterVelocity);
        telemetry.addData("Flywheel target", Shooter.shooterVelocityTarget);
        // Shoot on the move: push the robot by hand. Pinpoint and pose-diff should agree (field frame).
        telemetry.addData("SOTM pinpoint vel x/y/turn", String.format("%.1f / %.1f / %.0f",
                ShootOnTheMove.pinpointVelX, ShootOnTheMove.pinpointVelY, ShootOnTheMove.pinpointTurnRate));
        telemetry.addData("SOTM pose-diff vel x/y/turn", String.format("%.1f / %.1f / %.0f",
                ShootOnTheMove.poseDiffVelX, ShootOnTheMove.poseDiffVelY, ShootOnTheMove.poseDiffTurnRate));
        telemetry.addData("SOTM aim shift (deg) / dist shift (in)", String.format("%+.1f / %+.1f",
                ShootOnTheMove.aimShiftDeg, ShootOnTheMove.distanceShift));
        telemetry.addData("SOTM speed now -> at release (in/s)", String.format("%.1f -> %.1f  (%s)",
                Math.hypot(ShootOnTheMove.velX, ShootOnTheMove.velY),
                Math.hypot(ShootOnTheMove.releaseVelX, ShootOnTheMove.releaseVelY), ShootOnTheMove.motionModel));
        telemetry.addData("Time of flight (s) = LUT + trim", String.format("%.2f + %+.2f  (used: %.2f)",
                shooter.timeOfFlightLut.get(ShootOnTheMove.goalDistance), Shooter.config().timeOfFlightTrim,
                ShootOnTheMove.timeOfFlight));
        telemetry.addData("Time of flight slot (gamepad2 a bakes)", tofSlotLabel(ShootOnTheMove.goalDistance));
        telemetry.addData("lutTimesOfFlight", tofTableText());
        telemetry.addData("Turret commanded / encoder (deg)", String.format("%+.1f / %+.1f",
                TurretPollen.positionToAngle(Shooter.turretTargetPositionPollen), Shooter.turretMeasuredAnglePollen));
        telemetry.addData("Robot x / y (in) / heading (deg) (odometry)", String.format("%.1f / %.1f / %.1f",
                FollowerPose.botX, FollowerPose.botY, FollowerPose.botHeading));
        telemetry.addLine();

        telemetry.addLine("VALUES:");
        telemetry.addData("Gate open (shooting)", shooting);
        telemetry.addData("Flower wedge (gamepad2 y)", flowerWedgeIsDown ? "DOWN" : "UP");
        telemetry.addData("Intake / transfer", Intake.useVelocity ? "setVelocity" : "setPower");
        telemetry.addData("Transfer full (stall check)", intake.isTransferFull());

        telemetry.addLine("LOCALIZER:");
        telemetry.addData("Pinpoint pose seeded", pinpointSeeded);
        telemetry.addData("Alliance", isRed ? "RED" : "BLUE");
        telemetry.addData("x (in)", FollowerPose.botX);
        telemetry.addData("y (in)", FollowerPose.botY);
        telemetry.addData("heading (deg)", FollowerPose.botHeading);
        telemetry.addData("isDriving", isDriving);
        telemetry.addData("Field-centric", fieldCentric);

        double distance = Shooter.distanceFromLimelightToTagInches;

        telemetry.addLine("SHOOTER (LUT):");
        telemetry.addData("Aiming at", useCustomTarget ? "custom target" : "goal");
        telemetry.addData("Drivetrain (a)", drivetrainEnabled ? "ON" : "OFF");
        telemetry.addData("Flywheel power (dpad down)", shooter.isFlywheelOutputEnabled() ? "ON" : "OFF");
        telemetry.addData("Turret output (dpad left)", shooter.isTurretOutputEnabled() ? "ON" : "OFF");
        telemetry.addData("Turret servo target", Shooter.turretTargetPositionPollen);
        telemetry.addData("Hood target", Shooter.hoodPollenPosition);
        telemetry.addData("Hood = LUT + trim + constant", "%.3f + %.3f + %.3f",
                Shooter.lutHood, Shooter.config().hoodTrim, Shooter.hoodConstantAddition);
        telemetry.addData("In range (gate can open)", shooter.inRange(CompetitionTeleop.gateToleranceRpm));

        telemetry.addLine("LUT LIMITS:");
        telemetry.addData("Velocity LUT points", shooter.velocityLut.size());
        telemetry.addData("Velocity LUT range (in)", "%.1f to %.1f", shooter.velocityLut.minX(), shooter.velocityLut.maxX());
        telemetry.addData("Velocity LUT clamped", !shooter.velocityLut.isInRange(distance));
        telemetry.addData("Hood LUT points", shooter.hoodAngleLut.size());
        telemetry.addData("Hood LUT range (in)", "%.1f to %.1f", shooter.hoodAngleLut.minX(), shooter.hoodAngleLut.maxX());
        telemetry.addData("Hood LUT clamped", !shooter.hoodAngleLut.isInRange(distance));

        loopTimer.addTelemetry(telemetry);
        telemetry.update();
    }

    /**
     * Which two shot-table slots (array indexes in the active config, same numbers as the "- n" labels in CRShooter)
     * the distance falls between, and how far along. Uses the same slots as the velocity / hood LUTs: distance > 0
     * and present in lutDistances, lutVelocities and lutHoods.
     */
    private static String lutIndexes(double distance) {
        ShooterConfig c = Shooter.config();
        int points = Math.min(c.lutDistances.length, Math.min(c.lutVelocities.length, c.lutHoods.length));
        int below = -1, above = -1;
        for (int i = 0; i < points; i++) {
            double d = c.lutDistances[i];
            if (d <= 0) continue; // empty slot
            if (d <= distance && (below < 0 || d > c.lutDistances[below])) below = i;
            if (d >= distance && (above < 0 || d < c.lutDistances[above])) above = i;
        }
        if (below < 0 && above < 0) return "table is empty";
        if (below < 0) return String.format("below index %d (%.0f in), clamped to it", above, c.lutDistances[above]);
        if (above < 0) return String.format("past index %d (%.0f in), clamped to it", below, c.lutDistances[below]);
        double dBelow = c.lutDistances[below], dAbove = c.lutDistances[above];
        if (dAbove == dBelow) return String.format("at index %d (%.0f in)", below, dBelow);
        return String.format("%d (%.0f in) - %d (%.0f in), %.0f%% of the way",
                below, dBelow, above, dAbove, 100 * (distance - dBelow) / (dAbove - dBelow));
    }

    // ------------------------------------------------------------------
    // Time of flight tuning
    // ------------------------------------------------------------------

    /** Index of the active config's time-of-flight slot nearest the distance, or -1 if the table is empty. */
    private static int nearestTofSlot(double distance) {
        ShooterConfig c = Shooter.config();
        int points = Math.min(c.lutDistances.length, c.lutTimesOfFlight.length);
        int best = -1;
        for (int i = 0; i < points; i++) {
            if (c.lutDistances[i] <= 0) continue; // empty slot
            if (best < 0 || Math.abs(c.lutDistances[i] - distance) < Math.abs(c.lutDistances[best] - distance)) best = i;
        }
        return best;
    }

    /** Adds the trim to the nearest slot (rounded to 0.01 s) and zeroes the trim. */
    private void bakeTimeOfFlightTrim(double distance) {
        ShooterConfig c = Shooter.config();
        int slot = nearestTofSlot(distance);
        if (slot < 0) return;
        double[] times = c.lutTimesOfFlight.clone(); // new array, so the Shooter sees the change and rebuilds
        times[slot] = Math.max(0, Math.round((times[slot] + c.timeOfFlightTrim) * 100) / 100.0);
        c.lutTimesOfFlight = times;
        c.timeOfFlightTrim = 0;
    }

    private static String tofSlotLabel(double distance) {
        int slot = nearestTofSlot(distance);
        if (slot < 0) return "table is empty";
        ShooterConfig c = Shooter.config();
        return String.format("index %d (%.0f in) = %.2f s", slot, c.lutDistances[slot], c.lutTimesOfFlight[slot]);
    }

    /** The active config's table, ready to copy into UnderShooter / CRShooter. */
    private static String tofTableText() {
        StringBuilder text = new StringBuilder("{");
        double[] times = Shooter.config().lutTimesOfFlight;
        for (int i = 0; i < times.length; i++) text.append(i == 0 ? "" : ", ").append(String.format("%.2f", times[i]));
        return text.append("}").toString();
    }

    // ------------------------------------------------------------------
    // Aim point (same point Shooter aims at)
    // ------------------------------------------------------------------

    private double aimX() {
        if (useCustomTarget) return targetX;
        return Shooter.allianceGoalX();
    }

    private double aimY() {
        if (useCustomTarget) return targetY;
        return Shooter.allianceGoalY();
    }

    // ------------------------------------------------------------------
    // Localizer helpers
    // ------------------------------------------------------------------

    /**
     * Half a second after the IMU reset, tell the Pinpoint where we are in the same field frame
     * the Shooter's goal math uses (inches, origin at field corner, heading 0 = +x). Using
     * FollowerPose.startPose keeps this consistent with the rest of your code.
     */
    private void seedPinpointPose() {
        if (pinpointSeeded) return;

        if (pinpointTimer.seconds() > 0.5) {
            pinpoint.update();
            setFieldPose(
                    FollowerPose.startPose.x(),
                    FollowerPose.startPose.y(),
                    Math.toDegrees(FollowerPose.startPose.heading()));
            pinpointSeeded = true;
        }
    }

    private void setFieldPose(double xInches, double yInches, double headingDegrees) {
        pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, xInches, yInches, AngleUnit.DEGREES, headingDegrees));
    }

    /** Reads the Pinpoint and publishes the pose to the statics the Shooter uses. */
    private void updateLocalizer() {
        pinpoint.update();
        Pose2D pose = pinpoint.getPosition();

        FollowerPose.botX = pose.getX(DistanceUnit.INCH);
        FollowerPose.botY = pose.getY(DistanceUnit.INCH);
        FollowerPose.botHeading = pose.getHeading(AngleUnit.DEGREES);
        // For shoot on the move (field frame, same as Pedro's PinpointLocalizer reads it)
        FollowerPose.setVelocity(pinpoint.getVelX(DistanceUnit.INCH), pinpoint.getVelY(DistanceUnit.INCH),
                pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES));
    }

    // ------------------------------------------------------------------
    // Drivetrain
    // ------------------------------------------------------------------

    /** On: BRAKE at zero power. Off: FLOAT (driveMecanum also sends 0 power while off). */
    private void setDrivetrainEnabled(boolean enabled) {
        drivetrainEnabled = enabled;
        DcMotor.ZeroPowerBehavior behavior = enabled ? DcMotor.ZeroPowerBehavior.BRAKE : DcMotor.ZeroPowerBehavior.FLOAT;
        for (DcMotorEx m : new DcMotorEx[]{leftFront, leftRear, rightFront, rightRear}) m.setZeroPowerBehavior(behavior);
    }

    /** Mecanum drive, field-centric or robot-centric (fieldCentric). */
    private void driveMecanum() {
        double y = -gamepad1.left_stick_y;       // forward
        double x = gamepad1.left_stick_x;        // strafe
        double rx = gamepad1.right_stick_x;      // turn

        if (fieldCentric) {
            // Rotate the stick by the robot's heading relative to the driver
            double driverHeading = isRed ? redDriverHeading : blueDriverHeading;
            double relativeHeading = Math.toRadians(FollowerPose.botHeading - driverHeading);
            double rotX = x * Math.cos(-relativeHeading) - y * Math.sin(-relativeHeading);
            double rotY = x * Math.sin(-relativeHeading) + y * Math.cos(-relativeHeading);
            x = rotX;
            y = rotY;
        }
        // Time of flight test: gamepad2 bumpers strafe at a steady robot-centric power (overrides the sticks)
        if (gamepad2.left_bumper || gamepad2.right_bumper) {
            x = (gamepad2.right_bumper ? 1 : -1) * tofTestStrafePower; // + = right
            y = 0;
            rx = 0;
        }
        x *= 1.1; // counteracts imperfect strafing

        isDriving = Math.abs(gamepad1.left_stick_x) > stickThreshold
                || Math.abs(gamepad1.left_stick_y) > stickThreshold
                || Math.abs(gamepad1.right_stick_x) > stickThreshold;

        // Drivetrain off (a): 0 power and FLOAT, so the wheels roll freely and the robot can be pushed by hand
        if (!drivetrainEnabled) {
            x = 0;
            y = 0;
            rx = 0;
        }

        // Scale so no wheel power exceeds 1 while keeping the ratios
        double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);

        leftFront.setPower((y + x + rx) / denominator);
        leftRear.setPower((y - x + rx) / denominator);
        rightFront.setPower((y - x - rx) / denominator);
        rightRear.setPower((y + x - rx) / denominator);

        // For shoot on the move's braking prediction (Pedro convention: strafe + = left, turn + = counterclockwise).
        // Off = FLOAT and pushed by hand, so no prediction (velocity assumed constant).
        if (drivetrainEnabled) FollowerPose.setManualCommand(y / denominator, -x / denominator, -rx / denominator);
        else FollowerPose.setDriveState(FollowerPose.DriveState.UNKNOWN);
    }
}