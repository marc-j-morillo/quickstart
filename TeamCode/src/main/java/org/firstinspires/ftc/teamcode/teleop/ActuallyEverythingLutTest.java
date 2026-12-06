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
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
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
 *   right trigger ............... intake (with transfer stall detection)
 *   left trigger ................ outtake
 *   a (hold) .................... open the blocker, closed otherwise (gamepad rumbles while it's open)
 *   right bumper (hold) ......... POWER_SHOOTER: flywheel to full LUT speed for the current distance
 *   share ....................... reset pose to your alliance's corner
 *   dpad left ................... reset heading only (keeps x/y)
 *   dpad down ................... toggle the turret servos on / off (off = limp, aiming keeps running)
 *   dpad up ..................... relocalize x/y to the shooting target (keeps heading): park the robot on the target first
 *
 * gamepad2:
 *   dpad up ..................... heading only: back against a wall, facing +y (heading = 90 deg)
 *   y ........................... toggle the flower wedge up / down
 *
 * Notes:
 *   - Shooter.update zeroes the flywheel P and kV terms while isDriving is true, so the flywheel
 *     only spins up when the drive sticks are released.
 *   - Without the bumper the Shooter idles the flywheel at Shooter.config().idleVelocity (that is how the real
 *     robot behaves); the bumper spins it up to the LUT speed.
 */
@TeleOp(name = "ActuallyEverythingLutTest", group = "TeleOp")
@Configurable
public class ActuallyEverythingLutTest extends OpMode {
    //  ------------- BLOCKER -------------

    public Servo blocker;

    //SERVO STATES
    public static final double blockerOpen = 0.6;
    public static final double blockerClosed = 0.85;
    public double blockerPosition = blockerClosed;

    //  ------------- FLOWER WEDGE -------------
    // Positions come from Intake (left/right WedgeUp / WedgeDown, editable in Panels). Starts up.
    private Servo flowerWedgeLeft, flowerWedgeRight;
    private boolean flowerWedgeIsDown = false;
    private boolean rumbling = false;

    //  ------------- INTAKE -------------

    public DcMotorEx transferMotor;
    public DcMotorEx intakeMotor;
    public double intakePower = dormant;
    public double transferPower = dormant;

    public static double intakeStallDraw = 7000;
    public boolean transferFull = false;
    public double loopCount = 0;
    public double transferCurrent = 0; // mA, only read for the stall check (current isn't in the bulk read)

    private List<LynxModule> hubs;
    private final LoopTimer loopTimer = new LoopTimer();
    private double voltage = 0;
    private final ElapsedTime voltageTimer = new ElapsedTime();

    // Motor directions (checked on the robot with the motors in the correct ports): intake reversed, transfer forward.
    // If the intake or transfer spins backwards on your robot, flip the matching constant.
    public static final boolean transferReversed = false;
    public static final boolean intakeReversed = true;

    //MOTOR POWERS
    public static double dormant = 0;
    public static double intaking = .8;
    public double outtaking = intaking * -1;
    public static double transferMult = 0.65;

    public double semiTransferring = intaking * transferMult;


    // ------------- DRIVETRAIN (plain mecanum, no Pedro) -------------
    private DcMotorEx leftFront, leftRear, rightFront, rightRear;

    public boolean isDriving = false;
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
    public static boolean useCustomTarget = false;
    // Default = center of the field (141.5 x 141.5 in field, so the middle is 70.75, 70.75).
    // Same frame as the localizer: inches, corner origin, 0 deg = +x, counterclockwise positive.
    public static double targetX = 57;
    public static double targetY = 51;


    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        hubs = BulkReads.enableManual(hardwareMap); // one bulk read per hub per loop
        GlobalVars.isRed = isRedAlliance;

        // ----- Blocker -----
        blocker = hardwareMap.get(Servo.class, "transferPollenBlocker");
        blocker.setDirection(Servo.Direction.FORWARD);

        // ----- Flower wedge -----
        if (Intake.flowerWedgeEnabled) {
            flowerWedgeLeft = hardwareMap.get(Servo.class, "flowerWedgeLeft");
            flowerWedgeRight = hardwareMap.get(Servo.class, "flowerWedgeRight");
            flowerWedgeRight.setDirection(Servo.Direction.REVERSE);
        }

        // ----- Intake -----
        transferMotor = hardwareMap.get(DcMotorEx.class, "transferMotor");
        transferMotor.setDirection(transferReversed ? DcMotorEx.Direction.REVERSE : DcMotorEx.Direction.FORWARD);

        transferMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        transferMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transferMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        intakeMotor = hardwareMap.get(DcMotorEx.class, "intakeMotor");
        intakeMotor.setDirection(intakeReversed ? DcMotorEx.Direction.REVERSE : DcMotorEx.Direction.FORWARD);

        intakeMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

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
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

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
            if (isRed) setFieldPose(113.520177165, 136.4, 90);
            else setFieldPose(31.479822835, 136.4, 90);
        }
        if (gamepad1.dpadLeftWasPressed()) {
            setFieldPose(FollowerPose.botX, FollowerPose.botY, isRed ? 0 : 180);
        }
        if (gamepad2.dpadUpWasPressed()) {
            // Heading only: back flat against a wall that runs along x, facing +y. x/y are left alone.
            pinpoint.setHeading(90, AngleUnit.DEGREES);
        }
        if (gamepad1.dpadDownWasPressed()) {
            // Only the turret servo signal turns off: the Shooter keeps aiming, so it's back on target when re-enabled
            shooter.setTurretOutputEnabled(!shooter.isTurretOutputEnabled());
        }
        if (gamepad1.dpadUpWasPressed()) {
            // Robot is sitting on the shooting target: snap x/y there, leave the Pinpoint heading alone
            pinpoint.setPosX(aimX(), DistanceUnit.INCH);
            pinpoint.setPosY(aimY(), DistanceUnit.INCH);

        }

        updateLocalizer();

        // ================= DRIVETRAIN =================
        driveMecanum();

        // ================= BLOCKER =================
        loopCount++;
        loopCount %= 5;
        blockerPosition = gamepad1.a ? blockerOpen : blockerClosed; // open only while a is held
        blocker.setPosition(blockerPosition);

        // Rumble gamepad1 the whole time the blocker is open
        boolean blockerIsOpen = blockerPosition == blockerOpen;
        if (blockerIsOpen && !rumbling) gamepad1.rumble(Gamepad.RUMBLE_DURATION_CONTINUOUS);
        if (!blockerIsOpen && rumbling) gamepad1.stopRumble();
        rumbling = blockerIsOpen;


        // ================= INTAKE =================
        if (Shooter.distanceFromLimelightToTagInches > 35) {
            transferMult = 0.65;
        } else if (Shooter.distanceFromLimelightToTagInches > 30) {
            transferMult = 0.57;
        } else {
            transferMult = 0.53;
        }

        outtaking = intaking * -1;
        semiTransferring = intaking * transferMult;


        if (gamepad1.right_trigger > 0.1) {
            intakePower = intaking;
            if (!transferFull){
                if (loopCount == 1) {
                    transferCurrent = transferMotor.getCurrent(CurrentUnit.MILLIAMPS);
                    if (transferCurrent > intakeStallDraw) {
                        transferPower = 0;
                        transferFull = true;
                    } else {
                        transferPower = semiTransferring;
                    }
                } else {
                    transferPower = semiTransferring;
                }
            } else {
                transferPower = 0;
            }
        } else if (gamepad1.left_trigger > 0.1) {
            transferPower = outtaking;
            intakePower = outtaking;
            transferFull = false;
        } else {
            intakePower = 0;
            transferPower = 0;
            transferFull = false;
        }

        transferMotor.setPower(transferPower);
        intakeMotor.setPower(intakePower);


        // ================= FLOWER WEDGE =================
        if (gamepad2.yWasPressed()) flowerWedgeIsDown = !flowerWedgeIsDown;
        if (Intake.flowerWedgeEnabled) {
            Intake.setFlowerWedge(flowerWedgeLeft, flowerWedgeRight, flowerWedgeIsDown);
        }


        // ================= SHOOTER (LUT) =================
        // Aim-point override: Shooter uses this for turret aim, hood angle and flywheel velocity
        Shooter.useTargetOverride = useCustomTarget;
        Shooter.targetOverrideX = targetX;
        Shooter.targetOverrideY = targetY;

        // Shooter's flywheel target comes from Robot.transportState: hold right bumper for a full-speed shot
        Robot.transportState = gamepad1.right_bumper
                ? Robot.TransportState.POWER_SHOOTER
                : Robot.TransportState.HOME;

        // Voltage isn't in the bulk read, so only read it every Robot.voltageReadIntervalMs
        if (voltage == 0 || voltageTimer.milliseconds() >= Robot.voltageReadIntervalMs) {
            voltage = voltageSensor.getVoltage();
            voltageTimer.reset();
        }
        double voltageMultiplier = Robot.nominalVoltage / voltage;
        shooter.update(voltageMultiplier, isDriving);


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
        telemetry.addData("Turret commanded / encoder (deg)", String.format("%+.1f / %+.1f",
                TurretPollen.positionToAngle(Shooter.turretTargetPositionPollen), Shooter.turretMeasuredAnglePollen));
        telemetry.addData("Robot x / y (in) / heading (deg) (odometry)", String.format("%.1f / %.1f / %.1f",
                FollowerPose.botX, FollowerPose.botY, FollowerPose.botHeading));
        telemetry.addLine();

        telemetry.addLine("VALUES:");
        telemetry.addData("Blocker position: ", blockerPosition);
        telemetry.addData("Flower wedge (gamepad2 y)", flowerWedgeIsDown ? "DOWN" : "UP");
        telemetry.addData("Blocker is open (t/f): ", blockerPosition == blockerOpen);
        telemetry.addData("Transfer power: ", transferPower);
        telemetry.addData("Transfer current (last stall check, mA): ", transferCurrent);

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
        telemetry.addData("Transport state", Robot.transportState);
        telemetry.addData("Aiming at", useCustomTarget ? "custom target" : "goal");
        telemetry.addData("Turret output (dpad down)", shooter.isTurretOutputEnabled() ? "ON" : "OFF");
        telemetry.addData("Turret servo target", Shooter.turretTargetPositionPollen);
        telemetry.addData("Hood target", Shooter.hoodPollenPosition);
        telemetry.addData("Hood = LUT + trim + constant", "%.3f + %.3f + %.3f",
                Shooter.lutHood, Shooter.config().hoodTrim, Shooter.hoodConstantAddition);
        telemetry.addData("In range (ready to fire)", shooter.inRange());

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
        x *= 1.1; // counteracts imperfect strafing

        isDriving = Math.abs(gamepad1.left_stick_x) > stickThreshold
                || Math.abs(gamepad1.left_stick_y) > stickThreshold
                || Math.abs(gamepad1.right_stick_x) > stickThreshold;

        // Scale so no wheel power exceeds 1 while keeping the ratios
        double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);

        leftFront.setPower((y + x + rx) / denominator);
        leftRear.setPower((y - x + rx) / denominator);
        rightFront.setPower((y - x - rx) / denominator);
        rightRear.setPower((y + x - rx) / denominator);
    }
}