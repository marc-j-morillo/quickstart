package org.firstinspires.ftc.teamcode.teleop.systems;

import static org.firstinspires.ftc.teamcode.teleop.systems.utils.GlobalVars.inAuto;
import static org.firstinspires.ftc.teamcode.teleop.systems.utils.GlobalVars.isRed;
import static org.firstinspires.ftc.teamcode.teleop.systems.utils.FollowerPose.startPose;

import com.arcrobotics.ftclib.hardware.motors.Motor;
import com.arcrobotics.ftclib.hardware.motors.MotorEx;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import org.firstinspires.ftc.teamcode.teleop.systems.Shooter.Shooter;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import com.arcrobotics.ftclib.util.InterpLUT;

import com.pedropathing.follower.Follower;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.teleop.systems.utils.BatteryVoltage;
import org.firstinspires.ftc.teamcode.teleop.systems.utils.BulkReads;
import org.firstinspires.ftc.teamcode.teleop.systems.utils.FollowerPose;

import com.pedropathing.math.Pose;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.configurables.annotations.IgnoreConfigurable;

import java.util.List;

@Configurable
public class Robot {
    Shooter shooter;
    Drive drive;
    Intake intake;

    public BatteryVoltage battery;
    public double voltageMultiplier;
    public static double nominalVoltage = 14.0;
    // The voltage sensor isn't in the bulk read (each read is its own ~1-2 ms command) and battery voltage
    // changes slowly, so BatteryVoltage only reads it this often
    public static double voltageReadIntervalMs = 250;

    public static double triggerThreshold = 0.2;

    public List<LynxModule> allHubs;
    public LynxModule CtrlHub;
    public LynxModule ExpHub;

    @IgnoreConfigurable public static boolean flowerWedgeIsActive = false; // Auto only
    // Auto only: true until the first shot (the preload), so the intake stays off while the flywheel first spins up
    @IgnoreConfigurable public static boolean preloadSpinUp = true;

    //FSMs
    public static enum TransportState {
        HOME,
        INTAKE,
        OUTTAKE,
        POWER_SHOOTER,
        SHOOT
    }
    @IgnoreConfigurable public static TransportState transportState = TransportState.HOME;
    private boolean shotCancelled = false; // set by a, cleared when right trigger is released


    public Robot(HardwareMap hardwareMap) {
        transportState = TransportState.HOME;
        preloadSpinUp = true;
        battery = new BatteryVoltage(hardwareMap);
        voltageMultiplier = battery.multiplier();
        shooter = new Shooter(hardwareMap);
        drive = new Drive(hardwareMap, true);
        intake = new Intake(hardwareMap);

        // MANUAL bulk reads: one read per hub per loop, cleared at the start of each update()
        allHubs = BulkReads.enableManual(hardwareMap);
        CtrlHub = allHubs.get(0);
        ExpHub = allHubs.get(1);
    }

    private void updateVoltage() {
        voltageMultiplier = battery.multiplier(); // only re-reads the sensor every voltageReadIntervalMs
    }



    // Autos path with this follower so only one Follower/Pinpoint localizer exists
    public Follower getFollower() {
        return drive.follower;
    }

    // TELEOP UPDATE LOOP
    public void update(Gamepad gamepad1, Gamepad gamepad2) {
        BulkReads.clear(allHubs); // before any hardware read this loop
        setTransportState(gamepad1);
        updateVoltage();

        drive.update(gamepad1);
        shooter.update(voltageMultiplier, Drive.isDriving);
        intake.update(gamepad1, gamepad2);
    }

    // AUTO UPDATE LOOP
    public void update(Pose currentPose) {
        BulkReads.clear(allHubs); // before any hardware read this loop
        updateVoltage();

        // Autos pass this same follower's pose (after follower.update()), so its velocity matches the pose
        FollowerPose.update(currentPose, drive.follower.velocity());
        drive.publishDriveState(); // braking at a path end -> shoot on the move predicts the slowdown
        shooter.update(voltageMultiplier, false);

        // Automatically change from POWER_SHOOTER to SHOOT when the shooter is at the target velocity.
        // Checked after shooter.update() so it compares this loop's target and tolerance with this loop's
        // measured speed. Before shooter.update() runs the first time both are still 0, which reads as "in range".
        if (transportState == TransportState.POWER_SHOOTER && shooter.inRange()) {
            transportState = TransportState.SHOOT;
            preloadSpinUp = false; // later spin-ups run the intake as before
        }

        intake.update(flowerWedgeIsActive);
    }

    // AUTO INIT LOOP: servos only (turret aimed at the goal, hood from the LUT, gate closed, wedge), no motors.
    // Call every loop between init and start, so the first shot doesn't wait for the turret / hood to move.
    public void initUpdate(Pose currentPose) {
        BulkReads.clear(allHubs); // before any hardware read this loop
        FollowerPose.update(currentPose, drive.follower.velocity());
        shooter.updateAim(); // turret + hood only: the flywheel isn't touched
        intake.updateServos(flowerWedgeIsActive);
    }

    /** Current inputs for the controller (all are hold-to-run, nothing held = HOME):
     *      right trigger - "power up" shooter and shoot (POWER_SHOOTER, then SHOOT once in range)
     *          when powering/shooting, cannot drive
     *          a - cancel the shot (HOME) until right trigger is released
     *
     *      left trigger - intake (INTAKE)
     *
     *      b - outtake (OUTTAKE)
     */

    private void setTransportState(Gamepad gamepad1) {
        // *WasPressed() clears itself when read, so read it exactly once per loop
        boolean cancelPressed = gamepad1.aWasPressed();
        boolean shootHeld = gamepad1.right_trigger > triggerThreshold;
        boolean intakeHeld = gamepad1.left_trigger > triggerThreshold;

        if (!shootHeld) {
            shotCancelled = false;
        } else if (cancelPressed) {
            shotCancelled = true;
        }

        if (shootHeld && !shotCancelled) {
            // Automatically change from POWER_SHOOTER to SHOOT when the shooter is at the target velocity,
            // then stay in SHOOT until the trigger is released
            if (transportState == TransportState.POWER_SHOOTER && shooter.inRange()) {
                transportState = TransportState.SHOOT;
            } else if (transportState != TransportState.SHOOT) {
                transportState = TransportState.POWER_SHOOTER;
            }
        } else if (intakeHeld) {
            transportState = TransportState.INTAKE;
        } else if (gamepad1.b) {
            transportState = TransportState.OUTTAKE;
        } else {
            transportState = TransportState.HOME;
        }
    }
}