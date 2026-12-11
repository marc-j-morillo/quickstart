package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.teleop.systems.Intake;
import org.firstinspires.ftc.teamcode.teleop.systems.Shooter.Shooter;
import org.firstinspires.ftc.teamcode.teleop.systems.Shooter.TurretPollen;

/**
 * Changes settings from the gamepad, without Panels. Moves no hardware: it only sets the static values the other
 * opmodes read, so run this, stop it, then start the teleop / auto. Works in INIT and after START.
 *
 * The values last until the Robot Controller app restarts (or Reset Static Values runs), then they go back to
 * what's written in the code. Put a value you want to keep into the code.
 *
 * gamepad1:
 *   dpad left / right ...... turret center (TurretPollen.centerPosition) -/+ fine step (0.001 = 0.35 deg)
 *   left / right bumper .... turret center -/+ coarse step (0.01 = 3.5 deg)
 *   dpad up / down ......... hood offset (Shooter.defaultHoodOffset, the hood offset every Shooter starts with) +/- 0.01
 *   y / x .................. flywheel velocity offset (Shooter.defaultVelocityOffsetRpm, the rpm offset every Shooter
 *                            starts with) +/- 10 rpm
 *   a ...................... intake / transfer: setVelocity <-> setPower (Intake.useVelocity)
 */
@TeleOp(name = "Robot Settings", group = "Utility")
public class RobotSettings extends OpMode {
    public static final double turretCenterFineStep = 0.001;
    public static final double turretCenterCoarseStep = 0.01;
    public static final double hoodOffsetStep = 0.01;
    public static final double velocityOffsetStepRpm = 10;

    @Override
    public void init() {
        showSettings();
    }

    @Override
    public void init_loop() {
        updateSettings();
    }

    @Override
    public void loop() {
        updateSettings();
    }

    private void updateSettings() {
        if (gamepad1.dpadRightWasPressed()) TurretPollen.centerPosition += turretCenterFineStep;
        if (gamepad1.dpadLeftWasPressed()) TurretPollen.centerPosition -= turretCenterFineStep;
        if (gamepad1.rightBumperWasPressed()) TurretPollen.centerPosition += turretCenterCoarseStep;
        if (gamepad1.leftBumperWasPressed()) TurretPollen.centerPosition -= turretCenterCoarseStep;

        if (gamepad1.dpadUpWasPressed()) Shooter.defaultHoodOffset += hoodOffsetStep;
        if (gamepad1.dpadDownWasPressed()) Shooter.defaultHoodOffset -= hoodOffsetStep;

        if (gamepad1.yWasPressed()) Shooter.defaultVelocityOffsetRpm += velocityOffsetStepRpm;
        if (gamepad1.xWasPressed()) Shooter.defaultVelocityOffsetRpm -= velocityOffsetStepRpm;

        if (gamepad1.aWasPressed()) Intake.useVelocity = !Intake.useVelocity;

        showSettings();
    }

    private void showSettings() {
        telemetry.addData("Turret center (dpad L/R, bumpers)", "%.3f", TurretPollen.centerPosition);
        telemetry.addData("Hood offset (dpad up/down)", "%+.2f", Shooter.defaultHoodOffset);
        telemetry.addData("Velocity offset rpm (y/x)", "%+.0f", Shooter.defaultVelocityOffsetRpm);
        telemetry.addData("Intake / transfer (a)", Intake.useVelocity ? "setVelocity" : "setPower");
        telemetry.addLine();
        telemetry.addLine("Kept until the Robot Controller app restarts.");
        telemetry.update();
    }
}
