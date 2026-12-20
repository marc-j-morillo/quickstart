package org.firstinspires.ftc.teamcode.teleop.systems.Shooter;

import com.arcrobotics.ftclib.hardware.motors.Motor;
import com.arcrobotics.ftclib.hardware.motors.MotorEx;
import com.arcrobotics.ftclib.hardware.motors.MotorGroup;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.configurables.annotations.IgnoreConfigurable;
import com.qualcomm.robotcore.hardware.HardwareMap;

@Configurable
public class Flywheel {
    @IgnoreConfigurable public static MotorEx shooter1, shooter2, encoderMotor;
    @IgnoreConfigurable public static MotorGroup shooter;

    // The flywheel's encoder cable is plugged into this motor's encoder port (the intake motor doesn't use its port).
    // Only the encoder is read from it: the intake motor itself is still run by Intake.
    // Intake.intakeHasEncoder must stay false while this is "intakeMotor", or the intake's velocity control would
    // use the flywheel's encoder.
    public static final String encoderMotorName = "intakeMotor";

    // Directions last applied, so a config switch (Shooter.activeConfig) re-applies them
    private boolean appliedShooter1Inverted, appliedShooter2Inverted;

    public Flywheel(HardwareMap hardwareMap) {
        shooter1 = new MotorEx(hardwareMap, "shooter1", Motor.GoBILDA.BARE);
        shooter2 = new MotorEx(hardwareMap, "shooter2", Motor.GoBILDA.BARE);
        encoderMotor = new MotorEx(hardwareMap, encoderMotorName, Motor.GoBILDA.BARE);

        shooter = new MotorGroup(shooter1, shooter2);
        applyDirections();
    }

    /** Motor directions from the active config (Shooter.config()). */
    private void applyDirections() {
        appliedShooter1Inverted = Shooter.config().shooter1Inverted;
        appliedShooter2Inverted = Shooter.config().shooter2Inverted;
        shooter1.setInverted(appliedShooter1Inverted);
        shooter2.setInverted(appliedShooter2Inverted);
    }

    public void update(double power) {
        if (Shooter.config().shooter1Inverted != appliedShooter1Inverted
                || Shooter.config().shooter2Inverted != appliedShooter2Inverted) {
            applyDirections();
        }
        shooter.set(power);
    }

    /**
     * Flywheel speed in encoder ticks/s, from the encoder on encoderMotorName's port.
     * Absolute value: the reading's sign follows the intake motor's direction setting (REVERSE), not the flywheel's,
     * and the flywheel only ever spins one way, so a flipped sign can't make the PIDF run away.
     */
    public int getVelocity() {
        return (int) Math.abs(encoderMotor.getVelocity());
    }
}
