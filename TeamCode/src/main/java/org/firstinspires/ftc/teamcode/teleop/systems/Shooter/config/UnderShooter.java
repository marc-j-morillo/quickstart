package org.firstinspires.ftc.teamcode.teleop.systems.Shooter.config;

import com.bylazar.configurables.annotations.Configurable;

/**
 * UnderShooter: one full set of Shooter settings (see ShooterConfig for what each one does).
 * The Shooter uses it when Shooter.activeConfig is UNDER_SHOOTER (change it in Panels, under Shooter).
 * Edit the values live in Panels under UnderShooter -> values, then copy the ones you keep in here.
 *
 * Hardware:
 *   - 2 in wheel
 *   - 5800 rpm output
 */
@Configurable
public class UnderShooter {
    public static ShooterConfig values = new ShooterConfig();

    static {
        // -------------- Turret position --------------
        values.turretPollenXOffset = 0.0;
        values.turretPollenYOffset = 0.0;
        values.turretNectarXOffset = 0.0;
        values.turretNectarYOffset = 0.0;
        values.turretWrapBias = 10;

        // -------------- Flywheel motors --------------
        values.shooter1Inverted = true;
        values.shooter2Inverted = false; // reversed from CRShooter

        // -------------- Flywheel PIDF --------------
        values.shooterP = 0.004;
        values.shooterI = 0;
        values.shooterD = 0;
        values.kV = .00035;
        values.kS = .039;

        values.notShootingTolerance = 50;
        values.poweringTolerance = 40;
        values.shootingTolerance = 40;

        // -------------- Flywheel speed --------------
        values.velocityRounding = 10;
        values.idleVelocity = 1450;
        values.flywheelTicksPerRev = 28;

        // -------------- Shot table --------------
        // The comments are just labels: if you change a distance, update the comments to match.
        values.lutDistances = new double[]{
                0, 20, 25, 30, 35, 40, 45, 50, 55, 60, 65, 70
        };
        // 1.8x CRShooter's speeds (all scaled by 58/72)
        values.lutVelocities = new double[]{
                1531, //  0 in (empty slot, ignored) - 0
                1531, // 20 in - 1
                1547, // 25 in - 2
                1567, // 30 in - 3
                1579, // 35 in - 4
                1599, // 40 in - 5
                1619, // 45 in - 6
                1647, // 50 in - 7
                1672, // 55 in - 8
                1692, // 60 in - 9
                1720, // 65 in - 10
                1748, // 70 in - 11
        };
        values.lutHoods = new double[]{
                .7, //  0 in (empty slot, ignored) - 0
                .6, // 20 in - 1
                0.5, // 25 in - 2
                0.32, // 30 in - 3
                0.15, // 35 in - 4
                0.075, // 40 in - 5
                0.0, // 45 in - 6
                0.0, // 50 in - 7
                0.0, // 55 in - 8
                0.0, // 60 in - 9
                0.0, // 65 in - 10
                0.0, // 70 in - 11
        };

        values.useShootingKpLut = true;
        values.lutShootingKps = new double[]{
                0.004, //  0 in (empty slot, ignored) - 0
                0.004, // 20 in - 1
                0.005, // 25 in - 2
                0.006, // 30 in - 3
                0.007, // 35 in - 4
                0.0075, // 40 in - 5
                0.008, // 45 in - 6
                0.0085, // 50 in - 7
                0.009, // 55 in - 8
                0.01, // 60 in - 9
                0.012, // 65 in - 10
                0.012, // 70 in - 11
        };

        // Ball time of flight (seconds), for shoot on the move.
        // PLACEHOLDER GUESSES (copied from CRShooter): measure with slow-mo video, then fine-tune while strafing in
        // ActuallyEverythingLutTest (gamepad2 dpad left / right, a to bake) and copy the printed table in here.
        values.lutTimesOfFlight = new double[]{
                0.40, //  0 in (empty slot, ignored) - 0
                0.40, // 20 in - 1
                0.42, // 25 in - 2
                0.44, // 30 in - 3
                0.46, // 35 in - 4
                0.48, // 40 in - 5
                0.50, // 45 in - 6
                0.52, // 50 in - 7
                0.54, // 55 in - 8
                0.56, // 60 in - 9
                0.58, // 65 in - 10
                0.60, // 70 in - 11
        };

        values.velocityTrim = 0;
        values.hoodTrim = 0;
        values.timeOfFlightTrim = 0;
    }
}
