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
        values.shooterP = 0.007;
        values.shooterI = 0;
        values.shooterD = 0;
        values.kV = .0004;
        values.kS = .057;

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
                30, 35, 40, 45, 50, 55, 60, 65, 70, 75, 82.5, 90
        };
        values.lutVelocities = new double[]{
                1355, // 30 in - 0
                1367, // 35 in - 1
                1370, // 40 in - 2
                1380, // 45 in - 3
                1415, // 50 in - 4
                1440, // 55 in - 5
                1465, // 60 in - 6
                1480, // 65 in - 7
                1500, // 70 in - 8
                1520, // 75 in - 9
                1550, // 82.5 in - 10
                1680, // 90 in - 11
        };
        values.lutHoods = new double[]{
                .45, // 30 in - 0
                .45, // 35 in - 1
                .45, // 40 in - 2
                .45, // 45 in - 3
                .5, // 50 in - 4
                .55, // 55 in - 5
                .6, // 60 in - 6
                .6, // 65 in - 7
                .67, // 70 in - 8
                .72, // 75 in - 9
                .8, // 82.5 in - 10
                .85, // 90 in - 11
        };

        values.useShootingKpLut = true;
        values.lutShootingKps = new double[]{
                0.008, // 30 in - 0
                0.008, // 35 in - 1
                0.01, // 40 in - 2
                0.01, // 45 in - 3
                0.011, // 50 in - 4
                0.011, // 55 in - 5
                0.013, // 60 in - 6
                0.014, // 65 in - 7
                0.016, // 70 in - 8
                0.018, // 75 in - 9
                0.02, // 82.5 in - 10
                0.02, // 90 in - 11
        };

        // Ball time of flight (seconds), for shoot on the move.
        // PLACEHOLDER GUESSES (CRShooter's guess line, 0.40 s at 20 in + 0.02 s per 5 in): measure with slow-mo video, then fine-tune while strafing in
        // ActuallyEverythingLutTest (gamepad2 dpad left / right, a to bake) and copy the printed table in here.
        values.lutTimesOfFlight = new double[]{
                0.44, // 30 in - 0
                0.46, // 35 in - 1
                0.48, // 40 in - 2
                0.50, // 45 in - 3
                0.52, // 50 in - 4
                0.54, // 55 in - 5
                0.56, // 60 in - 6
                0.58, // 65 in - 7
                0.60, // 70 in - 8
                0.62, // 75 in - 9
                0.65, // 82.5 in - 10
                0.68, // 90 in - 11
        };

        values.velocityTrim = 0;
        values.hoodTrim = 0;
        values.timeOfFlightTrim = 0;
    }
}
