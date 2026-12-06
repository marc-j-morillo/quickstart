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
        values.shooterP = 0.012;
        values.shooterI = 0;
        values.shooterD = 0;
        values.kV = .00037;
        values.kS = .04;

        values.notShootingTolerance = 50;
        values.poweringTolerance = 40;
        values.shootingTolerance = 40;

        // -------------- Flywheel speed --------------
        values.velocityRounding = 10;
        values.idleVelocity = 1800;
        values.flywheelTicksPerRev = 28;

        // -------------- Shot table --------------
        // The comments are just labels: if you change a distance, update the comments to match.
        values.lutDistances = new double[]{
                0, 20, 25, 30, 35, 40, 45, 50, 55, 60, 65, 70
        };
        // 1.8x CRShooter's speeds
        values.lutVelocities = new double[]{
                1800, //  0 in (empty slot, ignored) - 0
                1815, // 20 in - 1
                1840, // 25 in - 2
                1900, // 30 in - 3
                1935, // 35 in - 4
                1960, // 40 in - 5
                1980, // 45 in - 6
                1985, // 50 in - 7
                1990, // 55 in - 8
                1990, // 60 in - 9
                2000, // 65 in - 10
                2000, // 70 in - 11
        };
        values.lutHoods = new double[]{
                1, //  0 in (empty slot, ignored) - 0
                1, // 20 in - 1
                0.53, // 25 in - 2
                0.4, // 30 in - 3
                0.24, // 35 in - 4
                0.2, // 40 in - 5
                0.17, // 45 in - 6
                0.15, // 50 in - 7
                0.13, // 55 in - 8
                0.12, // 60 in - 9
                0.10, // 65 in - 10
                0.05, // 70 in - 11
        };

        values.useShootingKpLut = true;
        values.lutShootingKps = new double[]{
                0.006, //  0 in (empty slot, ignored) - 0
                0.0065, // 20 in - 1
                0.0067, // 25 in - 2
                0.0075, // 30 in - 3
                0.0077, // 35 in - 4
                0.0081, // 40 in - 5
                0.0085, // 45 in - 6
                0.0084, // 50 in - 7
                0.0085, // 55 in - 8
                0.0083, // 60 in - 9
                0.0084, // 65 in - 10
                0.0085, // 70 in - 11
        };

        values.velocityTrim = 0;
        values.hoodTrim = 0;
    }
}
