package org.firstinspires.ftc.teamcode.teleop.systems.Shooter;

import static org.firstinspires.ftc.teamcode.teleop.systems.utils.GlobalVars.inAuto;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.configurables.annotations.IgnoreConfigurable;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.teleop.systems.utils.FollowerPose;

/**
 * Shoot on the move: corrects the turret aim (and a little of the flywheel speed / hood) for the robot moving,
 * e.g. while it gets pushed. The Shooter runs this every updateAim(), so every opmode that uses the Shooter gets it.
 *
 * Two effects are corrected:
 *  1. Lag ("lead"). The turret reaches its target a bit late (output smoothing + servo + loop time), so the aim is
 *     computed for the pose the robot will be at leadSeconds from now.
 *     This matters most when the robot gets spun: at 90 deg/s, 0.1 s of lag is 9 deg of turret error.
 *  2. Ball flight. The ball keeps the robot's velocity after it leaves, so it drifts by velocity x time of flight.
 *     Aim at a "virtual goal" instead: virtual goal = goal - shooter velocity x time of flight. The time of flight
 *     depends on the distance, which depends on the virtual goal, so it is repeated a few times (it settles fast).
 *     The flywheel speed and hood use the distance to the virtual goal too (compensateDistance). That change is small:
 *     10 in/s straight toward the goal x 0.5 s of flight is 5 in closer, about 7-10 ticks/s on the CRShooter table.
 *
 * Braking / speeding up (predictMotion): over the lead time the velocity isn't constant. Let go of the stick at
 * 40 in/s and the robot brakes to about 26 in/s within 0.1 s, so the ball gets 26 in/s, not 40. The lead time is
 * simulated with Pedro's measured drivetrain model (pedro/Constants, foresightConfig, so retuning Pedro updates this):
 *   - braking (motors BRAKE, stick released / Pedro braking): Pedro's brake model, stopping distance
 *     = quadratic x v|v| + linear x v per robot axis (heading: headingBrakeCoefficients)
 *   - coasting (motors FLOAT): Pedro's natural deceleration (naturalForward/StrafeDeceleration)
 *   - stick held: the same brake model, but settling toward stick power x Pedro's max achievable velocity instead
 *     of toward 0 (an approximation: a DC motor speeds up and brakes with the same time constant)
 *   - unknown (following a path, pushed by hand): velocity stays the same, like before
 * FollowerPose.driveState says which one applies (set by Drive / Robot / the LUT test).
 *
 * Velocity comes from the Pinpoint (Pedro's follower.velocity(), field frame), or, if that isn't available or
 * velocitySource = POSE_DIFFERENCE, from the pose change between loops. Both are low-pass filtered, then a small
 * deadband zeroes the noise, so a robot sitting still with the stick released aims EXACTLY like it did without this.
 * The result is capped (maxSpeed / maxTurnRate) so a bad reading or full-speed driving can't swing the turret far.
 *
 * Frames: field inches, heading degrees counterclockwise (same as FollowerPose). Ball height is not involved:
 * the robot only moves the ball sideways.
 */
@Configurable
public class ShootOnTheMove {
    // -------------- On / off --------------
    public static boolean enabled = true;
    public static boolean enabledInAuto = true; // also needs enabled

    // -------------- What gets corrected --------------
    public static boolean compensateFlight = true;   // virtual goal (ball keeps the robot's velocity)
    public static boolean compensateDistance = true; // flywheel speed + hood from the virtual goal's distance
    // Lead = extraLeadMs + TurretPollen.smoothingTimeMs (if leadIncludesTurretSmoothing). The smoothing filter makes
    // the turret trail a steady turn by exactly smoothingTimeMs; extraLeadMs covers the servo and the loop.
    public static double extraLeadMs = 40;
    public static boolean leadIncludesTurretSmoothing = true;
    public static int iterations = 3; // virtual goal repeats (1 is usually within a fraction of an inch already)

    // -------------- Braking / speeding up over the lead time (Pedro's drivetrain model) --------------
    public static boolean predictMotion = true;   // false = velocity assumed constant over the lead time (old behavior)
    // Stick held: differences between the stick's speed (power x Pedro max velocity) and the measured speed smaller
    // than this are ignored. A real robot cruises a bit below power x max velocity, which would otherwise read as
    // "still speeding up" the whole time.
    public static double commandDeadband = 10;    // in/s
    public static double turnStickThreshold = 0.05; // turn power below this = turn stick released (heading brakes)
    public static int simulationSteps = 10;       // steps across the lead time (10 steps of 10 ms at 0.1 s)

    // -------------- Velocity reading --------------
    public enum VelocitySource { PINPOINT, POSE_DIFFERENCE }
    public static VelocitySource velocitySource = VelocitySource.PINPOINT;
    public static double pinpointStaleMs = 100;   // older Pinpoint readings / drive states than this are ignored
    public static double filterTimeMs = 40;       // low-pass time constant on the velocity, 0 = off
    // Pose-difference samples faster than this are a relocalize / heading reset, not motion, and are skipped
    public static double maxPlausibleSpeed = 150;     // in/s (the drivetrain tops out around 103)
    public static double maxPlausibleTurnRate = 720;  // deg/s

    // -------------- Deadband and caps --------------
    // Below the deadband the measured velocity is 0; it ramps in up to 2x the deadband, then is the full value.
    public static double speedDeadband = 1.5;     // in/s
    public static double turnRateDeadband = 4;    // deg/s
    // Caps on the velocity the correction uses (the ball's velocity) and on the lead movement (cap x lead time)
    public static double maxSpeed = 40;           // in/s (full speed is ~103 forward / ~84 strafe)
    public static double maxTurnRate = 180;       // deg/s

    // -------------- Telemetry (outputs) --------------
    @IgnoreConfigurable public static double pinpointVelX, pinpointVelY, pinpointTurnRate; // last Pinpoint reading
    @IgnoreConfigurable public static double poseDiffVelX, poseDiffVelY, poseDiffTurnRate; // from the pose change
    @IgnoreConfigurable public static boolean usingPinpoint;  // false = this loop used the pose difference
    @IgnoreConfigurable public static double velX, velY, turnRate; // measured now (filtered + deadband, not capped)
    @IgnoreConfigurable public static String motionModel = "";     // which prediction ran (see predictMotion)
    // Predicted at the end of the lead time = what the ball gets (capped)
    @IgnoreConfigurable public static double releaseVelX, releaseVelY, releaseTurnRate;
    @IgnoreConfigurable public static double leadSeconds, timeOfFlight;
    @IgnoreConfigurable public static double aimShiftDeg;     // turret angle change from the correction
    @IgnoreConfigurable public static double distanceShift;   // inches, virtual goal distance - real distance
    @IgnoreConfigurable public static double goalDistance;    // inches, turret -> real goal now (no correction)

    // -------------- Result of the last update() --------------
    public double aimX, aimY;          // point to aim at (the virtual goal; the real goal if off / still)
    public double shooterX, shooterY;  // predicted turret position (field inches)
    public double headingDeg;          // predicted robot heading
    public double aimDistance;         // predicted turret position -> aim point
    public double realDistance;        // turret position now -> real goal (no correction)

    // -------------- State --------------
    private long lastPoseNanos = 0;
    private double lastX, lastY, lastHeading;
    private boolean filterStarted = false;
    private long lastSampleNanos = 0;
    private double filteredX, filteredY, filteredTurn;
    // Lead prediction (field frame): movement over the lead time
    private double leadDx, leadDy, leadDHeadingDeg;

    /**
     * Call once per loop with the current pose. xOffset / yOffset = turret center from the odometry center
     * (robot frame, inches, x forward, y left). timeOfFlightLut = seconds of flight by distance (empty = no
     * flight correction), timeOfFlightTrim = seconds added on top of it.
     */
    public void update(double botX, double botY, double botHeadingDeg, double xOffset, double yOffset,
                       double goalX, double goalY, Shooter.SafeLut timeOfFlightLut, double timeOfFlightTrim) {
        long now = System.nanoTime();
        measureVelocity(botX, botY, botHeadingDeg, now);

        // Uncorrected aim, for realDistance and the aimShiftDeg telemetry
        double h = Math.toRadians(botHeadingDeg);
        double nowShooterX = botX + xOffset * Math.cos(h) - yOffset * Math.sin(h);
        double nowShooterY = botY + xOffset * Math.sin(h) + yOffset * Math.cos(h);
        realDistance = Math.hypot(goalX - nowShooterX, goalY - nowShooterY);
        goalDistance = realDistance;

        boolean active = enabled && (!inAuto || enabledInAuto);
        if (!active) {
            velX = velY = turnRate = 0;
        } else {
            applyDeadband();
        }

        // ----- 1. Lead: where the robot will be (and how fast it'll be going) when the turret gets there -----
        leadSeconds = active
                ? Math.max(0, extraLeadMs + (leadIncludesTurretSmoothing ? TurretPollen.smoothingTimeMs : 0)) / 1000.0
                : 0;
        predictLead(botHeadingDeg, leadSeconds, now);
        applyCaps(leadSeconds);

        headingDeg = botHeadingDeg + leadDHeadingDeg;
        double ph = Math.toRadians(headingDeg);
        double offsetX = xOffset * Math.cos(ph) - yOffset * Math.sin(ph); // offset in the field frame
        double offsetY = xOffset * Math.sin(ph) + yOffset * Math.cos(ph);
        shooterX = botX + leadDx + offsetX;
        shooterY = botY + leadDy + offsetY;

        // ----- 2. Ball flight: aim at goal - turret velocity x time of flight -----
        // Turret velocity = center velocity + turn rate x offset (a turret off-center swings sideways when turning),
        // both at the end of the lead time (when the ball leaves)
        double w = Math.toRadians(releaseTurnRate);
        double shooterVelX = releaseVelX - w * offsetY;
        double shooterVelY = releaseVelY + w * offsetX;

        aimX = goalX;
        aimY = goalY;
        timeOfFlight = 0;
        if (active && compensateFlight && timeOfFlightLut.size() > 0 && (shooterVelX != 0 || shooterVelY != 0)) {
            for (int i = 0; i < Math.max(1, iterations); i++) {
                timeOfFlight = Math.max(0,
                        timeOfFlightLut.get(Math.hypot(aimX - shooterX, aimY - shooterY)) + timeOfFlightTrim);
                aimX = goalX - shooterVelX * timeOfFlight;
                aimY = goalY - shooterVelY * timeOfFlight;
            }
        }
        aimDistance = Math.hypot(aimX - shooterX, aimY - shooterY);

        // ----- Telemetry -----
        double correctedAngle = Math.toDegrees(Math.atan2(aimY - shooterY, aimX - shooterX)) - headingDeg;
        double plainAngle = Math.toDegrees(Math.atan2(goalY - nowShooterY, goalX - nowShooterX)) - botHeadingDeg;
        aimShiftDeg = wrap180(correctedAngle - plainAngle);
        distanceShift = aimDistance - realDistance;
    }

    /** Forgets the last pose and filter, e.g. after a relocalize (the pose difference skips jumps anyway). */
    public void reset() {
        lastPoseNanos = 0;
        filterStarted = false;
        filteredX = filteredY = filteredTurn = 0;
    }

    // -------------------------------- LEAD PREDICTION ---------------------------------

    /**
     * Simulates the lead time from the measured velocity (velX / velY / turnRate) with the model for the current
     * drive state. Sets leadDx / leadDy / leadDHeadingDeg (movement) and releaseVel* (velocity at the end).
     */
    private void predictLead(double headingDegNow, double seconds, long now) {
        FollowerPose.DriveState state = FollowerPose.driveState;
        boolean stateFresh = FollowerPose.driveStateTimeNanos != 0
                && (now - FollowerPose.driveStateTimeNanos) / 1e6 <= pinpointStaleMs;
        if (!stateFresh) state = FollowerPose.DriveState.UNKNOWN;

        if (!predictMotion || seconds <= 0 || state == FollowerPose.DriveState.UNKNOWN) {
            motionModel = predictMotion ? "constant (" + (stateFresh ? "unknown" : "no drive state") + ")" : "constant (off)";
            leadDx = velX * seconds;
            leadDy = velY * seconds;
            leadDHeadingDeg = turnRate * seconds;
            releaseVelX = velX;
            releaseVelY = velY;
            releaseTurnRate = turnRate;
            return;
        }

        // Pedro's drivetrain constants (pedro/Constants). Matrices are diag(forward, strafe).
        ForesightConfig pedro = Constants.foresightConfig;
        Matrix quadratic = pedro.quadraticBrakeCoefficients.get();
        Matrix linear = pedro.linearBrakeCoefficients.get();
        Vector2D heading = pedro.headingBrakeCoefficients.get(); // x = linear, y = quadratic (radians)
        double qF = quadratic.get(0, 0), qS = quadratic.get(1, 1);
        double lF = linear.get(0, 0), lS = linear.get(1, 1);
        double hL = heading.x(), hQ = heading.y();
        double decelF = pedro.naturalForwardDeceleration.get(), decelS = pedro.naturalStrafeDeceleration.get();

        // Robot-frame velocity now (forward, strafe + = left)
        double th = Math.toRadians(headingDegNow);
        double vF = velX * Math.cos(th) + velY * Math.sin(th);
        double vS = -velX * Math.sin(th) + velY * Math.cos(th);
        double w = Math.toRadians(turnRate);

        // What the velocity settles toward
        boolean coast = state == FollowerPose.DriveState.COASTING;
        double targetF = 0, targetS = 0;
        boolean turnBrakes = true;
        if (state == FollowerPose.DriveState.MANUAL) {
            targetF = stickTarget(FollowerPose.commandForward * pedro.maxAchievableForwardVelocity.get(), vF);
            targetS = stickTarget(FollowerPose.commandStrafe * pedro.maxAchievableStrafeVelocity.get(), vS);
            turnBrakes = Math.abs(FollowerPose.commandTurn) < turnStickThreshold; // turn stick held: turn rate kept
            motionModel = (targetF == 0 && targetS == 0) ? "brake (stick released)" : "stick (Pedro brake model)";
        } else {
            motionModel = coast ? "coast (natural deceleration)" : "brake (Pedro braking)";
        }

        int steps = Math.max(1, simulationSteps);
        double dt = seconds / steps;
        double startHeading = th;
        double x = 0, y = 0;
        for (int i = 0; i < steps; i++) {
            double oldF = vF, oldS = vS, oldW = w;
            if (coast) {
                vF = towardZero(vF, decelF * dt);
                vS = towardZero(vS, decelS * dt);
            } else {
                vF = settle(vF, targetF, qF, lF, dt);
                vS = settle(vS, targetS, qS, lS, dt);
            }
            if (turnBrakes) w = settle(w, 0, hQ, hL, dt);

            // Trapezoid step: average of the old and new velocity, rotated by the heading mid-step
            double midTh = th + 0.5 * (oldW + w) * dt * 0.5;
            double aF = 0.5 * (oldF + vF), aS = 0.5 * (oldS + vS);
            x += (aF * Math.cos(midTh) - aS * Math.sin(midTh)) * dt;
            y += (aF * Math.sin(midTh) + aS * Math.cos(midTh)) * dt;
            th += 0.5 * (oldW + w) * dt;
        }

        leadDx = x;
        leadDy = y;
        leadDHeadingDeg = Math.toDegrees(th - startHeading);
        releaseVelX = vF * Math.cos(th) - vS * Math.sin(th);
        releaseVelY = vF * Math.sin(th) + vS * Math.cos(th);
        releaseTurnRate = Math.toDegrees(w);
    }

    /** Stick speed to settle toward: 0 if the stick is released, else within commandDeadband of the current speed. */
    private static double stickTarget(double stickVelocity, double velocity) {
        if (Math.abs(stickVelocity) < 1) return 0; // stick released (power under ~1%)
        double difference = stickVelocity - velocity;
        double shrunk = Math.signum(difference) * Math.max(Math.abs(difference) - commandDeadband, 0);
        return velocity + shrunk;
    }

    /**
     * One step of Pedro's brake model, generalized to settle toward a target: Pedro's stopping distance
     * d = q v|v| + l v gives a deceleration of v / (2 q |v| + l). Never steps past the target.
     */
    private static double settle(double velocity, double target, double q, double l, double dt) {
        double error = target - velocity;
        double denominator = 2 * Math.max(q, 0) * Math.abs(error) + Math.max(l, 0);
        if (denominator < 1e-6) return target; // untuned constants: treat as instant
        double change = error / denominator * dt;
        return Math.abs(change) >= Math.abs(error) ? target : velocity + change;
    }

    private static double towardZero(double velocity, double amount) {
        if (Math.abs(velocity) <= amount) return 0;
        return velocity - Math.signum(velocity) * amount;
    }

    /** Caps the ball's velocity at maxSpeed / maxTurnRate and the lead movement at those x the lead time. */
    private void applyCaps(double seconds) {
        double speed = Math.hypot(releaseVelX, releaseVelY);
        double cap = Math.max(0, maxSpeed);
        if (speed > cap) {
            releaseVelX *= cap / speed;
            releaseVelY *= cap / speed;
        }
        double move = Math.hypot(leadDx, leadDy);
        double moveCap = cap * seconds;
        if (move > moveCap) {
            leadDx *= moveCap / move;
            leadDy *= moveCap / move;
        }
        double turnCap = Math.max(0, maxTurnRate);
        releaseTurnRate = Math.max(-turnCap, Math.min(turnCap, releaseTurnRate));
        leadDHeadingDeg = Math.max(-turnCap * seconds, Math.min(turnCap * seconds, leadDHeadingDeg));
    }

    // -------------------------------- VELOCITY ---------------------------------

    private void measureVelocity(double x, double y, double headingDeg, long now) {
        // ----- Pose difference (always computed, so it can be compared with the Pinpoint in telemetry) -----
        boolean poseDiffValid = false;
        double dt = (now - lastPoseNanos) / 1e9;
        if (lastPoseNanos != 0 && dt < 1e-3) return; // called twice in one loop: wait for a real time step
        if (lastPoseNanos != 0 && dt < 0.25) {
            double vx = (x - lastX) / dt;
            double vy = (y - lastY) / dt;
            double w = wrap180(headingDeg - lastHeading) / dt;
            if (Math.hypot(vx, vy) <= maxPlausibleSpeed && Math.abs(w) <= maxPlausibleTurnRate) {
                poseDiffVelX = vx;
                poseDiffVelY = vy;
                poseDiffTurnRate = w;
                poseDiffValid = true;
            }
        }
        lastPoseNanos = now;
        lastX = x;
        lastY = y;
        lastHeading = headingDeg;

        // ----- Pinpoint (set in FollowerPose by Drive / Robot from Pedro's follower.velocity()) -----
        pinpointVelX = FollowerPose.velX;
        pinpointVelY = FollowerPose.velY;
        pinpointTurnRate = FollowerPose.turnRateDeg;
        boolean pinpointFresh = FollowerPose.velocityTimeNanos != 0
                && (now - FollowerPose.velocityTimeNanos) / 1e6 <= pinpointStaleMs;
        boolean pinpointValid = pinpointFresh
                && Double.isFinite(pinpointVelX) && Double.isFinite(pinpointVelY) && Double.isFinite(pinpointTurnRate)
                && Math.hypot(pinpointVelX, pinpointVelY) <= maxPlausibleSpeed
                && Math.abs(pinpointTurnRate) <= maxPlausibleTurnRate;

        // ----- Pick one -----
        usingPinpoint = velocitySource == VelocitySource.PINPOINT && pinpointFresh;
        boolean valid;
        double rawX, rawY, rawTurn;
        if (usingPinpoint) {
            valid = pinpointValid;
            rawX = pinpointVelX;
            rawY = pinpointVelY;
            rawTurn = pinpointTurnRate;
        } else {
            valid = poseDiffValid;
            rawX = poseDiffVelX;
            rawY = poseDiffVelY;
            rawTurn = poseDiffTurnRate;
        }

        if (!valid) {
            // A skipped sample holds the last value; no good sample for a while means we don't know: use 0
            if (lastSampleNanos == 0 || (now - lastSampleNanos) / 1e6 > 250) {
                filteredX = filteredY = filteredTurn = 0;
                filterStarted = false;
            }
            return;
        }

        // ----- Low-pass filter (time-based, so it acts the same at any loop time) -----
        if (!filterStarted || filterTimeMs <= 0) {
            filteredX = rawX;
            filteredY = rawY;
            filteredTurn = rawTurn;
            filterStarted = true;
        } else {
            double dtMs = Math.min((now - lastSampleNanos) / 1e6, 100);
            double alpha = 1 - Math.exp(-dtMs / filterTimeMs);
            filteredX += alpha * (rawX - filteredX);
            filteredY += alpha * (rawY - filteredY);
            filteredTurn += alpha * (rawTurn - filteredTurn);
        }
        lastSampleNanos = now;
    }

    /** Deadband (ramps in from 1x to 2x the deadband, so the turret never jumps), into velX/velY/turnRate. */
    private void applyDeadband() {
        double speedScale = rampIn(Math.hypot(filteredX, filteredY), speedDeadband);
        velX = filteredX * speedScale;
        velY = filteredY * speedScale;
        turnRate = filteredTurn * rampIn(Math.abs(filteredTurn), turnRateDeadband);
    }

    /** 0 at or below the deadband, 1 at 2x the deadband and above, a straight line between. */
    private static double rampIn(double value, double deadband) {
        if (deadband <= 0) return 1;
        return Math.min(Math.max((value - deadband) / deadband, 0), 1);
    }

    private static double wrap180(double degrees) {
        return ((degrees % 360) + 540) % 360 - 180;
    }
}
