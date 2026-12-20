package org.firstinspires.ftc.teamcode.pedro.auto;

import static org.firstinspires.ftc.teamcode.teleop.systems.utils.GlobalVars.allianceFlowerPathTimeout;
import static org.firstinspires.ftc.teamcode.teleop.systems.utils.GlobalVars.allianceIntakeSpeed;
import static org.firstinspires.ftc.teamcode.teleop.systems.utils.GlobalVars.allianceIntakeTimeout;
import static org.firstinspires.ftc.teamcode.teleop.systems.utils.GlobalVars.allianceIntakeWait;
import static org.firstinspires.ftc.teamcode.teleop.systems.utils.GlobalVars.doubleParkSpeed;
import static org.firstinspires.ftc.teamcode.teleop.systems.utils.GlobalVars.flowerIntakeSpeed;
import static org.firstinspires.ftc.teamcode.teleop.systems.utils.GlobalVars.gardenIntakeSpeed;
import static org.firstinspires.ftc.teamcode.teleop.systems.utils.GlobalVars.gardenTimeout;
import static org.firstinspires.ftc.teamcode.teleop.systems.utils.GlobalVars.gardenWait;
import static org.firstinspires.ftc.teamcode.teleop.systems.utils.GlobalVars.isRed;
import static org.firstinspires.ftc.teamcode.teleop.systems.utils.GlobalVars.inAuto;
import static org.firstinspires.ftc.teamcode.teleop.systems.utils.GlobalVars.waitAfterShoot;
import static org.firstinspires.ftc.teamcode.teleop.systems.utils.GlobalVars.waitBeforeShoot;
import static org.firstinspires.ftc.teamcode.teleop.systems.utils.GlobalVars.flowerIntakeWait;
import static org.firstinspires.ftc.teamcode.teleop.systems.utils.GlobalVars.leftFlowerPathTimeout;
import static org.firstinspires.ftc.teamcode.teleop.systems.utils.FollowerPose.startPose;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.teleop.systems.Robot;
import org.firstinspires.ftc.teamcode.teleop.systems.Shooter.Shooter;
import org.firstinspires.ftc.teamcode.teleop.systems.utils.FollowerPose;
import org.firstinspires.ftc.teamcode.teleop.systems.utils.GoalTargets;
import org.firstinspires.ftc.teamcode.teleop.systems.utils.LoopTimer;
import org.firstinspires.ftc.teamcode.teleop.systems.utils.StaticDefaults;

import java.util.List;

@Autonomous(name = "A_RedSoloThreeTip", group = "Autonomous")
public class A_RedSoloThreeTip extends LinearOpMode {
    Robot robot;

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Blue copies extend this class and override isRedAlliance(). Every pose below is the red one, mirrored for blue
    // (x -> fieldWidth - x, heading -> 180 - heading, same as GoalTargets), so blue stays an exact copy of red.
    protected boolean isRedAlliance() {
        return true;
    }

    // Goal points this auto aims at (x, y in red field inches, heading unused). Not mirrored here: blue mirrors x through
    // GoalTargets. The usual goals are right 58, 58 / left 60, 83.
    // Only this auto: the next auto's static reset and CompetitionTeleop's resetGoalTargets() put them back.
    private final Pose rightGoal = poseFactory.of(59, 59,0);
    private final Pose leftGoal = poseFactory.of(58, 89, 0);

    private Pose pose(double x, double y, double headingDeg) {
        if (isRedAlliance()) return poseFactory.of(x, y, headingDeg);
        return poseFactory.of(GoalTargets.fieldWidth - x, y, 180 - headingDeg);
    }

    private final Pose start = pose(52.6, 6.4, 180);
    private final Pose intakeGarden = pose(7.2, 6.4, 180);
    // Garden and left flower shots: both from 50, 114.5, just in front of the left flower (47, 119), heading 90 the whole
    // time from the garden shot to the left flower shot. This auto's left goal (58, 83) is about 32.5 in away, at about
    // -76 deg, so the turret sits at about -166 deg: within about 7 deg of its -172 deg end of travel.
    private final Pose shootGarden = pose(50, 114.5, 90);
    private final Pose shootGardenControl1 = pose(29.9408, 17.077, 0);
    private final Pose shootGardenControl2 = pose(26.1522, 93.0816, 0);
    private final Pose shootGardenSegment1Heading = pose(50, 119, 180);
    private final Pose shootGardenSegment2Start = pose(50, 119, 180);
    private final Pose shootGardenSegment2End = pose(50, 119, 75);
    private final Pose shootGardenSegment4Start = pose(50, 119, 59.1); // path tangent where segment 4 starts (t = 0.8976)
    private final Pose shootGardenSegment4End = pose(50, 119, 90);
    private final Pose intakeLeftFlower = pose(50, 126, 90);
    private final Pose intakeLeftFlowerControl1 = pose(48.5, 116.75, 0); // halfway: a control point ON an end point crashes Pedro (zero vector)
    private final Pose shootLeftFlowerStart = intakeLeftFlower; // starts where the flower intake ended
    private final Pose shootLeftFlower = pose(50, 119, 90); // = shootGarden
    private final Pose shootLeftFlowerControl1 = pose(48.5, 116.75, 0); // halfway, same reason
    private final Pose drivetoAlliancePreloadsStart = pose(50, 114.5, 90); // = shootLeftFlower (was heading 20, so the robot snapped from 70 to 20)
    private final Pose drivetoAlliancePreloads = pose(6, 62.6226, 90); // was 56.6226
    private final Pose drivetoAlliancePreloadsControl1 = pose(18.1975, 91.2501, 0);
    private final Pose drivetoAlliancePreloadsControl2 = pose(24.5, 50, 0);
    private final Pose intakeAlliancePreloads = pose(7, 90.4, 90);
    // Alliance preload and alliance flower shots: from 24, 24 (about 48 in from the right goal at 58, 58).
    // The path ends with tangent.reverse(), so the robot arrives at about 112 deg: turret about -67 deg.
    private final Pose shootAlliancePreloads = pose(24, 24, 112.1);
    private final Pose shootAlliancePreloadsControl1 = pose(7.0779, 65.7501, 0);
    private final Pose shootAlliancePreloadsSegment1Heading = pose(40, 25, 90);
    private final Pose shootAlliancePreloadsSegment2Start = pose(40, 25, 90);
    private final Pose shootAlliancePreloadsSegment2End = pose(40, 25, 100);
    private final Pose intakeAllianceFlower = pose(15, 48, 180);
    private final Pose intakeAllianceFlowerControl1 = pose(23.2678, 40.5736, 0);
    private final Pose intakeAllianceFlowerSegment1Start = pose(14.4593, 46.67, 112.1); // heading the preload shot ends at
    private final Pose intakeAllianceFlowerSegment1End = pose(14.4593, 46.67, 180);
    private final Pose intakeAllianceFlowerSegment2Heading = pose(14.4593, 46.67, 180);
    // Heading 115 at 24, 24: turret about -70 deg (130 would be -85, close to the -100 deg limit)
    private final Pose shootAllianceFlower = pose(24, 24, 115);
    private final Pose shootAllianceFlowerControl1 = pose(20.65, 32.75, 0); // between the flower and 24, 24
    private final Pose shootAllianceFlowerSegment1Heading = pose(24, 24, 180);
    private final Pose shootAllianceFlowerSegment2Start = pose(24, 24, 180);
    private final Pose shootAllianceFlowerSegment2End = pose(24, 24, 115);
    private final Pose parkStart = pose(24, 24, 115);
    private final Pose park = pose(10, 90, 90);
    private final Pose parkControl1 = pose(9.8948, 57.5281, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                /// SHOOT PRELOADS (no path)
                instant(() -> Robot.transportState = Robot.TransportState.HOME),
                waitMs(waitBeforeShoot),
                instant(() -> Robot.transportState = Robot.TransportState.POWER_SHOOTER),
                waitMs(100),
                waitUntil(() -> Robot.transportState == Robot.TransportState.SHOOT),
                waitMs(waitAfterShoot),


                // Garden and left flower shots (from the top) go to the LEFT goal (set now, so the turret / Limelight pipeline switch while driving)
                instant(() -> GoalTargets.leftSide = true),

                /// GARDEN INTAKE
                instant(() -> Robot.transportState = Robot.TransportState.INTAKE),
                race(follow(follower, intakeGarden()), waitMs(gardenTimeout)),
                waitMs(gardenWait),


                /// GARDEN SHOOT
                parallel(
                        follow(follower, shootGarden()),
                        sequential(
                                waitMs(1000),
                                instant(() -> Robot.transportState = Robot.TransportState.HOME)
                        )
                ),
                instant(() -> Robot.flowerWedgeIsActive = true),
                waitMs(waitBeforeShoot),
                instant(() -> Robot.transportState = Robot.TransportState.POWER_SHOOTER),
                waitUntil(() -> Robot.transportState == Robot.TransportState.SHOOT),
                waitMs(waitAfterShoot),


                /// INTAKE LEFT FLOWER
                instant(() -> Robot.transportState = Robot.TransportState.INTAKE),

                race(follow(follower, intakeLeftFlower()), waitMs(2500)),
                waitMs(flowerIntakeWait),


                /// SHOOT LEFT FLOWER
                parallel(
                        follow(follower, shootLeftFlower()),
                        sequential(
                                waitMs(1000),
                                instant(() -> Robot.transportState = Robot.TransportState.HOME)
                        )
                ),
                waitMs(waitBeforeShoot),
                instant(() -> Robot.transportState = Robot.TransportState.POWER_SHOOTER),
                waitUntil(() -> Robot.transportState == Robot.TransportState.SHOOT),
                waitMs(waitAfterShoot),



                instant(() -> GoalTargets.leftSide = false),

                /// DRIVE TO ALLIANCE PRELOADS
                instant(() -> Robot.transportState = Robot.TransportState.HOME),
                instant(() -> Robot.flowerWedgeIsActive = false),
                follow(follower, drivetoAlliancePreloads()),


                /// INTAKE ALLIANCE PRELOADS
                instant(() -> Robot.transportState = Robot.TransportState.INTAKE),
                race(follow(follower, intakeAlliancePreloads()), waitMs(7000)),


                /// SHOOT ALLIANCE PRELOADS
                parallel(
                        follow(follower, shootAlliancePreloads()),
                        sequential(
                                waitMs(1000),
                                instant(() -> Robot.transportState = Robot.TransportState.HOME)
                        )
                ),
                instant(() -> Robot.flowerWedgeIsActive = true),
                waitMs(waitBeforeShoot),
                instant(() -> Robot.transportState = Robot.TransportState.POWER_SHOOTER),
                waitUntil(() -> Robot.transportState == Robot.TransportState.SHOOT),
                waitMs(waitAfterShoot),

                /// INTAKE ALLIANCE FLOWER
                instant(() -> Robot.transportState = Robot.TransportState.INTAKE),
                race(follow(follower, intakeAllianceFlower()), waitMs(2500)),
                waitMs(flowerIntakeWait),


                /// SHOOT ALLIANCE FLOWER
                parallel(
                        follow(follower, shootAllianceFlower()),
                        sequential(
                                waitMs(1000),
                                instant(() -> Robot.transportState = Robot.TransportState.HOME)
                        )
                ),
                waitMs(waitBeforeShoot),
                instant(() -> Robot.transportState = Robot.TransportState.POWER_SHOOTER),
                waitUntil(() -> Robot.transportState == Robot.TransportState.SHOOT),
                waitMs(waitAfterShoot),


                /// PARK
                instant(() -> Robot.transportState = Robot.TransportState.HOME),
                instant(() -> Robot.flowerWedgeIsActive = false),
                follow(follower, park())
        );
    }

    @Override
    public void runOpMode() {
        // Put every TeamCode static back to its value from app start (same as the "Reset Static Values" opmode), so
        // nothing left over from an earlier opmode or Panels carries into this auto (goal points, wedge, transport state, ...).
        // Must run first: it also resets inAuto / isRed, which are set right after.
        // Keeps the Robot Settings values (@RobotSetting: turret center, hood / velocity offsets, setVelocity).
        if (StaticDefaults.hasSnapshot()) {
            List<String> changed = StaticDefaults.resetAll(true);
            telemetry.addLine("Static values reset: " + (changed.isEmpty() ? "nothing had changed" : changed.size() + " changed back"));
            for (int i = 0; i < Math.min(changed.size(), 10); i++) telemetry.addLine("  " + changed.get(i));
            if (changed.size() > 10) telemetry.addLine("  ... and " + (changed.size() - 10) + " more");
        } else {
            telemetry.addLine("WARNING: static values NOT reset (no snapshot from app start, see the robot log)");
        }
        telemetry.update();

        inAuto = true;
        isRed = isRedAlliance();
        robot = new Robot(hardwareMap);
        // Goal points for this auto (set after Robot / Shooter are built, so nothing resets them afterward)
        GoalTargets.redRightX = rightGoal.x();
        GoalTargets.redRightY = rightGoal.y();
        GoalTargets.redLeftX = leftGoal.x();
        GoalTargets.redLeftY = leftGoal.y();
        Scheduler.reset();
        follower = robot.getFollower();
        follower.setPose(start);
        follower.update();
        startPose = follower.pose();
        FollowerPose.update(follower.pose());

        // INIT: servos only (turret aimed at the first goal, hood set for the start distance, gate closed, wedge up),
        // so the preload shot doesn't wait for them after start. No motors move before start.
        while (opModeInInit()) {
            follower.update();
            robot.initUpdate(follower.pose());
            telemetry.addLine("Init: turret and hood are aiming at the goal");
            telemetry.addData("Turret target (deg)", Shooter.turretTargetAnglePollen);
            telemetry.addData("Hood position", Shooter.hoodPollenPosition);
            telemetry.addData("Goal distance (in)", Shooter.distanceFromLimelightToTagInches);
            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());
            telemetry.update();
        }
        waitForStart(); // returns right away once started (kept for a stop during init)
        schedule(autoRoutine());

        LoopTimer loopTimer = new LoopTimer();
        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();
            robot.update(follower.pose());
            loopTimer.update();
            loopTimer.addTelemetry(telemetry);

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
                telemetry.addData("Current path", follower.currentPath());
            }

            telemetry.update();
        }
        startPose = follower.pose();
        GoalTargets.redRightX = GoalTargets.redRightXDefault;
        GoalTargets.redRightY = GoalTargets.redRightYDefault;
        GoalTargets.redLeftX = GoalTargets.redLeftXDefault;
        GoalTargets.redLeftY = GoalTargets.redLeftYDefault;
        Robot.transportState = Robot.TransportState.HOME;
    }

    public Path intakeGarden() {
        return Paths.line(start, intakeGarden).constant(intakeGarden)
                .with(Constants.foresightConfig.maxPathSpeed.at(gardenIntakeSpeed));
    }

    public Path shootGarden() {
        return Paths.curve(intakeGarden, shootGardenControl1, shootGardenControl2, shootGarden).heading(Interpolator.piecewise().until(0.0603, Interpolator.constant(shootGardenSegment1Heading)).until(0.2719, Interpolator.linear(shootGardenSegment2Start, shootGardenSegment2End)).until(0.8976, Interpolator.tangent).until(1, Interpolator.linear(shootGardenSegment4Start, shootGardenSegment4End)));
    }

    public Path intakeLeftFlower() {
        return Paths.curve(shootGarden, intakeLeftFlowerControl1, intakeLeftFlower).constant(intakeLeftFlower) // heading 90 the whole way
                .with(Constants.foresightConfig.maxPathSpeed.at(flowerIntakeSpeed));
    }

    public Path shootLeftFlower() {
        return Paths.curve(shootLeftFlowerStart, shootLeftFlowerControl1, shootLeftFlower).constant(shootLeftFlower); // heading 90 the whole way
    }

    public Path drivetoAlliancePreloads() {
        return Paths.curve(drivetoAlliancePreloadsStart, drivetoAlliancePreloadsControl1, drivetoAlliancePreloadsControl2, drivetoAlliancePreloads).linear(drivetoAlliancePreloadsStart, drivetoAlliancePreloads);
    }

    public Path intakeAlliancePreloads() {
        return Paths.line(drivetoAlliancePreloads, intakeAlliancePreloads).constant(intakeAlliancePreloads)
                .with(Constants.foresightConfig.maxPathSpeed.at(allianceIntakeSpeed));
    }

    public Path shootAlliancePreloads() {
        return Paths.curve(intakeAlliancePreloads, shootAlliancePreloadsControl1, shootAlliancePreloads).heading(Interpolator.piecewise().until(0.0747, Interpolator.constant(shootAlliancePreloadsSegment1Heading)).until(0.1704, Interpolator.linear(shootAlliancePreloadsSegment2Start, shootAlliancePreloadsSegment2End)).until(1, Interpolator.tangent.reverse()));
    }

    public Path intakeAllianceFlower() {
        return Paths.curve(shootAlliancePreloads, intakeAllianceFlowerControl1, intakeAllianceFlower).heading(Interpolator.piecewise().until(0.7809, Interpolator.linear(intakeAllianceFlowerSegment1Start, intakeAllianceFlowerSegment1End)).until(1, Interpolator.constant(intakeAllianceFlowerSegment2Heading)))
                .with(Constants.foresightConfig.maxPathSpeed.at(flowerIntakeSpeed));
    }

    public Path shootAllianceFlower() {
        return Paths.curve(intakeAllianceFlower, shootAllianceFlowerControl1, shootAllianceFlower).heading(Interpolator.piecewise().until(0.1468, Interpolator.constant(shootAllianceFlowerSegment1Heading)).until(1, Interpolator.linear(shootAllianceFlowerSegment2Start, shootAllianceFlowerSegment2End)));
    }

    public Path park() {
        return Paths.curve(parkStart, parkControl1, park).linear(parkStart, park);
    }
}
