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

    private Pose pose(double x, double y, double headingDeg) {
        if (isRedAlliance()) return poseFactory.of(x, y, headingDeg);
        return poseFactory.of(GoalTargets.fieldWidth - x, y, 180 - headingDeg);
    }

    private final Pose start = pose(40.67, 5.7, 180);
    private final Pose intakeGarden = pose(6.948, 5.7, 180);
    private final Pose shootGarden = pose(35, 115, 60);
    private final Pose shootGardenControl1 = pose(29.9408, 17.077, 0);
    private final Pose shootGardenControl2 = pose(31.0569, 90.8745, 0);
    private final Pose shootGardenSegment1Heading = pose(35, 115, 180);
    private final Pose shootGardenSegment2Start = pose(35, 115, 180);
    private final Pose shootGardenSegment2End = pose(35, 115, 75);
    private final Pose shootGardenSegment4Start = pose(35, 115, 84.1173);
    private final Pose shootGardenSegment4End = pose(35, 115, 60);
    private final Pose intakeLeftFlower = pose(47.17, 126.651, 90);
    private final Pose intakeLeftFlowerControl1 = pose(46.6663, 114.8244, 0);
    private final Pose intakeLeftFlowerSegment1Start = pose(47.17, 126.651, 60);
    private final Pose intakeLeftFlowerSegment1End = pose(47.17, 126.651, 90);
    private final Pose intakeLeftFlowerSegment2Heading = pose(47.17, 126.651, 90);
    private final Pose shootLeftFlowerStart = pose(47.17, 126.651, 90);
    private final Pose shootLeftFlower = pose(35, 115, 60);
    private final Pose shootLeftFlowerControl1 = pose(47.1412, 113.7963, 0);
    private final Pose drivetoAlliancePreloadsStart = pose(35, 115, 60);
    private final Pose drivetoAlliancePreloads = pose(5.8, 63.6226, 90);
    private final Pose drivetoAlliancePreloadsControl1 = pose(36.9033, 87.8168, 0);
    private final Pose drivetoAlliancePreloadsControl2 = pose(26.5256, 53.2432, 0);
    private final Pose intakeAlliancePreloads = pose(5.8, 92, 90);
    private final Pose shootAlliancePreloads = pose(40, 25, 128.9348);
    private final Pose shootAlliancePreloadsControl1 = pose(7.0779, 65.7501, 0);
    private final Pose shootAlliancePreloadsSegment1Heading = pose(40, 25, 90);
    private final Pose shootAlliancePreloadsSegment2Start = pose(40, 25, 90);
    private final Pose shootAlliancePreloadsSegment2End = pose(40, 25, 100);
    private final Pose intakeAllianceFlower = pose(14.4593, 46.67, 180);
    private final Pose intakeAllianceFlowerControl1 = pose(26.5785, 47.808, 0);
    private final Pose intakeAllianceFlowerSegment1Start = pose(14.4593, 46.67, 130);
    private final Pose intakeAllianceFlowerSegment1End = pose(14.4593, 46.67, 180);
    private final Pose intakeAllianceFlowerSegment2Heading = pose(14.4593, 46.67, 180);
    private final Pose shootAllianceFlower = pose(39.9541, 25, 130);
    private final Pose shootAllianceFlowerControl1 = pose(27.5011, 49.0757, 0);
    private final Pose shootAllianceFlowerSegment1Heading = pose(39.9541, 25, 180);
    private final Pose shootAllianceFlowerSegment2Start = pose(39.9541, 25, 180);
    private final Pose shootAllianceFlowerSegment2End = pose(39.9541, 25, 130);
    private final Pose parkStart = pose(39.9541, 25, 130);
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
                waitMs(waitBeforeShoot),
                instant(() -> Robot.transportState = Robot.TransportState.POWER_SHOOTER),
                waitUntil(() -> Robot.transportState == Robot.TransportState.SHOOT),
                waitMs(waitAfterShoot),


                /// INTAKE LEFT FLOWER
                instant(() -> Robot.transportState = Robot.TransportState.INTAKE),
                instant(() -> Robot.flowerWedgeIsActive = true),
                waitMs(100), // Wait for wedge to go down
                race(follow(follower, intakeLeftFlower()), waitMs(3300)),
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
                waitMs(waitBeforeShoot),
                instant(() -> Robot.transportState = Robot.TransportState.POWER_SHOOTER),
                waitUntil(() -> Robot.transportState == Robot.TransportState.SHOOT),
                waitMs(waitAfterShoot),

                /// INTAKE ALLIANCE FLOWER
                instant(() -> Robot.transportState = Robot.TransportState.INTAKE),
                instant(() -> Robot.flowerWedgeIsActive = true),
                waitMs(100), // Wait for wedge to go down
                race(follow(follower, intakeAllianceFlower()), waitMs(4300)),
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
        if (StaticDefaults.hasSnapshot()) {
            List<String> changed = StaticDefaults.resetAll();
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
        Scheduler.reset();
        follower = robot.getFollower();
        follower.setPose(start);
        follower.update();
        startPose = follower.pose();
        FollowerPose.update(follower.pose());

        waitForStart();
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
        return Paths.curve(shootGarden, intakeLeftFlowerControl1, intakeLeftFlower).heading(Interpolator.piecewise().until(0.7409, Interpolator.linear(intakeLeftFlowerSegment1Start, intakeLeftFlowerSegment1End)).until(1, Interpolator.constant(intakeLeftFlowerSegment2Heading)))
                .with(Constants.foresightConfig.maxPathSpeed.at(flowerIntakeSpeed));
    }

    public Path shootLeftFlower() {
        return Paths.curve(shootLeftFlowerStart, shootLeftFlowerControl1, shootLeftFlower).linear(shootLeftFlowerStart, shootLeftFlower);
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
