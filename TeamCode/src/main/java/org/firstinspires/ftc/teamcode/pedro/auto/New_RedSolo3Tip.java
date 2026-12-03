package org.firstinspires.ftc.teamcode.pedro.auto;

import static org.firstinspires.ftc.teamcode.teleop.systems.utils.GlobalVars.allianceFlowerPathTimeout;
import static org.firstinspires.ftc.teamcode.teleop.systems.utils.GlobalVars.allianceIntakeTimeout;
import static org.firstinspires.ftc.teamcode.teleop.systems.utils.GlobalVars.allianceIntakeWait;
import static org.firstinspires.ftc.teamcode.teleop.systems.utils.GlobalVars.doubleParkSpeed;
import static org.firstinspires.ftc.teamcode.teleop.systems.utils.GlobalVars.flowerIntakeSpeed;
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

@Autonomous(name = "New_RedSolo3Tip", group = "Autonomous")
public class New_RedSolo3Tip extends LinearOpMode {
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

    private final Pose start = poseFactory.of(58, 8, 90);
    private final Pose shootPreload = poseFactory.of(58, 20, 90);
    private final Pose intakeAllianceFlower = poseFactory.of(15.7, 46.67, 180);
    private final Pose intakeAllianceFlowerControl1 = poseFactory.of(40.8046, 47.64, 0);
    private final Pose intakeAllianceFlowerSegment1Start = poseFactory.of(15.7, 46.67, 90);
    private final Pose intakeAllianceFlowerSegment1End = poseFactory.of(15.7, 46.67, 180);
    private final Pose intakeAllianceFlowerSegment2Heading = poseFactory.of(15.7, 46.67, 180);
    private final Pose shootLeft1 = poseFactory.of(30, 125, -90);
    private final Pose shootLeft1Control1 = poseFactory.of(40.7164, 90.1896, 0);
    private final Pose shootLeft1Segment1Start = poseFactory.of(30, 125, 180);
    private final Pose shootLeft1Segment1End = poseFactory.of(30, 125, 260);
    private final Pose shootLeft1Segment3Start = poseFactory.of(30, 125, -79.4118);
    private final Pose shootLeft1Segment3End = poseFactory.of(30, 125, 270);
    private final Pose drivetoAlliancePreloads = poseFactory.of(7, 102.5439, 270);
    private final Pose intakeAlliancePreloads = poseFactory.of(7, 99.54, 270);
    private final Pose shootAlliancePreloads = poseFactory.of(30, 125, 270);
    private final Pose driveToLeftFlowerStart = poseFactory.of(30, 125, 270);
    private final Pose driveToLeftFlower = poseFactory.of(47.1667, 120, 90);
    private final Pose driveToLeftFlowerControl1 = poseFactory.of(39.0938, 104.3928, 0);
    private final Pose intakeLeftFlower = poseFactory.of(47.17, 128.7, 90);
    private final Pose shootLeft2 = poseFactory.of(58, 20, 90);
    private final Pose shootLeft2Control1 = poseFactory.of(45.2433, 111.3291, 0);
    private final Pose shootLeft2Control2 = poseFactory.of(70.6735, 88.181, 0);
    private final Pose shootLeft2Segment1Heading = poseFactory.of(58, 20, 90);
    private final Pose shootLeft2Segment3Start = poseFactory.of(58, 20, 81.3567);
    private final Pose shootLeft2Segment3End = poseFactory.of(58, 20, 90);
    private final Pose intakeGarden = poseFactory.of(7.6976, 6.7483, 180);
    private final Pose intakeGardenControl1 = poseFactory.of(41.8631, 9.212, 0);
    private final Pose intakeGardenControl2 = poseFactory.of(20.3975, 6.8503, 0);
    private final Pose intakeGardenSegment1Start = poseFactory.of(7.6976, 6.7483, 90);
    private final Pose intakeGardenSegment1End = poseFactory.of(7.6976, 6.7483, 180);
    private final Pose intakeGardenSegment2Heading = poseFactory.of(7.6976, 6.7483, 180);
    private final Pose shootGardenStart = poseFactory.of(7.6976, 6.7483, 180);
    private final Pose shootGarden = poseFactory.of(58, 20, 192);
    private final Pose drivetoDoublePark = poseFactory.of(7.5, 73, 90);
    private final Pose drivetoDoubleParkControl1 = poseFactory.of(19.7554, 33.2781, 0);
    private final Pose drivetoDoubleParkSegment1Start = poseFactory.of(7.5, 73, 192);
    private final Pose drivetoDoubleParkSegment1End = poseFactory.of(7.5, 73, 143);
    private final Pose drivetoDoubleParkSegment3Start = poseFactory.of(7.5, 73, 114.9256);
    private final Pose drivetoDoubleParkSegment3End = poseFactory.of(7.5, 73, 90);
    private final Pose doubleParkSLOW = poseFactory.of(7.5, 92, 90);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                instant(() -> Robot.transportState = Robot.TransportState.HOME),
                follow(follower, shootPreload()), // flywheel spins up on the way (intake off)
                waitMs(waitBeforeShoot),
                instant(() -> Robot.transportState = Robot.TransportState.POWER_SHOOTER),
                waitMs(100),
                waitUntil(() -> Robot.transportState == Robot.TransportState.SHOOT),
                waitMs(waitAfterShoot),


                // Both flower shots go to the LEFT goal (set now, so the turret / Limelight pipeline switch while driving)
                instant(() -> GoalTargets.leftSide = true),
                instant(() -> Robot.transportState = Robot.TransportState.HOME),


                instant(() -> Robot.transportState = Robot.TransportState.INTAKE),
                instant(() -> Robot.flowerWedgeIsActive = true),
                race(follow(follower, intakeAllianceFlower()), waitMs(allianceFlowerPathTimeout)),
                waitMs(flowerIntakeWait),


                follow(follower, shootLeft1()),
                waitMs(waitBeforeShoot),
                instant(() -> Robot.transportState = Robot.TransportState.POWER_SHOOTER),
                waitUntil(() -> Robot.transportState == Robot.TransportState.SHOOT),
                waitMs(waitAfterShoot),
                instant(() -> Robot.transportState = Robot.TransportState.INTAKE),
                instant(() -> Robot.flowerWedgeIsActive = false),


                follow(follower, drivetoAlliancePreloads()),

                instant(() -> Robot.transportState = Robot.TransportState.INTAKE),
                race(follow(follower, intakeAlliancePreloads()), waitMs(allianceIntakeTimeout)),
                waitMs(allianceIntakeWait),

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
                instant(() -> Robot.transportState = Robot.TransportState.HOME),


                instant(() -> GoalTargets.leftSide = false),


                follow(follower, driveToLeftFlower()),

                // Path into the flower, given up after leftFlowerPathTimeout if it doesn't reach the end
                race(follow(follower, intakeLeftFlower()), waitMs(leftFlowerPathTimeout)),
                waitMs(flowerIntakeWait), // keep intaking at the flower

                parallel(
                        follow(follower, shootLeft2()),
                        sequential(
                                waitMs(500),
                                instant(() -> Robot.flowerWedgeIsActive = false)
                        )
                ),
                waitMs(waitBeforeShoot),
                instant(() -> Robot.transportState = Robot.TransportState.POWER_SHOOTER),
                waitUntil(() -> Robot.transportState == Robot.TransportState.SHOOT),
                waitMs(waitAfterShoot),


                instant(() -> Robot.transportState = Robot.TransportState.HOME),


                instant(() -> Robot.transportState = Robot.TransportState.INTAKE),
                race(follow(follower, intakeGarden()), waitMs(gardenTimeout)),
                waitMs(gardenWait),


                follow(follower, shootGarden()),
                waitMs(waitBeforeShoot),
                instant(() -> Robot.transportState = Robot.TransportState.POWER_SHOOTER),
                waitUntil(() -> Robot.transportState == Robot.TransportState.SHOOT),
                waitMs(waitAfterShoot),
                instant(() -> Robot.transportState = Robot.TransportState.HOME),


                follow(follower, drivetoDoublePark()),

                follow(follower, doubleParkSLOW())
        );
    }

    @Override
    public void runOpMode() {
        inAuto = true;
        isRed = isRedAlliance();
        robot = new Robot(hardwareMap);
        Scheduler.reset();
        follower = robot.getFollower();
        follower.setPose(start);
        follower.update();
        GoalTargets.redRightY = 62;
        GoalTargets.redLeftY = 90;
        //GoalTargets.redLeftX = 61;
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

    public Path shootPreload() {
        return Paths.line(start, shootPreload).constant(shootPreload);
    }

    public Path intakeAllianceFlower() {
        return Paths.curve(shootPreload, intakeAllianceFlowerControl1, intakeAllianceFlower).heading(Interpolator.piecewise().until(0.6885, Interpolator.linear(intakeAllianceFlowerSegment1Start, intakeAllianceFlowerSegment1End)).until(1, Interpolator.constant(intakeAllianceFlowerSegment2Heading)));
    }

    public Path shootLeft1() {
        return Paths.curve(intakeAllianceFlower, shootLeft1Control1, shootLeft1).heading(Interpolator.piecewise().until(0.3651, Interpolator.linear(shootLeft1Segment1Start, shootLeft1Segment1End)).until(0.9, Interpolator.tangent.reverse()).until(1, Interpolator.linear(shootLeft1Segment3Start, shootLeft1Segment3End)));
    }

    public Path drivetoAlliancePreloads() {
        return Paths.line(shootLeft1, drivetoAlliancePreloads).constant(drivetoAlliancePreloads);
    }

    public Path intakeAlliancePreloads() {
        return Paths.line(drivetoAlliancePreloads, intakeAlliancePreloads).constant(intakeAlliancePreloads);
    }

    public Path shootAlliancePreloads() {
        return Paths.line(intakeAlliancePreloads, shootAlliancePreloads).constant(shootAlliancePreloads);
    }

    public Path driveToLeftFlower() {
        return Paths.curve(driveToLeftFlowerStart, driveToLeftFlowerControl1, driveToLeftFlower).linear(driveToLeftFlowerStart, driveToLeftFlower);
    }

    public Path intakeLeftFlower() {
        return Paths.line(driveToLeftFlower, intakeLeftFlower).constant(intakeLeftFlower)
            .with(Constants.foresightConfig.maxPathSpeed.at(flowerIntakeSpeed)); // slower into the flower
    }

    public Path shootLeft2() {
        return Paths.curve(intakeLeftFlower, shootLeft2Control1, shootLeft2Control2, shootLeft2).heading(Interpolator.piecewise().until(0.1192, Interpolator.constant(shootLeft2Segment1Heading)).until(0.93, Interpolator.tangent.reverse()).until(1, Interpolator.linear(shootLeft2Segment3Start, shootLeft2Segment3End)));
    }

    public Path intakeGarden() {
        return Paths.curve(shootLeft2, intakeGardenControl1, intakeGardenControl2, intakeGarden).heading(Interpolator.piecewise().until(0.5389, Interpolator.linear(intakeGardenSegment1Start, intakeGardenSegment1End)).until(1, Interpolator.constant(intakeGardenSegment2Heading)));
    }

    public Path shootGarden() {
        return Paths.line(shootGardenStart, shootGarden).linear(shootGardenStart, shootGarden);
    }

    public Path drivetoDoublePark() {
        return Paths.curve(shootGarden, drivetoDoubleParkControl1, drivetoDoublePark).heading(Interpolator.piecewise().until(0.28, Interpolator.linear(drivetoDoubleParkSegment1Start, drivetoDoubleParkSegment1End)).until(0.8288, Interpolator.tangent).until(1, Interpolator.linear(drivetoDoubleParkSegment3Start, drivetoDoubleParkSegment3End)));
    }

    public Path doubleParkSLOW() {
        return Paths.line(drivetoDoublePark, doubleParkSLOW).constant(doubleParkSLOW)
                .with(Constants.foresightConfig.maxPathSpeed.at(doubleParkSpeed)); // slow final push into the park
    }
}
