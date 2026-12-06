package org.firstinspires.ftc.teamcode.teleop.systems.utils;

import static org.firstinspires.ftc.teamcode.teleop.systems.utils.GlobalVars.isRed;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.configurables.annotations.IgnoreConfigurable;

/**
 * Field points (inches, same frame as the localizer): the points the Shooter aims at, and the
 * relocalize pose for the competition teleops.
 * There are two goal points per alliance, RIGHT and LEFT. Only red is tuned: blue uses the same point
 * mirrored across the field's center line (x -> fieldWidth - x, same y).
 */
@Configurable
public class GoalTargets {
    public static double redRightX = 60;
    public static double redRightY = 51;
    public static double redLeftX = 60;
    public static double redLeftY = 91;
    public static final double redRightXDefault = redRightX;
    public static final double redRightYDefault = redRightY;
    public static final double redLeftXDefault = redLeftX;
    public static final double redLeftYDefault = redLeftY;


    public static double fieldWidth = 141.5; // inches

    // Which goal point is in use. The competition teleops switch it with gamepad2.
    // The Shooter constructor resets it to RIGHT, so a previous opmode's choice doesn't carry over.
    @IgnoreConfigurable public static boolean leftSide = false;

    /** Goal x for the current alliance and side. */
    public static double goalX() {
        double redX = leftSide ? redLeftX : redRightX;
        return isRed ? redX : fieldWidth - redX;
    }

    /** Goal y for the current side (the mirror keeps y). */
    public static double goalY() {
        return leftSide ? redLeftY : redRightY;
    }

    // -------------- Relocalize pose --------------
    // Where the robot is when the driver presses share in the competition teleops (field inches, heading in degrees).
    // Red is tuned, blue is mirrored: x -> fieldWidth - x, heading -> 180 - heading.
    public static double redRelocalizeX = 6.5;
    public static double redRelocalizeY = 70.75;
    public static double redRelocalizeHeading = 0;

    public static double relocalizeX() {
        return isRed ? redRelocalizeX : fieldWidth - redRelocalizeX;
    }

    public static double relocalizeY() {
        return redRelocalizeY;
    }

    public static double relocalizeHeading() {
        return isRed ? redRelocalizeHeading : 180 - redRelocalizeHeading;
    }

    public static double redRelocalizeXOnGoal = 37.2;
    public static double redRelocalizeYOnGoal = 70.75;
    public static double redRelocalizeHeadingOnGoal = 0;

    public static double relocalizeXOnGoal() {
        return isRed ? redRelocalizeXOnGoal : fieldWidth - redRelocalizeXOnGoal;
    }

    public static double relocalizeYOnGoal() {
        return redRelocalizeYOnGoal;
    }

    public static double relocalizeHeadingOnGoal() {
        return isRed ? redRelocalizeHeadingOnGoal : 180 - redRelocalizeHeadingOnGoal;
    }

    public static double redRelocalizeXLeftCorner = 6.5;
    public static double redRelocalizeYLeftCorner = 135.8;
    public static double redRelocalizeHeadingLeftCorner = 0;

    public static double relocalizeXLeftCorner() {
        return isRed ? redRelocalizeXLeftCorner : fieldWidth - redRelocalizeXLeftCorner;
    }

    public static double relocalizeYLeftCorner() {
        return redRelocalizeYLeftCorner;
    }

    public static double relocalizeHeadingLeftCorner() {
        return isRed ? redRelocalizeHeadingLeftCorner : 180 - redRelocalizeHeadingLeftCorner;
    }

    public static double redRelocalizeXRightCorner = 6.5;
    public static double redRelocalizeYRightCorner = 5.7;
    public static double redRelocalizeHeadingRightCorner = 0;

    public static double relocalizeXRightCorner() {
        return isRed ? redRelocalizeXRightCorner : fieldWidth - redRelocalizeXRightCorner;
    }

    public static double relocalizeYRightCorner() {
        return redRelocalizeYRightCorner;
    }

    public static double relocalizeHeadingRightCorner() {
        return isRed ? redRelocalizeHeadingRightCorner : 180 - redRelocalizeHeadingRightCorner;
    }

    public void setRedRightX(double x) {
        redRightX = x;
    }

    public static void resetGoalTargets() {
        redRightX = redRightXDefault;
        redRightY = redRightYDefault;
        redLeftX = redLeftXDefault;
        redLeftY = redLeftYDefault;
    }
}
