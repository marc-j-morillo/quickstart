package org.firstinspires.ftc.teamcode.teleop.systems.Shooter;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

/**
 * Hood: two servos on one hood. "hoodPollen" plus "hoodPollen2", which is mounted mirrored, so it runs in the
 * opposite direction (same position command, reversed). hoodPollen2 is optional: without it in the robot config
 * only hoodPollen moves.
 */
@Configurable
public class HoodPollen {
    // Hood travel limits (servo position), every command is clamped to these.
    // Same limits as ActuallyEverythingManualTest / ActuallyEverythingTest (HoodTest uses 0.3, double check on the robot).
    public static double hoodMin = .45;
    public static double hoodMax = .95;
    public static boolean hoodReverse = false; // hoodPollen2 always turns the opposite way to hoodPollen

    // -------------- Second servo --------------
    public static String hood2Name = "hoodPollen2";
    public static boolean hood2Enabled = true; // false = leave hoodPollen2 unpowered (e.g. to line it up by hand)
    // Added to hoodPollen2's command only, so the two servos don't fight if their horns aren't lined up exactly
    public static double hood2Trim = 0.025;

    public Servo hoodPollen;
    public Servo hoodPollen2; // null if not in the robot config

    public HoodPollen(HardwareMap hardwareMap) {
        hoodPollen = hardwareMap.get(Servo.class, "hoodPollen");
        hoodPollen.setDirection(hoodReverse ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);

        hoodPollen2 = hardwareMap.tryGet(Servo.class, hood2Name);
        if (hoodPollen2 != null) {
            hoodPollen2.setDirection(hoodReverse ? Servo.Direction.FORWARD : Servo.Direction.REVERSE);
        }
    }

    public void update(double hoodTargetPosition) {
        double position = clamp(hoodTargetPosition);
        hoodPollen.setPosition(position);
        if (hoodPollen2 != null && hood2Enabled) hoodPollen2.setPosition(Range.clip(position + hood2Trim, 0, 1));
    }

    public static double clamp(double hoodPosition) {
        return Range.clip(hoodPosition, hoodMin, hoodMax);
    }
}
