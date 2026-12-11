package org.firstinspires.ftc.teamcode.teleop.systems.utils;

import java.lang.annotation.ElementType;
import java.lang.annotation.Retention;
import java.lang.annotation.RetentionPolicy;
import java.lang.annotation.Target;

/**
 * Marks a static field the Robot Settings opmode changes. StaticDefaults.resetAll(true) (used at the start of autos)
 * leaves these alone, so values set in Robot Settings survive an auto and carry into the teleop. The "Reset Static
 * Values" opmode (resetAll()) still resets them.
 */
@Retention(RetentionPolicy.RUNTIME)
@Target(ElementType.FIELD)
public @interface RobotSetting {
}
