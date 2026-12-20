package org.firstinspires.ftc.teamcode.pedro.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Blue copy of A_RedSoloTwoTip: same routine, every pose mirrored (x -> fieldWidth - x, heading -> 180 - heading). Edit A_RedSoloTwoTip. */
@Autonomous(name = "A_BlueSoloTwoTip", group = "Autonomous")
public class A_BlueSoloTwoTip extends A_RedSoloTwoTip {
    @Override
    protected boolean isRedAlliance() {
        return false;
    }
}
