package org.firstinspires.ftc.teamcode.opModes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "fastBlue2Tip", group = "Main")
public class fastBlue2Tip extends fastRed2Tip {

    @Override
    protected boolean isBlueAlliance() {
        return true;
    }
}