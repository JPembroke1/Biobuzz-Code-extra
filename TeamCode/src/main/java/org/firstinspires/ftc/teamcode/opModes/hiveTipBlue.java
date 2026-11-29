package org.firstinspires.ftc.teamcode.opModes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "hiveTipBlue", group = "Main")
public class hiveTipBlue extends hiveTipRed {

    @Override
    protected boolean isBlueAlliance() {
        return true;
    }
}