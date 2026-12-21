package org.firstinspires.ftc.teamcode.opmodes.sotm;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.util.Alliance;

@TeleOp(name = "跑打标定 Blue", group = "sotm")
public class SotmCalibrationBlue extends SotmCalibration {
    @Override
    protected Alliance alliance() {
        return Alliance.BLUE;
    }
}
