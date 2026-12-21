package org.firstinspires.ftc.teamcode.opmodes.sotm;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.util.Alliance;

@TeleOp(name = "跑打 Red", group = "sotm")
public class SotmTeleOpRed extends SotmTeleOp {
    @Override
    protected Alliance alliance() {
        return Alliance.RED;
    }
}
