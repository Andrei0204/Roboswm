package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp
@Config
public class motortest extends OpMode {
    DcMotor motor;
    public static double  pow =0;
    @Override
    public void init() {
        motor=hardwareMap.get(DcMotor.class,"pual");
    }

    @Override
    public void loop() {
        motor.setPower(pow);
    }
}
