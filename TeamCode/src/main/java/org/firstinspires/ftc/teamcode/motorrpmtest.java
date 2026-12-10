package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp
@Config
public class motorrpmtest extends OpMode {
    DcMotorEx motor;

    public static double rpm = 0;              // AICI pui RPM-ul pe care il vrei
    public static double TICKS_PER_REV = 28;   // AICI pui ticks-urile motorului tau

    @Override
    public void init() {
        motor = hardwareMap.get(DcMotorEx.class, "testp");
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
    }

    @Override
    public void loop() {
        // RPM -> ticks pe secunda
        double ticksPerSecond = rpm * TICKS_PER_REV / 60.0;
        motor.setVelocity(ticksPerSecond);

        // citim cat merge de fapt
        double rpmReal = motor.getVelocity() / TICKS_PER_REV * 60.0;
        telemetry.addData("RPM tinta", rpm);
        telemetry.addData("RPM real", rpmReal);
        telemetry.update();
    }

}