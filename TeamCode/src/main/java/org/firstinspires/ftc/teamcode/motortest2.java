
package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

@Config
@TeleOp(name = "motortest motor Config", group = "Test")
public class motortest2 extends LinearOpMode {

    public static double powrr1 = 0.25;
    public static double powrr2 = 0.25;

    private DcMotor motor1, motor2;

    @Override
    public void runOpMode() {

        motor1 = hardwareMap.get(DcMotor.class, "transferp");
        motor2 = hardwareMap.get(DcMotor.class, "intake");

        FtcDashboard dashboard = FtcDashboard.getInstance();

        telemetry.addData("Status", "Hood initialized");
        telemetry.addData("Position", powrr1);
        telemetry.addData("Position2", powrr2);
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            motor1.setPower(powrr1);
            motor2.setPower(powrr2);

            telemetry.addData("power", powrr1);
            telemetry.addData("power2", powrr2);
            telemetry.update();

            idle();
        }
    }
}
