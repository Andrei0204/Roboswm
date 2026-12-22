package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
@Config
@TeleOp(name = "teleoptest", group = "Test")
public class teleoptest extends OpMode {
    public static double test=0.704;
    private ServoImplEx servo1, servo2;

    @Override
    public void init() {
        servo1 = hardwareMap.get(ServoImplEx.class, "tur1");
        servo2 = hardwareMap.get(ServoImplEx.class, "tur2");
        // Axon Mini MK2 full range, same as Turret.
        PwmControl.PwmRange axonRange = new PwmControl.PwmRange(500, 2500);
        servo1.setPwmRange(axonRange);
        servo2.setPwmRange(axonRange);
    }

    @Override
    public void loop() {
//        servo2.setPosition(test);
         servo1.setPosition(test);

    }
}
