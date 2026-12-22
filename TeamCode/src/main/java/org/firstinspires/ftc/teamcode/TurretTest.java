package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.Launch.Turret;

/**
 * Turret tester: set TurretTest.TARGET_DEG in FTC Dashboard and the turret goes there.
 * 0 = robot forward, positive = counter-clockwise seen from above.
 * The angle is limited like in Tele (Turret.MIN_DEG..MAX_DEG and what the servos can reach).
 *
 * Gamepad 1 (optional): dpad up/down +-10 deg, dpad right/left +-1 deg, A = back to 0.
 */
@Config
@TeleOp(name = "Turret Test", group = "Test")
public class TurretTest extends OpMode {

    /** Desired turret angle, degrees. Change it live in FTC Dashboard. */
    public static double TARGET_DEG = 0;

    private Turret turret;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        turret = new Turret(hardwareMap);
        telemetry.addLine("Press START: the turret goes to TARGET_DEG.");
        telemetry.update();
    }

    @Override
    public void loop() {
        if (gamepad1.dpadUpWasPressed()) TARGET_DEG += 10;
        if (gamepad1.dpadDownWasPressed()) TARGET_DEG -= 10;
        if (gamepad1.dpadRightWasPressed()) TARGET_DEG += 1;
        if (gamepad1.dpadLeftWasPressed()) TARGET_DEG -= 1;
        if (gamepad1.aWasPressed()) TARGET_DEG = 0;

        turret.setTargetDegrees(TARGET_DEG);
        turret.tester();

        double sent = turret.getTargetDegrees();
        telemetry.addData("desired deg (dashboard)", "%.1f", TARGET_DEG);
        telemetry.addData("commanded deg (after limits)", "%.1f%s", sent,
                Math.abs(sent - TARGET_DEG) > 0.01 ? "  (LIMITED)" : "");
        telemetry.addData("servo position (both)", "%.4f", turret.getServoPosition());
        telemetry.addData(turret.hasEncoder() ? "actual deg (encoder)" : "estimated deg (no encoder)",
                "%.1f", turret.getRawAngleDegrees());
        telemetry.addData("at target", turret.atTarget());
        telemetry.addData("limits", "%.0f .. %.0f deg  (servos reach %.0f .. %.0f)",
                Turret.MIN_DEG, Turret.MAX_DEG, Turret.servoMinDeg(), Turret.servoMaxDeg());
        telemetry.addData("deg per servo range (gears)", "%.1f", Turret.degPerServoRange());
        telemetry.update();
    }
}
