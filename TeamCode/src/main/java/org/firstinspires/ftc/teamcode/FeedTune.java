package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.Intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Intake.Transfer;

/**
 * Calibrates the intake + transfer plate speed (Intake.VEL / Transfer.VEL). Run it WITHOUT balls.
 *
 * STEP 1 - ticks per plate turn (in INIT, motors off):
 *   Press Y (zero), turn ONE intake plate exactly 1 turn by hand in the shooting direction,
 *   read "intake ticks" -> Intake.VEL.ticksPerPlateRev. Same for a transfer plate -> Transfer.VEL.
 *   If the number is negative: set encoderReversed = true and use the positive value.
 *
 * STEP 2 - kV (after START, POWER mode):
 *   Dpad up/down = power +-0.05 on both. At ~0.6 power, wait 2 s, read "suggest kV" for each,
 *   put it in VEL.kV (do it at 2-3 powers and take the average).
 *
 * STEP 3 - check (A = RPM mode):
 *   Dpad up/down = target +-1 plate rpm. Both rows must show the same rpm as the target.
 *   Too slow to reach it -> raise kP. Oscillates -> lower kP. Small steady error -> small kI (0.01..0.05).
 */
@TeleOp(name = "Feed Tune", group = "Test")
public class FeedTune extends LinearOpMode {

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class))
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        Intake in = new Intake(hardwareMap);
        Transfer tr = new Transfer(hardwareMap);

        double zeroIn = in.getTicks(), zeroTr = tr.getTicks();
        while (opModeInInit()) {
            if (gamepad1.y) { zeroIn = in.getTicks(); zeroTr = tr.getTicks(); }
            telemetry.addLine("Y = zero, then turn ONE plate exactly one turn by hand.");
            telemetry.addData("intake ticks", "%.0f", in.getTicks() - zeroIn);
            telemetry.addData("transfer ticks", "%.0f", tr.getTicks() - zeroTr);
            telemetry.update();
        }

        boolean rpmMode = false;
        double power = 0.3, target = 10;

        while (opModeIsActive()) {
            if (gamepad1.aWasPressed()) rpmMode = !rpmMode;
            if (gamepad1.dpadUpWasPressed()) { if (rpmMode) target += 1; else power += 0.05; }
            if (gamepad1.dpadDownWasPressed()) { if (rpmMode) target -= 1; else power -= 0.05; }
            power = Math.max(-1, Math.min(1, power));

            if (rpmMode) {
                in.setRpm(target);
                tr.setRpm(target);
            } else {
                in.set(power);
                tr.set(power);
            }
            in.update();
            tr.update();

            telemetry.addData("mode (A)", rpmMode ? "RPM  target %.1f" : "POWER  %.2f", rpmMode ? target : power);
            telemetry.addData("intake   rpm / power", "%.1f / %.2f   suggest kV %.5f",
                    in.getRpm(), in.getPower(), in.suggestKv());
            telemetry.addData("transfer rpm / power", "%.1f / %.2f   suggest kV %.5f",
                    tr.getVelocity(), tr.getPower(), tr.suggestKv());
            if (rpmMode && !Intake.isCalibrated())
                telemetry.addLine("INTAKE NOT CALIBRATED: it runs at Intake.UNCALIBRATED_POWER");
            telemetry.addData("in_rpm", in.getRpm());
            telemetry.addData("tr_rpm", tr.getVelocity());
            telemetry.addData("target", rpmMode ? target : 0);
            telemetry.update();
        }
        in.set(0);
        tr.set(0);
    }
}
