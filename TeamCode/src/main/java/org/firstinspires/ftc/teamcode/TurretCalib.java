package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.Launch.Turret;

/**
 * Finds Turret.SERVO_CENTER WITHOUT an encoder, using marks, and checks the gear-ratio
 * turret degrees (Turret.degPerServoRange()) against what is measured.
 *
 * Put tape marks on the robot (or use the chassis edges): FRONT, LEFT (90 deg CCW seen from above)
 * and RIGHT (90 deg CW). The more exact the marks, the more exact the turret.
 *
 *   Dpad up/down   = move the servos +-0.05 (coarse)
 *   Dpad right/left = move +-0.002 (fine)
 *   A = "turret points exactly FRONT now"   (0 deg)
 *   X = "turret points exactly LEFT now"    (+90 deg)
 *   B = "turret points exactly RIGHT now"   (-90 deg)
 *
 * Check with the real Turret code (same math as Tele: SERVO_CENTER, SERVO_TRAVEL_DEG, REVERSED):
 *   Left bumper  = go to +90 (LEFT mark)
 *   Right bumper = go to -90 (RIGHT mark)
 *   Y            = go to 0   (FRONT mark)
 * Any dpad press goes back to moving by hand, starting from where the turret is.
 *
 * After A + X + B the telemetry shows the values to put in Turret. If the result says
 * REVERSED = true, set that too. Approach every mark from the SAME direction (e.g. always
 * from lower positions) so gear backlash does not change the result.
 */
@TeleOp(name = "Turret Calib", group = "Test")
public class TurretCalib extends LinearOpMode {

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        Turret t = new Turret(hardwareMap);

        telemetry.addLine("Press START: the servos go to 0.5.");
        telemetry.update();
        waitForStart();

        double pos = 0.5;
        boolean codeMode = false; // true = the angle buttons drive, through Turret's own code
        double front = Double.NaN, left = Double.NaN, right = Double.NaN;

        while (opModeIsActive()) {
            double goTo = Double.NaN;
            if (gamepad1.leftBumperWasPressed()) goTo = 90;
            if (gamepad1.rightBumperWasPressed()) goTo = -90;
            if (gamepad1.yWasPressed()) goTo = 0;
            if (!Double.isNaN(goTo)) {
                t.setTargetDegrees(goTo);
                codeMode = true;
            }

            double step = 0;
            if (gamepad1.dpadUpWasPressed()) step += 0.05;
            if (gamepad1.dpadDownWasPressed()) step -= 0.05;
            if (gamepad1.dpadRightWasPressed()) step += 0.002;
            if (gamepad1.dpadLeftWasPressed()) step -= 0.002;
            if (step != 0) codeMode = false;

            if (codeMode) {
                t.tester();
                pos = t.getServoPosition(); // so A / X / B and the dpad continue from here
            } else {
                pos = Math.max(0, Math.min(1, pos + step));
                t.setRawServo(pos);
            }

            if (gamepad1.aWasPressed()) front = pos;
            if (gamepad1.xWasPressed()) left = pos;
            if (gamepad1.bWasPressed()) right = pos;

            telemetry.addData("mode", codeMode
                    ? String.format("CODE: going to %+.0f deg", t.getTargetDegrees()) : "BY HAND (dpad)");
            telemetry.addData("servo position", "%.3f", pos);
            telemetry.addData("FRONT (A)", "%.3f", front);
            telemetry.addData("LEFT +90 (X)", "%.3f", left);
            telemetry.addData("RIGHT -90 (B)", "%.3f", right);

            if (!Double.isNaN(front) && !Double.isNaN(left) && !Double.isNaN(right) && left != right) {
                // deg per servo unit from the 180 deg between LEFT and RIGHT.
                double slope = 180.0 / (left - right); // negative = REVERSED
                boolean reversed = slope < 0;
                double range = Math.abs(slope);
                // How far FRONT is from halfway between LEFT and RIGHT (gear / mark error).
                double mid = (left + right) / 2;
                double frontErrDeg = (front - mid) * slope;
                telemetry.addLine("=== PUT IN Turret ===");
                telemetry.addData("SERVO_CENTER", "%.4f", front);
                telemetry.addData("deg per servo range: measured / from gears", "%.1f / %.1f",
                        range, Turret.degPerServoRange());
                telemetry.addData("REVERSED", reversed);
                telemetry.addData("reachable range", "%.0f .. %.0f deg",
                        -(reversed ? 1 - front : front) * range, (reversed ? front : 1 - front) * range);
                telemetry.addData("check: FRONT vs halfway L/R", "%.1f deg  (> 3 = marks off or servo not linear)",
                        frontErrDeg);
            }
            telemetry.addData("now in code", "CENTER %.4f  RANGE %.1f (gears)  REVERSED %s",
                    Turret.SERVO_CENTER, Turret.degPerServoRange(), Turret.REVERSED);
            telemetry.update();
        }
    }
}
