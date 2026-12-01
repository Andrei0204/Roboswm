package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.behaviors.ConflictBehavior;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.Launch.Gate;
import org.firstinspires.ftc.teamcode.subsystems.RoboModules;
import org.firstinspires.ftc.teamcode.subsystems.Tele;
import org.firstinspires.ftc.teamcode.util.CommandOpMode;

/**
 * Launcher test: set any flywheel speed by hand and shoot. The robot does not drive.
 *
 * Set the speed from the gamepad, or type it into FTC Dashboard (LauncherTestTele > TARGET_RPM).
 *
 * GAMEPAD 1
 *   Dpad up/down ..... RPM  +/- 100
 *   Dpad right/left .. RPM  +/- 10
 *   X ................ flywheel on / off
 *   Y / A ............ hood + / -
 *   Right bumper ..... hold = intake
 *   Left bumper ...... hold = reverse intake
 *   Right trigger .... shoot (gate open + feed)
 */
@Config
@TeleOp(name = "LauncherTestTele", group = "Test")
public class LauncherTestTele extends CommandOpMode {

    public static double TARGET_RPM = 2400;
    public static double HOOD = 0.55;

    private static final double RPM_MAX = 6000;
    private static final double RPM_BIG_STEP = 100, RPM_SMALL_STEP = 10;
    // Same limits Pivot.set() enforces.
    private static final double HOOD_MIN = 0.43, HOOD_MAX = 0.62;
    private static final double HOOD_STEP = 0.005;

    private RoboModules r;
    private boolean flywheelOn = false;
    private boolean feeding = false;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        Scheduler.reset();
        r = new RoboModules(hardwareMap);
    }

    @Override
    public void loop() {
        Scheduler.execute();
        handleInput();

        r.l.setTargetRPM(flywheelOn ? TARGET_RPM : 0);
        r.l.tester();
        r.p.setPos(HOOD);
        r.p.tester();

        r.is.set(feeding ? 2 : gamepad1.right_bumper ? 1 : gamepad1.left_bumper ? 4 : 0);
        r.is.updatePid(); // runs the transfer velocity PID while feeding

        showTelemetry();
    }

    @Override
    public void stop() {
        r.l.off();
        r.l.tester();
        super.stop();
    }

    private void handleInput() {
        if (gamepad1.dpadUpWasPressed()) TARGET_RPM += RPM_BIG_STEP;
        if (gamepad1.dpadDownWasPressed()) TARGET_RPM -= RPM_BIG_STEP;
        if (gamepad1.dpadRightWasPressed()) TARGET_RPM += RPM_SMALL_STEP;
        if (gamepad1.dpadLeftWasPressed()) TARGET_RPM -= RPM_SMALL_STEP;
        if (gamepad1.yWasPressed()) HOOD += HOOD_STEP;
        if (gamepad1.aWasPressed()) HOOD -= HOOD_STEP;

        // Also clamps values typed into the dashboard.
        TARGET_RPM = clamp(TARGET_RPM, 0, RPM_MAX);
        HOOD = clamp(HOOD, HOOD_MIN, HOOD_MAX);

        if (gamepad1.xWasPressed()) flywheelOn = !flywheelOn;
        if (gamepad1.right_trigger > 0.2) Scheduler.schedule(launch());
    }

    /** Gate open + feed for Tele.LAUNCH_MS, then close. Re-scheduling while running is ignored. */
    private Command launch() {
        return sequential(
                r.g.setcom(Gate.Mode.OPEN),
                waitMs(70),
                instant(() -> { feeding = true; r.l.shootBoost(); }),
                waitMs(Tele.LAUNCH_MS),
                r.g.setcom(Gate.Mode.CLOSE),
                instant(() -> feeding = false)
        )
                .requiring(r.g)
                .setPriority(10)
                .setConflictBehavior(ConflictBehavior.CANCEL);
    }

    private void showTelemetry() {
        double rpm = r.l.getRPM();
        telemetry.addData("Flywheel", flywheelOn ? "ON" : "OFF (press X)");
        telemetry.addData("Set RPM", "%.0f", TARGET_RPM);
        // Plain numbers so the dashboard can graph them.
        telemetry.addData("targetRPM", r.l.getTargetRPM());
        telemetry.addData("actualRPM", rpm);
        telemetry.addData("Status", !flywheelOn ? "-" : r.l.atSpeed() ? "AT SPEED" : "spinning");
        telemetry.addData("Hood", "%.3f", HOOD);
        telemetry.update();
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
