package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

import org.firstinspires.ftc.teamcode.subsystems.Intake.IntakeSystem;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.Intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Intake.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.Launch.Gate;
import org.firstinspires.ftc.teamcode.subsystems.Launch.Pivot;
import org.firstinspires.ftc.teamcode.subsystems.RoboModules;
import org.firstinspires.ftc.teamcode.util.CommandOpMode;

/**
 * Shooter calibration bench. The robot does not drive and the turret is not powered.
 * All Launcher / Transfer constants can be changed live in FTC Dashboard.
 *
 * GAMEPAD 1
 *   X ................ flywheel on / off
 *   Dpad up/down ..... RPM  +/- 100
 *   Dpad right/left .. RPM  +/- 10
 *   Y / A ............ hood + / -
 *   Right bumper ..... hold = intake
 *   Left bumper ...... hold = reverse intake
 *   B ................ hold = transfer on its shooting PID, gate CLOSED (NO BALLS loaded!)
 *   Right trigger .... shoot (gate open + feed 400 ms, same as Tele)
 *
 * Dashboard Graph: rpm_raw, rpm_avg, rpm_target, power_x1000, transfer_vel, transfer_target.
 */
@Config
@TeleOp(name = "LauncherTestTele", group = "Test")
public class LauncherTestTele extends CommandOpMode {

    public static double TARGET_RPM = 2400;
    public static double HOOD = 0.5;

    private static final double RPM_MAX = 2900;
    private static final double HOOD_STEP = 0.005;

    private RoboModules r;
    private boolean flywheelOn = false;
    private boolean lastTrigger = false;
    /** True from gate open to gate close: intake in SHOOT. */
    private boolean shooting = false;
    private long lastLoopNs = 0;

    // ---- Feed log: what the transfer / intake did during each shot ----
    private boolean prevShooting = false;
    private final java.util.List<String> feedLog = new java.util.ArrayList<>();
    private long segStartNs = 0;
    private int segN = 0;
    private double segVelSum, segVelMin, segVelMax, segPowSum, segTrAmpSum, segInAmpSum;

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

        boolean transferTest = gamepad1.b && !shooting;
        IntakeSystem.State driver = gamepad1.right_bumper ? IntakeSystem.State.COLLECT
                : gamepad1.left_bumper ? IntakeSystem.State.REVERSE : IntakeSystem.State.OFF;
        r.is.set(transferTest || shooting ? IntakeSystem.State.SHOOT : driver);
        r.is.updatePid();

        logFeed();
        showTelemetry();
    }

    @Override
    public void stop() {
        r.l.off();
        r.l.tester();
        super.stop();
    }

    private void handleInput() {
        if (gamepad1.dpadUpWasPressed()) TARGET_RPM += 100;
        if (gamepad1.dpadDownWasPressed()) TARGET_RPM -= 100;
        if (gamepad1.dpadRightWasPressed()) TARGET_RPM += 10;
        if (gamepad1.dpadLeftWasPressed()) TARGET_RPM -= 10;
        if (gamepad1.yWasPressed()) HOOD += HOOD_STEP;
        if (gamepad1.aWasPressed()) HOOD -= HOOD_STEP;

        TARGET_RPM = clamp(TARGET_RPM, 0, RPM_MAX);
        HOOD = clamp(HOOD, Pivot.MIN, Pivot.MAX);

        if (gamepad1.xWasPressed()) flywheelOn = !flywheelOn;

        boolean trigger = gamepad1.right_trigger > 0.2;
        if (trigger && !lastTrigger && !shooting) Scheduler.schedule(launch());
        lastTrigger = trigger;
    }

    /**
     * Collects, for every shot (gate open), the transfer speed / power and the current of
     * the transfer and intake motors. Shows where the balls stop: a motor that spins fast with
     * low current turns in the air (ball not touching), one that is slow with high current is
     * pushing against something.
     */
    private void logFeed() {
        long now = System.nanoTime();
        if (shooting) {
            if (!prevShooting) {
                feedLog.clear(); // new shot
                segStartNs = now;
                segN = 0;
                segVelSum = segPowSum = segTrAmpSum = segInAmpSum = 0;
                segVelMin = Double.MAX_VALUE;
                segVelMax = -Double.MAX_VALUE;
            }
            double v = r.tr.getVelocity();
            segVelSum += v;
            segVelMin = Math.min(segVelMin, v);
            segVelMax = Math.max(segVelMax, v);
            segPowSum += r.tr.getPower();
            segTrAmpSum += r.tr.getCurrentA();
            segInAmpSum += r.i.getCurrentA();
            segN++;
        } else if (prevShooting && segN > 0) {
            feedLog.add(String.format("%dms vel avg %.0f (min %.0f max %.0f) pow %.2f | transfer %.1fA intake %.1fA",
                    (now - segStartNs) / 1_000_000L, segVelSum / segN, segVelMin, segVelMax,
                    segPowSum / segN, segTrAmpSum / segN, segInAmpSum / segN));
        }
        prevShooting = shooting;
    }

    /** Open gate + intake SHOOT, wait 400 ms, close gate. Same as Tele.launch(). */
    private Command launch() {
        return sequential(
                instant(() -> {
                    r.g.setMode(Gate.Mode.OPEN);
                    shooting = true;
                }),
                waitMs(400),
                instant(() -> {
                    r.g.setMode(Gate.Mode.CLOSE);
                    shooting = false;
                })
        );
    }

    private void showTelemetry() {
        long now = System.nanoTime();
        double loopMs = lastLoopNs == 0 ? 0 : (now - lastLoopNs) / 1e6;
        lastLoopNs = now;

        double kvSug = r.l.suggestKV();
        telemetry.addLine("=== FLYWHEEL ===");
        telemetry.addData("flywheel", flywheelOn ? "ON" : "OFF (press X)");
        telemetry.addData("target / avg / raw", "%.0f / %.0f / %.0f",
                r.l.getTargetRPM(), r.l.getSmoothRPM(), r.l.getRPM());
        telemetry.addData("error (target - avg)", "%+.0f", r.l.getTargetRPM() - r.l.getSmoothRPM());
        telemetry.addData("ripple (max-min)", "%.0f rpm", r.l.getRipple());
        telemetry.addData("READY", r.l.isReady());
        telemetry.addData("power / integral part", "%.3f / %+.3f", r.l.getPower(), r.l.getIntegralPower());
        telemetry.addData("battery", "%.2f V", r.l.getVoltage());
        telemetry.addData("power at 12 V", "%.3f", r.l.getPowerAtNominal());
        telemetry.addData("kV suggested", Double.isNaN(kvSug) ? "- (not steady / maxed out)" : String.format("%.6f", kvSug));

        telemetry.addLine("=== TRANSFER ===");
        telemetry.addData("velocity / target", "%.1f / %.1f plate rpm", r.tr.getVelocity(), r.tr.getTargetRpm());
        telemetry.addData("power / PID on", "%.2f / %b", r.tr.getPower(), r.tr.isShooting());
        telemetry.addData("error (target - real)", "%+.1f", r.tr.getTargetRpm() - r.tr.getVelocity());

        telemetry.addLine("=== INTAKE ===");
        telemetry.addData("rpm real / target", "%.1f / %.1f plate rpm", r.i.getRpm(), r.i.getTargetRpm());
        telemetry.addData("error (target - real)", "%+.1f", r.i.getTargetRpm() - r.i.getRpm());
        telemetry.addData("power / calibrated", "%.2f / %b", r.i.getPower(), Intake.isCalibrated());

        telemetry.addLine("=== LAST SHOT ===");
        for (int i = 0; i < feedLog.size(); i++) telemetry.addData("feed #" + (i + 1), feedLog.get(i));
        if (shooting)
            telemetry.addData("feed now", "transfer %.0f ticks/s pow %.2f %.1fA | intake %.1fA",
                    r.tr.getVelocity(), r.tr.getPower(), r.tr.getCurrentA(), r.i.getCurrentA());
        telemetry.addData("hood", "%.3f", HOOD);
        telemetry.addData("loop", "%.1f ms", loopMs);

        // Plain numbers for the Dashboard Graph tab.
        telemetry.addData("rpm_raw", r.l.getRPM());
        telemetry.addData("rpm_avg", r.l.getSmoothRPM());
        telemetry.addData("rpm_target", r.l.getTargetRPM());
        telemetry.addData("power_x1000", r.l.getPower() * 1000);
        telemetry.addData("transfer_vel", r.tr.getVelocity());
        telemetry.addData("transfer_target", r.tr.isShooting() ? r.tr.getTargetRpm() : 0);
        telemetry.addData("intake_rpm", r.i.getRpm());
        telemetry.addData("intake_target", r.i.getTargetRpm());
        telemetry.update();
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
