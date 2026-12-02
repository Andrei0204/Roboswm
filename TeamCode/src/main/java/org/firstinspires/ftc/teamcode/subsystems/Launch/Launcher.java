package org.firstinspires.ftc.teamcode.subsystems.Launch;

import static com.pedropathing.ivy.commands.Commands.infinite;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

/**
 * Flywheel (690 g). Call update() (tester()) once per loop.
 *
 * Control, in order:
 *  - more than BANG_BANG_RPM below target -> full power (spin-up, recovery after a volley)
 *  - more than BRAKE_OVER_RPM above target -> small brake (target dropped a lot)
 *  - otherwise: feedforward (kS + kV * target) + P + I, scaled by 12 V / battery,
 *    so the same command gives the same speed on a full or a tired battery.
 *
 * Measurement: the hub reports velocity in ~21 RPM steps for this motor, so the RPM used to
 * decide "ready to shoot" is measured from encoder ticks over SMOOTH_WINDOW_MS (~5 RPM steps).
 *
 * isReady(): the smooth RPM has been within READY_TOL_RPM of the target for READY_HOLD_MS.
 * Tracked all the time, so if the wheel is already steady when the driver presses,
 * the shot goes out instantly.
 */
@Config
public class Launcher {
    // Feedforward at NOMINAL_VOLTAGE: power = kS + kV * rpm.
    public static double kV = 0.00034;
    public static double kS = 0.0;
    // Feedback.
    public static double kP = 0.008;
    public static double kI = 0.0000;          // closes the steady error in ~1 s
    public static double I_ZONE_RPM = 200;    // integral only builds this close to target
    public static double I_MAX_POWER = 0.3;   // most the integral may add/remove

    public static double BANG_BANG_RPM = 50;
    public static double BRAKE_OVER_RPM = 170;
    public static double BRAKE_POWER = -0.1;

    public static double NOMINAL_VOLTAGE = 12;

    public static double READY_TOL_RPM = 20;
    public static long READY_HOLD_MS = 100;
    public static long SMOOTH_WINDOW_MS = 100;

    private static final double TICKS_PER_REV = 28;
    private static final double GEAR = 0.5; // wheel rev per motor rev

    private final DcMotorEx motor;
    private final VoltageSensor battery;

    private double target = 0;
    private double rpm = 0;        // hub velocity (fast, coarse) - used for control
    private double smoothRpm = 0;  // ticks over a window (slower, fine) - used for "ready"
    private double integral = 0;
    private long lastTime = 0;
    private long readySince = -1;

    private static final int BUF = 64;
    private final long[] bufT = new long[BUF];
    private final int[] bufPos = new int[BUF];
    private int bufHead = 0, bufCount = 0;

    private double voltage = 12;
    private long lastVoltageRead = 0;

    public Launcher(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, "launcherp");
        motor.setDirection(DcMotorSimple.Direction.REVERSE);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        battery = hardwareMap.voltageSensor.iterator().hasNext()
                ? hardwareMap.voltageSensor.iterator().next() : null;
    }

    // ------------------------------------------------------------------ API

    public void setTargetRPM(double rpm) {
        if (!Double.isNaN(rpm)) target = rpm;
    }

    public void updateshooting(double rpm) {
        setTargetRPM(rpm);
    }

    public void off() {
        setTargetRPM(0);
    }

    public double getTargetRPM() {
        return target;
    }

    /** Hub velocity in RPM (refreshed by update()). */
    public double getRPM() {
        return rpm;
    }

    /** RPM over the last SMOOTH_WINDOW_MS (refreshed by update()). */
    public double getSmoothRPM() {
        return smoothRpm;
    }

    /** Steady at the target: safe to shoot. */
    public boolean isReady() {
        return target != 0 && readySince >= 0
                && (System.nanoTime() - readySince) / 1_000_000L >= READY_HOLD_MS;
    }

    /** Same as isReady(), kept for the test OpModes. */
    public boolean atSpeed() {
        return isReady();
    }

    public Command periodic() {
        return infinite(this::update);
    }

    public void tester() {
        update();
    }

    // ------------------------------------------------------------------ loop

    private void update() {
        long now = System.nanoTime();
        measure(now);

        if (target != 0 && Math.abs(target - smoothRpm) <= READY_TOL_RPM) {
            if (readySince < 0) readySince = now;
        } else {
            readySince = -1;
        }

        if (target == 0) {
            motor.setPower(0);
            integral = 0;
            lastTime = 0;
            return;
        }

        double dt = lastTime == 0 ? 0.02 : Math.min((now - lastTime) / 1e9, 0.1);
        lastTime = now;
        double error = target - rpm;

        double power;
        if (error > BANG_BANG_RPM) {
            power = 1.0;
        } else if (error < -BRAKE_OVER_RPM) {
            power = BRAKE_POWER;
            integral = 0;
        } else {
            if (Math.abs(error) < I_ZONE_RPM && kI > 0) {
                double max = I_MAX_POWER / kI;
                integral = clamp(integral + error * dt, -max, max);
            }
            double ff = kS + kV * target;
            power = (ff + kP * error + kI * integral) * NOMINAL_VOLTAGE / readVoltage();
            power = Math.max(0, power);
        }
        motor.setPower(clamp(power, -1, 1));
    }

    private void measure(long now) {
        rpm = motor.getVelocity() / TICKS_PER_REV * 60.0 * GEAR;

        int pos = motor.getCurrentPosition();
        bufT[bufHead] = now;
        bufPos[bufHead] = pos;
        bufHead = (bufHead + 1) % BUF;
        if (bufCount < BUF) bufCount++;

        long windowNs = SMOOTH_WINDOW_MS * 1_000_000L;
        int newest = (bufHead - 1 + BUF) % BUF;
        int idx = newest;
        for (int i = 1; i < bufCount; i++) {
            idx = (newest - i + BUF) % BUF;
            if (now - bufT[idx] >= windowNs) break;
        }
        double dt = (now - bufT[idx]) / 1e9;
        smoothRpm = dt > 0.01 ? (pos - bufPos[idx]) / dt / TICKS_PER_REV * 60.0 * GEAR : rpm;
    }

    /** Battery voltage, re-read at most every 250 ms. */
    private double readVoltage() {
        if (battery == null) return NOMINAL_VOLTAGE;
        long now = System.nanoTime();
        if (now - lastVoltageRead > 250_000_000L) {
            double v = battery.getVoltage();
            if (v > 6) voltage = v;
            lastVoltageRead = now;
        }
        return voltage;
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
