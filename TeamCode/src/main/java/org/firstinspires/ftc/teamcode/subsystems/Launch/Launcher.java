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
 * Flywheel (690 g), driven by two motors. Call tester() once per loop.
 *
 * TWO MOTORS: both turn the same flywheel, so they always get the same power. The speed is
 * read from "launcherp" only (they are mechanically linked, so both turn at the same speed);
 * the second motor does not need an encoder cable.
 * kV, kS and kP below were measured with ONE motor: calibrate them again.
 *
 * MEASUREMENT
 *  - rawRpm: hub velocity. The hub measures it itself, so it has no timing error from our loop,
 *    but it comes in ~21 RPM steps. Used for control and for spotting a ball (sudden drop).
 *  - avgRpm: mean of rawRpm over AVG_WINDOW_MS. The steps average out, so this is the
 *    precise speed. Used for "ready".
 *    (The old code divided encoder ticks by our own loop time; 1 ms of loop jitter was already
 *    ~24 RPM of error, as big as the ready tolerance.)
 *
 * CONTROL (all power terms scaled by NOMINAL_VOLTAGE / battery, so a fresh or tired
 * battery gives the same speed):
 *  - more than BANG_BANG_RPM below target -> full power (spin-up, recovery after a ball)
 *  - more than BRAKE_OVER_RPM above target -> BRAKE_POWER
 *  - otherwise power = kS + kV*target + kP*error + kI*integral
 *    kI removes the steady error that friction / a warm motor leave (the old code had kI = 0).
 *
 * READY: avgRpm within READY_TOL_RPM of the target, without a break, for READY_HOLD_MS.
 */
@Config
public class Launcher {
    // ---- Feedforward at NOMINAL_VOLTAGE: power = kS + kV * rpm (calibration step 1) ----
    // Best line through the measured points (2180 rpm 0.790, 2376 rpm 0.891, 2636 rpm 0.978).
    // kS is negative only because this line is fitted to 2100..2700 rpm; it is never used below that.
    public static double kV = 0.000408;
    public static double kS = -0.092;
    // ---- Feedback (calibration step 2) ----
    // 0.001..0.004 all held steady on the robot (no oscillation); the highest one recovers
    // fastest after a ball. With it the steady error is ~4 rpm, so no integral is needed.
    public static double kP = 0.004;
    public static double kI = 0.0;
    /** The integral only grows this close to the target (not during spin-up / recovery). */
    public static double I_ZONE_RPM = 60;
    /** The most power the integral may add or remove. */
    public static double I_MAX_POWER = 0.1;

    public static double BANG_BANG_RPM = 100;
    public static double BRAKE_OVER_RPM = 250;
    public static double BRAKE_POWER = -0.1;

    public static double NOMINAL_VOLTAGE = 12;
    /**
     * Most voltage the motors ever get (power capped at MAX_VOLTS / battery). Full power after a
     * ball is then the same on a 13 V and a 12 V battery, so the balls after the first leave the
     * same way on any charge. 0 = no cap (full battery voltage).
     */
    public static double MAX_VOLTS = 14.0;
    /**
     * Battery read this often; filtered so one sag under load does not jerk the power.
     * A volley lasts ~450 ms and the battery sags during it, so the filter must follow within
     * ~100 ms (the old 100 ms / 0.3 took ~300 ms and was still using the pre-volley voltage).
     */
    public static long VOLTAGE_READ_MS = 40;
    public static double VOLTAGE_FILTER = 0.5;
    /**
     * A new power is only sent to the motors when it differs from the last one sent by at least
     * this much (each write is a ~2 ms hub command, x2 motors). The speed loop corrects the small
     * leftover. 0 = send every loop. Stopping (power 0) is always sent right away.
     */
    public static double POWER_DEADBAND = 0.005;
    /** Less recovery voltage than this (volts above what holding the target needs) = warn. */
    public static double LOW_HEADROOM_VOLTS = 1.0;

    // ---- Ready (calibration step 2) ----
    // Measured at steady speed: average within ~5 rpm, hub steps 21 rpm. 15 is tight but safe.
    public static double READY_TOL_RPM = 15;
    public static long READY_HOLD_MS = 120;
    public static long AVG_WINDOW_MS = 100;

    private static final double TICKS_PER_REV = 28;
    private static final double GEAR = 0.5; // wheel rev per motor rev

    private final DcMotorEx motor, motor2;
    private final VoltageSensor battery;

    private double target = 0;
    private double rawRpm = 0;
    private double avgRpm = 0;
    private double ripple = 0;      // max - min of rawRpm over the window (noise / oscillation)
    private double integral = 0;
    private double lastPower = 0;   // power actually sent to the motors
    private boolean powerSent = false;
    private double lastMaxPower = 1;
    private long lastTime = 0;
    private long readySince = -1;
    private boolean readyNow = false;

    private static final int BUF = 128;
    private final long[] bufT = new long[BUF];
    private final double[] bufRpm = new double[BUF];
    private int bufHead = 0, bufCount = 0;

    private double voltage = NOMINAL_VOLTAGE;
    private double minRawVoltage = Double.NaN;
    private long lastVoltageRead = 0;
    private boolean voltageValid = false;

    public Launcher(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, "launcherp");
        motor.setDirection(DcMotorSimple.Direction.REVERSE);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // Same direction as the first motor. If they fight each other (flywheel barely moves,
        // motors get hot), change this one to FORWARD.
        motor2 = hardwareMap.get(DcMotorEx.class, "launcherp2");
        motor2.setDirection(DcMotorSimple.Direction.REVERSE);
        motor2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        battery = hardwareMap.voltageSensor.iterator().hasNext()
                ? hardwareMap.voltageSensor.iterator().next() : null;
    }

    // ------------------------------------------------------------------ API

    public void setTargetRPM(double rpm) {
        if (Double.isNaN(rpm)) return;
        if (Math.abs(rpm - target) > I_ZONE_RPM) integral = 0; // new speed: old correction no longer fits
        target = rpm;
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

    /** Hub velocity in RPM (fast, ~21 RPM steps). */
    public double getRPM() {
        return rawRpm;
    }

    /** Mean RPM over AVG_WINDOW_MS (precise, ~50 ms behind). */
    public double getSmoothRPM() {
        return avgRpm;
    }

    /** max - min of the hub RPM over AVG_WINDOW_MS. Big = the speed is oscillating. */
    public double getRipple() {
        return ripple;
    }

    public double getPower() {
        return lastPower;
    }

    /** Filtered battery voltage used for compensation. */
    public double getVoltage() {
        return voltage;
    }

    /** Volts the motors need to just hold the target speed (feedforward, no ball). */
    public double getHoldVolts() {
        return target <= 0 ? 0 : (kS + kV * target) * NOMINAL_VOLTAGE;
    }

    /**
     * Volts the motors can get above what holding the target needs: this is all that spins the
     * flywheel back up after a ball. Small = the balls after the first leave slower.
     */
    public double getHeadroomVolts() {
        double avail = MAX_VOLTS > 0 ? Math.min(MAX_VOLTS, voltage) : voltage;
        return avail - getHoldVolts();
    }

    /** True when the battery is too low to recover properly at the current target. */
    public boolean isBatteryLow() {
        return target > 0 && voltageValid && getHeadroomVolts() < LOW_HEADROOM_VOLTS;
    }

    /** Starts a new lowest-battery-voltage measurement (call at the start of a shot). */
    public void resetMinVoltage() {
        minRawVoltage = Double.NaN;
    }

    /** Lowest unfiltered battery voltage read since resetMinVoltage(). */
    public double getMinVoltage() {
        return minRawVoltage;
    }

    /** Power the integral adds right now. */
    public double getIntegralPower() {
        return kI * integral;
    }

    /** Steady at the target: safe to shoot. */
    public boolean isReady() {
        return readyNow;
    }

    /**
     * Ready, and the steady stretch started after tNanos. Used after a ball goes through:
     * the average lags, so plain isReady() can still be true from before the ball.
     */
    public boolean isReadySince(long tNanos) {
        if (!readyNow) return false;
        if (readySince >= tNanos) return true;
        // The average never left the tolerance (small dip): ready once the whole window
        // plus the hold time comes from after tNanos.
        return System.nanoTime() - tNanos >= (AVG_WINDOW_MS + READY_HOLD_MS) * 1_000_000L;
    }

    /** Same as isReady(), kept for the test OpModes. */
    public boolean atSpeed() {
        return isReady();
    }

    /** Power being used right now, converted to what it would be on a NOMINAL_VOLTAGE battery. */
    public double getPowerAtNominal() {
        return lastPower * voltage / NOMINAL_VOLTAGE;
    }

    /**
     * kV that would hold the current speed with no feedback, from the power used right now.
     * Only meaningful when the speed is steady and the power is not maxed out. NaN otherwise.
     */
    public double suggestKV() {
        if (avgRpm < 300 || lastPower <= 0 || lastPower >= lastMaxPower - 0.001 || ripple > 60) return Double.NaN;
        return (getPowerAtNominal() - kS) / avgRpm;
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

        boolean inTol = target != 0 && Math.abs(target - avgRpm) <= READY_TOL_RPM;
        if (inTol) {
            if (readySince < 0) readySince = now;
        } else {
            readySince = -1;
        }
        readyNow = inTol && (now - readySince) / 1_000_000L >= READY_HOLD_MS;

        if (target == 0) {
            setPower(0);
            integral = 0;
            lastTime = 0;
            return;
        }

        double dt = lastTime == 0 ? 0 : Math.min((now - lastTime) / 1e9, 0.1);
        lastTime = now;
        double error = target - rawRpm;
        double volts = readVoltage();
        double comp = NOMINAL_VOLTAGE / volts;
        double maxPower = MAX_VOLTS > 0 ? Math.min(1.0, MAX_VOLTS / volts) : 1.0;
        lastMaxPower = maxPower;

        double power;
        if (error > BANG_BANG_RPM) {
            power = maxPower;                 // integral kept as it is (not grown, not dropped)
        } else if (error < -BRAKE_OVER_RPM) {
            power = BRAKE_POWER;
        } else {
            if (kI > 0 && Math.abs(error) < I_ZONE_RPM) {
                double max = I_MAX_POWER / kI;
                integral = clamp(integral + error * dt, -max, max);
            }
            power = (kS + kV * target + kP * error + kI * integral) * comp;
            power = Math.max(0, power);
        }
        setPower(clamp(power, -1, maxPower));
    }

    /** Sends p to both motors, unless it is within POWER_DEADBAND of what they already have. */
    private void setPower(double p) {
        boolean stop = p == 0 && lastPower != 0;
        if (powerSent && !stop && Math.abs(p - lastPower) < POWER_DEADBAND) return;
        lastPower = p;
        powerSent = true;
        motor.setPower(p);
        motor2.setPower(p);
    }

    private void measure(long now) {
        rawRpm = motor.getVelocity() / TICKS_PER_REV * 60.0 * GEAR;

        bufT[bufHead] = now;
        bufRpm[bufHead] = rawRpm;
        bufHead = (bufHead + 1) % BUF;
        if (bufCount < BUF) bufCount++;

        long windowNs = AVG_WINDOW_MS * 1_000_000L;
        double sum = 0, min = Double.MAX_VALUE, max = -Double.MAX_VALUE;
        int n = 0;
        for (int i = 0; i < bufCount; i++) {
            int idx = (bufHead - 1 - i + BUF) % BUF;
            if (i > 0 && now - bufT[idx] > windowNs) break;
            double v = bufRpm[idx];
            sum += v;
            min = Math.min(min, v);
            max = Math.max(max, v);
            n++;
        }
        avgRpm = sum / n;
        ripple = max - min;
    }

    /** Battery voltage, filtered. */
    private double readVoltage() {
        if (battery == null) return NOMINAL_VOLTAGE;
        long now = System.nanoTime();
        if (!voltageValid || now - lastVoltageRead > VOLTAGE_READ_MS * 1_000_000L) {
            lastVoltageRead = now;
            double v = battery.getVoltage();
            if (v > 7) {
                if (Double.isNaN(minRawVoltage) || v < minRawVoltage) minRawVoltage = v;
                voltage = voltageValid ? voltage + VOLTAGE_FILTER * (v - voltage) : v;
                voltageValid = true;
            }
        }
        return voltage;
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
