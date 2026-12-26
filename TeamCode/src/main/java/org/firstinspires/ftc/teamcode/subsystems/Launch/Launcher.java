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
 *
 * MEASUREMENT
 *  - rawRpm: hub velocity. The hub measures it itself, so it has no timing error from our loop,
 *    but it comes in ~21 RPM steps. Used for control and for spotting a ball (sudden drop).
 *  - avgRpm: mean of rawRpm over AVG_WINDOW_MS. The steps average out, so this is the
 *    precise speed. Used for "ready".
 *    (The old code divided encoder ticks by our own loop time; 1 ms of loop jitter was already
 *    ~24 RPM of error, as big as the ready tolerance.)
 *
 * CONTROL (same as FTC 23849's Shooter + PIDFController): one PIDF all the time, no bang-bang,
 * no special brake power. Our addition: never more than MAX_VOLTS, so a full battery acts like a weak one:
 *    power = (kP*error + kI*integral + kD*derivative + kS + kV*target) * NOMINAL_VOLTAGE / battery
 *  - the PIDF is limited to -1..1 before the battery correction, and the result again after it
 *  - the integral stops growing while the output is maxed out, and adds at most I_MAX_POWER
 *  - target 0 -> PIDF reset, power 0 (flywheel coasts)
 *  
 * READY: avgRpm within READY_TOL_RPM of the target, without a break, for READY_HOLD_MS.
 */
@Config
public class Launcher {
    // ---- Feedforward at NOMINAL_VOLTAGE: power = kS + kV * rpm ----
    // OUR values, not 23849's: they depend on the flywheel, gearing and motors.
    // 0.000264 at 13.2 V is the same as the old 0.00024 at 12 V.
    public static double kV = 0.00019;
    public static double kS = 0;
    // ---- Feedback ----
    // 23849 use 0.00655 per tick/s. In our unit: 0.00655 * 28 ticks / 60 s = 0.00306 per RPM.
    public static double kP = 0.0028;
    public static double kI = 0;
    public static double kD = 0;
    /** The most power the integral may add or remove. */
    public static double I_MAX_POWER = 0.2;

    /** Battery voltage the gains are written for (23849 use 13.2). Change it only together with kV. */
    public static double NOMINAL_VOLTAGE = 13   ;
    /**
     * Most volts the flywheel may use, so it recovers after a ball the same way on a full and on a
     * weak battery. Set it to about the lowest voltage seen while shooting on a weak battery.
     */
    public static double MAX_VOLTS = 10.7;
    /** Battery read this often, lightly filtered: new = 0.5 * old + 0.5 * reading. false*/
    public static long VOLTAGE_READ_MS = 40;
    public static double VOLTAGE_FILTER = 0.4;
    /** Less recovery voltage than this (volts above what holding the target needs) = warn. */
    public static double LOW_HEADROOM_VOLTS = 1.0;

    // ---- Ready (calibration step 2) ----
    // Measured at steady speed: average within ~5 rpm, hub steps 21 rpm. 15 is tight but safe.
    public static double READY_TOL_RPM = 15;
    public static long READY_HOLD_MS = 120;
    public static long AVG_WINDOW_MS = 100;

    private static final double TICKS_PER_REV = 28;
    private static final double GEAR = -1; // wheel rev per motor rev

    private final DcMotorEx motor, motor2;
    private final VoltageSensor battery;

    private double target = 0;
    private double rawRpm = 0;
    private double avgRpm = 0;
    private double ripple = 0;      // max - min of rawRpm over the window (noise / oscillation)
    private double integral = 0;    // sum of error * dt
    private double lastError = 0;
    private double lastPower = 0;   // power actually sent to the motors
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
        motor2.setDirection(DcMotorSimple.Direction.FORWARD);
        motor2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        battery = hardwareMap.voltageSensor.iterator().hasNext()
                ? hardwareMap.voltageSensor.iterator().next() : null;
    }

    // ------------------------------------------------------------------ API

    public void setTargetRPM(double rpm) {
        if (Double.isNaN(rpm)) return;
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
        return Math.min(voltage, MAX_VOLTS) - getHoldVolts();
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
        if (avgRpm < 300 || lastPower <= 0 || lastPower >= 0.999 || ripple > 60) return Double.NaN;
        return (getPowerAtNominal() - kS) / avgRpm;
    }

    public Command periodic() {
        return infinite(this::update);
    }

    public void tester() {
        update();
    }

    // ------------------------------------------------------------------ loop

    /** Same order as 23849's Shooter.update(): battery, velocity, flywheel. */
    private void update() {
        long now = System.nanoTime();
        updateBatteryVoltage(now);
        readVelocity(now);
        updateReady(now);

        if (target != 0) runFlywheel(now);
        else stopFlywheel();
    }

    private void runFlywheel(long now) {
        setPower(compensateVoltage(pidf(now)));
    }

    private void stopFlywheel() {
        resetPid();
        setPower(0);
    }

    private double compensateVoltage(double power) {
        double volts = Math.min(power * NOMINAL_VOLTAGE, MAX_VOLTS);
        return clamp(volts / voltage, -1, 1);
    }

    private void updateReady(long now) {
        boolean inTol = target != 0 && Math.abs(target - avgRpm) <= READY_TOL_RPM;
        if (inTol) {
            if (readySince < 0) readySince = now;
        } else {
            readySince = -1;
        }
        readyNow = inTol && (now - readySince) / 1_000_000L >= READY_HOLD_MS;
    }

    /** One PIDF step, as in 23849's PIDFController. Returns power for a NOMINAL_VOLTAGE battery. */
    private double pidf(long now) {
        double error = target - rawRpm;
        // First step after a stop: no time has passed yet, so no I and no D.
        double dt = lastTime == 0 ? 0 : (now - lastTime) / 1e9;
        double derivative = dt > 0 ? (error - lastError) / dt : 0;
        lastTime = now;
        lastError = error;

        double ff = kV * target + kS * Math.signum(target);
        double withoutI = kP * error + kD * derivative + ff;

        double output = withoutI + kI * integral;
        boolean pushingPastMax = output >= 1 && error > 0;
        boolean pushingPastMin = output <= -1 && error < 0;
        if (!pushingPastMax && !pushingPastMin) integral += error * dt;

        if (kI != 0) {
            double max = I_MAX_POWER / Math.abs(kI);
            integral = clamp(integral, -max, max);
        } else {
            integral = 0;
        }
        return clamp(withoutI + kI * integral, -1, 1);
    }

    private void resetPid() {
        integral = 0;
        lastError = 0;
        lastTime = 0;
    }

    /** Both motors turn the same flywheel: same power, sent every loop. */
    private void setPower(double p) {
        lastPower = p;
        motor.setPower(p);
        motor2.setPower(p);
    }

    private void readVelocity(long now) {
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

    /** Runs every loop, also while stopped, so the voltage is already right at spin-up. */
    private void updateBatteryVoltage(long now) {
        if (battery == null) return;
        if (voltageValid && now - lastVoltageRead <= VOLTAGE_READ_MS * 1_000_000L) return;
        lastVoltageRead = now;
        double v = battery.getVoltage();
        if (v <= 7) return; // bad reading
        if (Double.isNaN(minRawVoltage) || v < minRawVoltage) minRawVoltage = v;
        voltage = voltageValid ? voltage + VOLTAGE_FILTER * (v - voltage) : v;
        voltageValid = true;
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
