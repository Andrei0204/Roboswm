package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

/**
 * A motor that runs at a set RPM of the PLATE it drives (not motor RPM, not ticks).
 * Used by the intake and the transfer so the 4 ball plates turn at the same speed:
 * give both the same target RPM and they match, whatever gear / encoder each one has.
 *
 *   power = (kS + kV * target + kP * error + I) * (REF_VOLTS / battery)
 *
 * kS + kV * rpm is the feedforward (does almost all the work), kP / kI fix the rest.
 * Measure ticksPerRev / kV with the "Feed Tune" OpMode.
 */
public class VelocityMotor {

    /** Tunables. Kept as a public object so FTC Dashboard can edit the fields live. */
    public static class Params {
        /** Encoder ticks for ONE turn of the plate (turn the plate by hand once in Feed Tune). */
        public double ticksPerPlateRev;
        /** true if the encoder counts backwards when the motor pushes balls toward the flywheel. */
        public boolean encoderReversed;
        public double kS, kV, kP, kI;
        /** The integral only grows this close to the target (RPM). */
        public double iZone = 30;
        /** Most power the integral may add. */
        public double maxI = 0.3;
        public double maxPower = 1;

        public Params(double ticksPerPlateRev, boolean encoderReversed,
                      double kS, double kV, double kP, double kI) {
            this.ticksPerPlateRev = ticksPerPlateRev;
            this.encoderReversed = encoderReversed;
            this.kS = kS;
            this.kV = kV;
            this.kP = kP;
            this.kI = kI;
        }
    }

    public static double REF_VOLTS = 12.5;
    public static long VOLTAGE_READ_MS = 40;
    public static double VOLTAGE_FILTER = 0.5;

    private final DcMotorEx motor, encoder;
    private final VoltageSensor battery;
    private final Params p;

    private boolean active = false;
    private double target = 0, rpm = 0, integral = 0, lastPower = 0;
    private long lastNs = 0;
    private double voltage = 0;
    private long lastVoltageNs = 0;

    /**
     * @param motor   the motor that is powered
     * @param encoder the motor whose port the encoder cable is plugged into (can be the same one)
     */
    public VelocityMotor(HardwareMap hw, DcMotorEx motor, DcMotorEx encoder, Params params) {
        this.motor = motor;
        this.encoder = encoder;
        this.p = params;
        battery = hw.voltageSensor.iterator().hasNext() ? hw.voltageSensor.iterator().next() : null;
    }

    /** Runs at this plate RPM from now on (call update() every loop). */
    public void setRpm(double plateRpm) {
        if (!active || Math.abs(plateRpm - target) > p.iZone) integral = 0;
        if (!active) lastNs = 0;
        active = true;
        target = plateRpm;
    }

    /** Back to plain power (velocity control off). */
    public void setPower(double power) {
        active = false;
        lastPower = power;
        motor.setPower(power);
    }

    public boolean isActive() {
        return active;
    }

    public double getTargetRpm() {
        return active ? target : Double.NaN;
    }

    /** Plate RPM from the encoder. */
    public double getRpm() {
        return rpm;
    }

    public double getPower() {
        return lastPower;
    }

    public double getTicks() {
        return encoder.getCurrentPosition() * (p.encoderReversed ? -1 : 1);
    }

    /** Call every loop. Always measures; only drives the motor while setRpm() is active. */
    public void update() {
        double tpr = p.ticksPerPlateRev > 0 ? p.ticksPerPlateRev : 1;
        rpm = encoder.getVelocity() * (p.encoderReversed ? -1 : 1) / tpr * 60.0;
        if (!active) return;

        long now = System.nanoTime();
        double dt = lastNs == 0 ? 0 : Math.min((now - lastNs) / 1e9, 0.1);
        lastNs = now;

        if (target == 0) {
            integral = 0;
            lastPower = 0;
            motor.setPower(0);
            return;
        }

        double error = target - rpm;
        if (p.kI > 0 && Math.abs(error) < p.iZone) {
            integral += error * dt * p.kI;
            integral = Math.max(-p.maxI, Math.min(p.maxI, integral));
        }
        double ff = Math.signum(target) * p.kS + p.kV * target;
        double power = (ff + p.kP * error + integral) * REF_VOLTS / readVoltage();
        power = Math.max(-p.maxPower, Math.min(p.maxPower, power));
        lastPower = power;
        motor.setPower(power);
    }

    /** kV that would hold the current speed with feedforward only (use at steady speed, plain power). */
    public double suggestKv() {
        if (Math.abs(rpm) < 1) return Double.NaN;
        double powerAtRef = lastPower * readVoltage() / REF_VOLTS;
        return (powerAtRef - Math.signum(rpm) * p.kS) / rpm;
    }

    private double readVoltage() {
        if (battery == null) return REF_VOLTS;
        long now = System.nanoTime();
        if (voltage <= 0 || now - lastVoltageNs > VOLTAGE_READ_MS * 1_000_000L) {
            lastVoltageNs = now;
            double v = battery.getVoltage();
            if (v > 7) voltage = voltage <= 0 ? v : voltage + VOLTAGE_FILTER * (v - voltage);
        }
        return voltage > 7 ? voltage : REF_VOLTS;
    }
}
