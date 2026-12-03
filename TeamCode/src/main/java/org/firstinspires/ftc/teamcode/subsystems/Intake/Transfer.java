package org.firstinspires.ftc.teamcode.subsystems.Intake;

import com.acmerobotics.dashboard.config.Config;

import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.commands.Commands;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

@Config
public class Transfer {
    private DcMotorEx i;
    // Encoder only: the transfer encoder is plugged into the "BR" port (shared with the drivetrain motor).
    private final DcMotorEx enc;
    public static double off = 0;
    public static double idle = 0.5;
    public static double in = 1;
    public static double out = -1;

    // Shooting velocity PID (ticks/s). Only active between shoot() and the next set()/spin*().
    public static double kP = 0.0008, kI = 0.002, kD = 0.00002, kF = 0.0004;
    /** The integral only grows this close to the target (not during the start-up ramp). Stops windup. */
    public static double I_ZONE = 300;
    /**
     * Battery compensation: every power term is scaled by REF_VOLTS / battery, so the transfer
     * runs the same speed on a 13.5 V and a 12 V battery (the old code slowed down by ~25% as the
     * battery sagged, so balls reached the flywheel at different speeds).
     */
    public static double REF_VOLTS = 12.5;
    public static long VOLTAGE_READ_MS = 40;
    public static double VOLTAGE_FILTER = 0.5;
    // ticks/s while shooting. Tested 1600 / 2100 / 2600: 1600 gives the tightest grouping
    // (flywheel recovers more between balls) and still gets all 4 balls out.
    public static double targetVelocity = 1600;
    public static double maxIntegral = 0.3;         // clamp on the I term (power units)
    public static double minPower = 0, maxPower = 1;
    public static boolean encoderReversed = false;

    private boolean pidActive = false;
    private double integral = 0, lastError = 0, lastTime = 0;
    private boolean firstRun = true;
    private final com.qualcomm.robotcore.hardware.VoltageSensor battery;
    private double voltage = 0;
    private long lastVoltageRead = 0;


    public Transfer(HardwareMap hardwareMap) {
        i = hardwareMap.get(DcMotorEx.class, "transferp");
        enc = hardwareMap.get(DcMotorEx.class, "BR");
        battery = hardwareMap.voltageSensor.iterator().hasNext()
                ? hardwareMap.voltageSensor.iterator().next() : null;
        set(0);
    }

    /** Plain open-loop power. Also turns the shooting PID off. */
    public void set(double power) {
        pidActive = false;
        i.setPower(power);
    }

    /** Turns the shooting PID on (idempotent). Call update() every loop while it is on. */
    public void shoot() {
        if (pidActive) return;
        pidActive = true;
        resetPid();
    }

    /** Power sent to the transfer motor right now. */
    public double getPower() {
        return i.getPower();
    }

    public boolean isShooting() {
        return pidActive;
    }

    private void resetPid() {
        integral = 0;
        lastError = 0;
        firstRun = true;
    }

    /** Current transfer velocity from the BR-port encoder, ticks/s. */
    public double getVelocity() {
        double v = enc.getVelocity();
        return encoderReversed ? -v : v;
    }

    /** Run the PID. Does nothing unless shoot() was called, so it is safe to call every loop. */
    /** Battery voltage, filtered, read every VOLTAGE_READ_MS. Falls back to REF_VOLTS if unavailable. */
    private double readVoltage() {
        if (battery == null) return REF_VOLTS;
        long nowNs = System.nanoTime();
        if (voltage <= 0 || nowNs - lastVoltageRead > VOLTAGE_READ_MS * 1_000_000L) {
            lastVoltageRead = nowNs;
            double v = battery.getVoltage();
            if (v > 7) voltage = voltage <= 0 ? v : voltage + VOLTAGE_FILTER * (v - voltage);
        }
        return voltage > 7 ? voltage : REF_VOLTS;
    }

    public void update() {
        if (!pidActive) return;
        double comp = REF_VOLTS / readVoltage();
        double now = System.nanoTime() / 1e9;
        double error = targetVelocity - getVelocity();
        double dt = firstRun ? 0 : now - lastTime;

        double d = 0;
        if (!firstRun && dt > 1e-4) {
            if (Math.abs(error) < I_ZONE) integral += error * dt * kI;
            integral = Math.max(-maxIntegral, Math.min(maxIntegral, integral));
            d = (error - lastError) / dt;
        }
        firstRun = false;
        lastError = error;
        lastTime = now;

        double power = (kF * targetVelocity + kP * error + integral + kD * d) * comp;
        power = Math.max(minPower, Math.min(maxPower, power));
        i.setPower(power);
    }

    public void spinIn() {
        set(in);
    }

    public void spinOut() {
        set(out);
    }

    public void spinOff() {
        set(off);
    }

    public void spinIdle() {
        set(idle);
    }

    public CommandBuilder off() {
        return Commands.instant(() -> set(off));
    }

    public CommandBuilder in() {
        return Commands.instant(() -> set(in));
    }

    public CommandBuilder out() {
        return Commands.instant(() -> set(out));
    }

    public CommandBuilder idle() {
        return Commands.instant(this::spinIdle);
    }

    public CommandBuilder toggleIn() {
        return Commands.instant(() -> {
            if (i.getPower() != 0)
                spinOff();
            else
                spinIn();
        });
    }

    public CommandBuilder toggleOut() {
        return Commands.instant(() -> {
            if (i.getPower() != 0)
                spinOff();
            else
                spinOut();
        });
    }
    public  double getCurrentA(){
        return i.getCurrent(CurrentUnit.AMPS);
    }

    public String getCurrent() {
        return "Intake Motor: " + i.getCurrent(CurrentUnit.AMPS);
    }
}