package org.firstinspires.ftc.teamcode.subsystems.Intake;

import com.acmerobotics.dashboard.config.Config;

import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.commands.Commands;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.util.VelocityMotor;

@Config
public class Transfer {
    private DcMotorEx i;
    // Encoder only: the transfer encoder is plugged into the "BR" port (shared with the drivetrain motor).
    private final DcMotorEx enc;
    public static double off = 0;
    public static double idle = 0.5;
    public static double in = 1;
    public static double out = -1;

    /**
     * Velocity control in PLATE RPM (see VelocityMotor). Same units as Intake.VEL, so giving both
     * the same RPM makes the 4 plates turn together.
     *
     * ticksPerPlateRev is a PLACEHOLDER (8192 = REV Through Bore at 1:1): measure it in "Feed Tune".
     * The gains are the old ticks/s PID converted to RPM with that number, so until you measure,
     * the transfer behaves exactly like before (old 1600 ticks/s = 11.7 "rpm").
     * If you change ticksPerPlateRev, re-measure kV in Feed Tune too.
     */
    private static final double OLD_TPR = 8192;
    public static VelocityMotor.Params VEL = new VelocityMotor.Params(
            OLD_TPR, false,
            0,                       // kS
            0.0004 * OLD_TPR / 60,   // kV  (old kF 0.0004 per tick/s)
            0.0008 * OLD_TPR / 60,   // kP  (old 0.0008 per tick/s)
            0.002 * OLD_TPR / 60);   // kI  (old 0.002)
    static {
        VEL.iZone = 300 * 60 / OLD_TPR;  // old I_ZONE 300 ticks/s
        VEL.maxI = 0.3;
    }

    private final VelocityMotor vel;

    public Transfer(HardwareMap hardwareMap) {
        i = hardwareMap.get(DcMotorEx.class, "intake");
        i.setDirection(DcMotorSimple.Direction.REVERSE);
        enc = hardwareMap.get(DcMotorEx.class, "FR");
        vel = new VelocityMotor(hardwareMap, i, enc, VEL);
        set(0);
    }

    /** Plain open-loop power (velocity control off). */
    public void set(double power) {
        vel.setPower(power);
    }

    /** Runs at this plate RPM (velocity control). Call update() every loop. */
    public void setRpm(double plateRpm) {
        vel.setRpm(plateRpm);
    }

    /** Power sent to the transfer motor right now. */
    public double getPower() {
        return vel.getPower();
    }

    /** True while on velocity control. */
    public boolean isShooting() {
        return vel.isActive();
    }

    /** Plate RPM from the BR-port encoder. */
    public double getVelocity() {
        return vel.getRpm();
    }

    public double getTargetRpm() {
        return vel.getTargetRpm();
    }

    public double getTicks() {
        return vel.getTicks();
    }

    public double suggestKv() {
        return vel.suggestKv();
    }

    /** Call every loop: measures the speed and runs the velocity control if it is on. */
    public void update() {
        vel.update();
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
            if (getPower() != 0)
                spinOff();
            else
                spinIn();
        });
    }

    public CommandBuilder toggleOut() {
        return Commands.instant(() -> {
            if (getPower() != 0)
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