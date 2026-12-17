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
public class Intake {
    private DcMotorEx i;
    public static double off = 0;
    public static double idle = 0.5;
    public static double in = 1;
    public static double out = -1;

    /**
     * Velocity control in PLATE RPM, same units as Transfer.VEL.
     * NOT CALIBRATED while ticksPerPlateRev = 0: setRpm() then falls back to UNCALIBRATED_POWER,
     * so the robot shoots like before. Measure ticksPerPlateRev and kV in "Feed Tune".
     */
    public static VelocityMotor.Params VEL = new VelocityMotor.Params(0, false, 0, 0, 0.05, 0);
    /** Power used by setRpm() while VEL is not calibrated (the old shooting power). */
    public static double UNCALIBRATED_POWER = 0.9;
    /** Name of the port the intake encoder cable is plugged into (the motor's own port by default). */
    public static String ENCODER_PORT = "intake";

    private final VelocityMotor vel;

    public Intake(HardwareMap hardwareMap) {
        i = hardwareMap.get(DcMotorEx.class, "intake");
        i.setDirection(DcMotorSimple.Direction.REVERSE);
        DcMotorEx enc = ENCODER_PORT.equals("intake") ? i : hardwareMap.get(DcMotorEx.class, ENCODER_PORT);
        vel = new VelocityMotor(hardwareMap, i, enc, VEL);
        set(0);
    }

    /** Plain open-loop power (velocity control off). */
    public void set(double power) {
        vel.setPower(power);
    }

    /** True once ticksPerPlateRev and kV have been measured. */
    public static boolean isCalibrated() {
        return VEL.ticksPerPlateRev > 0 && VEL.kV > 0;
    }

    /** Runs at this plate RPM. Falls back to UNCALIBRATED_POWER until calibrated. */
    public void setRpm(double plateRpm) {
        if (isCalibrated()) vel.setRpm(plateRpm);
        else set(plateRpm == 0 ? 0 : Math.signum(plateRpm) * UNCALIBRATED_POWER);
    }

    public double getRpm() {
        return vel.getRpm();
    }

    public double getTargetRpm() {
        return vel.getTargetRpm();
    }

    public double getPower() {
        return vel.getPower();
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