package org.firstinspires.ftc.teamcode.subsystems.Intake;

import static com.pedropathing.ivy.commands.Commands.branch;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.LinkedHashMap;
import java.util.function.BooleanSupplier;

@Config
public class IntakeSystem {
    /** While a shot is feeding (state 2). */
    public static double SHOOT_INTAKE_POWER = 0.9;
    /** true = transfer on its velocity PID. false (default) = fixed power SHOOT_TRANSFER_POWER. */
    public static boolean SHOOT_TRANSFER_PID = false;
    /** Transfer power while shooting (the value the robot used before the PID). */
    public static double SHOOT_TRANSFER_POWER = 1;
    /** Intake servo position while shooting (state 2) and between balls (state 5). */
    public static Tavalug.Mode SHOOT_TAVALUG = Tavalug.Mode.INIT;
    /** Between two balls (state 5): transfer stopped so the next ball waits, intake may keep
     *  pushing the balls behind it forward. 0 / 0 = everything stopped. */
    public static double PAUSE_INTAKE_POWER = 0;
    public static double PAUSE_TRANSFER_POWER = 0;
    /** Before a volley (state 6), gate closed: push the balls gently together against the gate. */
    public static double PACK_INTAKE_POWER = 0.6;
    public static double PACK_TRANSFER_POWER = 0.3;

    public final Intake intake;
    public final Transfer transfer;
    public final Tavalug tavalug;

    private double intakestate = 0;
    private final Command applyMode;

    public IntakeSystem(HardwareMap hardwareMap) {
        this(new Intake(hardwareMap), new Transfer(hardwareMap), new Tavalug(hardwareMap));
    }

    public IntakeSystem(Intake intake, Transfer transfer, Tavalug tavalug) {
        this.intake = intake;
        this.transfer = transfer;
        this.tavalug = tavalug;

        LinkedHashMap<BooleanSupplier, Command> cases = new LinkedHashMap<>();
        cases.put(() -> intakestate == 0, mode(0, 0, Tavalug.Mode.UP));
        cases.put(() -> intakestate == 1, mode(1, 1, Tavalug.Mode.COLLECT_POLLEN));
        cases.put(() -> intakestate == 2, mode(1, 1, Tavalug.Mode.COLLECT_POLLEN));
        cases.put(() -> intakestate == 3, mode(1, 1, Tavalug.Mode.COLLECT_FLOARE));                    //aicia e cv
        cases.put(() -> intakestate == 4, mode(Intake.out, 0, Tavalug.Mode.COLLECT_POLLEN));
        cases.put(() -> intakestate == 5, mode(0, 0, Tavalug.Mode.COLLECT_FLOARE));
        applyMode = branch(cases);
    }

    private Command mode(double intakePower, double transferPower, Tavalug.Mode tav) {
        return instant(() -> apply(intakePower, transferPower, tav));
    }

    public void setIntakeOn(double intakestate) {
        this.intakestate = intakestate;
    }

    /** Selects a mode and applies it to the hardware right now, without the scheduler. Does nothing if already in that mode. */
    public void set(double intakestate) {
        if (intakestate == this.intakestate) return;
        this.intakestate = intakestate;
        if (intakestate == 0) apply(0, 0, Tavalug.Mode.UP);
        else if (intakestate == 1) apply(1, 1, Tavalug.Mode.COLLECT_POLLEN);
        else if (intakestate == 3) apply(1, 1, Tavalug.Mode.COLLECT_FLOARE); // flower down
        else if (intakestate == 2) {
            if (SHOOT_TRANSFER_PID) applyShoot(SHOOT_INTAKE_POWER, SHOOT_TAVALUG);
            else apply(SHOOT_INTAKE_POWER, SHOOT_TRANSFER_POWER, SHOOT_TAVALUG);
        }
        else if (intakestate == 5) apply(PAUSE_INTAKE_POWER, PAUSE_TRANSFER_POWER, SHOOT_TAVALUG);
        else if (intakestate == 6) apply(PACK_INTAKE_POWER, PACK_TRANSFER_POWER, SHOOT_TAVALUG);
        else if (intakestate == 4) apply(Intake.out, 0, Tavalug.Mode.COLLECT_FLOARE);
    }

    private void apply(double intakePower, double transferPower, Tavalug.Mode tav) {
        intake.set(intakePower);
        transfer.set(transferPower);
        tavalug.setMode(tav);
    }

    /** Shooting: transfer runs on the encoder velocity PID instead of fixed power. */
    private void applyShoot(double intakePower, Tavalug.Mode tav) {
        intake.set(intakePower);
        transfer.shoot();
        tavalug.setMode(tav);
    }

    /** Call every loop: runs the transfer PID (no-op unless shooting). */
    public void updatePid() {
        transfer.update();
    }

    public double getIntakeOn() {
        return intakestate;
    }

    /** Selects a mode (does not touch hardware until update() runs). */
    public Command setIn(double intakeOn) {
        return instant(() -> setIntakeOn(intakeOn));
    }

    /** Applies the currently selected mode to the hardware. */
    public Command update() {
        return applyMode;
    }

    /** Select a mode and apply it. */
    public CommandBuilder run(double intakestate) {
        return sequential(setIn(intakestate), update());
    }
}
