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
    /**
     * true (default): while shooting (state 2) and packing (state 6) the intake AND the transfer run
     * at the SAME plate RPM, so the 4 plates (2 on the intake, 2 on the transfer) push every ball
     * the same way. false = the old fixed powers below.
     */
    public static boolean FEED_USE_RPM = true;
    /**
     * Plate RPM of all 4 plates while shooting. 11.7 = the old transfer PID target (1600 ticks/s,
     * which gave the tightest grouping) assuming the placeholder 8192 ticks/rev: re-check after Feed Tune.
     */
    public static double SHOOT_RPM = 11.7;
    /** Plate RPM while packing the balls against the closed gate (only if LaunchCommand.PACK_MS > 0). */
    public static double PACK_RPM = 4;
    /** Old fixed powers, used when FEED_USE_RPM = false. */
    public static double SHOOT_INTAKE_POWER = 0.9;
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
            if (FEED_USE_RPM) applyRpm(SHOOT_RPM, SHOOT_TAVALUG);
            else apply(SHOOT_INTAKE_POWER, SHOOT_TRANSFER_POWER, SHOOT_TAVALUG);
        }
        else if (intakestate == 5) apply(PAUSE_INTAKE_POWER, PAUSE_TRANSFER_POWER, SHOOT_TAVALUG);
        else if (intakestate == 6) {
            if (FEED_USE_RPM) applyRpm(PACK_RPM, SHOOT_TAVALUG);
            else apply(PACK_INTAKE_POWER, PACK_TRANSFER_POWER, SHOOT_TAVALUG);
        }
        else if (intakestate == 4) apply(Intake.out, 0, Tavalug.Mode.COLLECT_FLOARE);
    }

    private void apply(double intakePower, double transferPower, Tavalug.Mode tav) {
        intake.set(intakePower);
        transfer.set(transferPower);
        tavalug.setMode(tav);
    }

    /** Intake and transfer at the same plate RPM (velocity control on both). */
    private void applyRpm(double plateRpm, Tavalug.Mode tav) {
        intake.setRpm(plateRpm);
        transfer.setRpm(plateRpm);
        tavalug.setMode(tav);
    }

    /** Call every loop: measures both speeds and runs their velocity control when it is on. */
    public void updatePid() {
        intake.update();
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
