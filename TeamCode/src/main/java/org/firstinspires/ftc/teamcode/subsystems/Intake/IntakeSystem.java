package org.firstinspires.ftc.teamcode.subsystems.Intake;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Intake + transfer + tavalug, driven together through one {@link State}.
 *
 * Call {@link #set(State)} whenever you want (it only touches the hardware when the state
 * changes) and {@link #updatePid()} every loop.
 */
@Config
public class IntakeSystem {

    public enum State {
        /** Everything stopped, tavalug at INIT. */
        OFF,
        /** Collect pollen: intake + transfer full power. */
        COLLECT,
        /** Collect with the flower down. */
        COLLECT_FLOWER,
        /** Push the balls into the flywheel. */
        SHOOT,
        /** Spit balls back out through the intake. */
        REVERSE,
        /** Gate closed, balls pushed gently together against it. */
        PACK,
        COLT
    }

    // ---- SHOOT ----
    /**
     * true: SHOOT runs the intake AND the transfer at the SAME plate RPM, so all 4 plates
     * push every ball the same way. false: the fixed powers below.
     */
    public static boolean FEED_USE_RPM = false;
    /** Plate RPM of all 4 plates in SHOOT. */
    public static double Intake_RPM = 11.7;
    public static double Transfer_RPM = 9;
    /** Fixed powers, used when FEED_USE_RPM = false. */
    public static double SHOOT_INTAKE_POWER = 1, SHOOT_TRANSFER_POWER = 1;
    /** Tavalug position in SHOOT and PACK. */
    public static Tavalug.Mode SHOOT_TAVALUG = Tavalug.Mode.INIT;


    public final Intake intake;
    public final Transfer transfer;
    public final Tavalug tavalug;

    private State state = State.OFF;

    public IntakeSystem(HardwareMap hardwareMap) {
        this(new Intake(hardwareMap), new Transfer(hardwareMap), new Tavalug(hardwareMap));
    }

    public IntakeSystem(Intake intake, Transfer transfer, Tavalug tavalug) {
        this.intake = intake;
        this.transfer = transfer;
        this.tavalug = tavalug;
    }

    public State getState() {
        return state;
    }

    /** Switches to a state and applies it to the hardware right away. Does nothing if already in it. */
    public void set(State newState) {
        if (newState == state) return;
        state = newState;

        switch (newState) {
            case OFF:
                power(0, 0, Tavalug.Mode.INIT);
                break;
            case COLLECT:
                power(1, 0.4, Tavalug.Mode.COLLECT_POLLEN);
                break;
            case COLT   :
                power(1, 0.4, Tavalug.Mode.COLT);
                break;
            case COLLECT_FLOWER:
                power(1, 0.4, Tavalug.Mode.COLLECT_FLOARE);
                break;
            case SHOOT:
                if (FEED_USE_RPM) rpm(SHOOT_INTAKE_POWER, Transfer_RPM, SHOOT_TAVALUG);
                else power(SHOOT_INTAKE_POWER, SHOOT_TRANSFER_POWER, SHOOT_TAVALUG);
                break;
            case REVERSE:
                power(-1, 0, Tavalug.Mode.COLLECT_FLOARE);
                break;
            case PACK:
                power(1, 0.4, Tavalug.Mode.INIT);
                break;
        }
    }

    /** Call every loop: measures both speeds and runs their velocity control when it is on. */
    public void updatePid() {
        intake.update();
        transfer.update();
    }

    private void power(double intakePower, double transferPower, Tavalug.Mode tav) {
        intake.set(intakePower);
        transfer.set(transferPower);
        tavalug.setMode(tav);
    }

    /** Intake and transfer at the same plate RPM (velocity control on both). */
    private void rpm(double intakerpm,double transferrpm, Tavalug.Mode tav) {
        intake.set(intakerpm);

        transfer.setRpm(transferrpm);
        tavalug.setMode(tav);
    }
}
