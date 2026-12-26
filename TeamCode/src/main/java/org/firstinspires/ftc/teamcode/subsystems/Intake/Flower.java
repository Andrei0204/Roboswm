package org.firstinspires.ftc.teamcode.subsystems.Intake;

import static com.pedropathing.ivy.commands.Commands.*;

import com.acmerobotics.dashboard.config.Config;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

@Config
public class Flower {
    private Servo tv2;
    //TODO 0.34,0.28,0.46

    Mode mode = Mode.UP;
    /** Last value given to update(). */
    private boolean intakeDown = false;
    public Flower(HardwareMap hardwareMap) {
        tv2 = hardwareMap.get(Servo.class, "flowers");
        setpos();
    }
    public Mode getMode() {
        return mode;
    }

    public void setMode(Mode mode) {
        this.mode = mode;
        setpos();
    }
    /** Call every loop: while the intake is down, a flower that is UP sits at UPP instead. */
    public void update(boolean intakeDown) {
        if (intakeDown == this.intakeDown) return;
        this.intakeDown = intakeDown;
        setpos();
    }
    /** Where the servo really goes: UP becomes UPP while the intake is down. */
    private double targetPosition() {
        return mode == Mode.UP && intakeDown ? Mode.UPP.position : mode.position;
    }
    public void setpos(){
        tv2.setPosition(targetPosition());
    }
    public Command setcom(){
        return instant(this::setpos);
    }
    public Command setModeC(Mode mode)
    {
        return instant(()->{
            this.mode=mode;
            setpos();
        });
    }

    public enum Mode {
        UP(0.45), //0.7 buna
        UPP(0.3 ), //0.7 buna
        /** Collects every ball (POLLEN and NECTAR). */
        DOWN(0.82); // vedem



        public double position;

        Mode(double position) {
            this.position = position;
        }
    }
}