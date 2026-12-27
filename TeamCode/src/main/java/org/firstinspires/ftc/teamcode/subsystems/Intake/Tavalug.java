package org.firstinspires.ftc.teamcode.subsystems.Intake;

import static com.pedropathing.ivy.commands.Commands.*;

import com.acmerobotics.dashboard.config.Config;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

@Config
public class Tavalug {
    private Servo tv1;
    //TODO 0.34,0.28,0.46

    Mode mode = Mode.INIT;
    public Tavalug(HardwareMap hardwareMap) {
        tv1 = hardwareMap.get(Servo.class, "intakes");
        setpos();
    }
    public Mode getMode() {
        return mode;
    }
    /** True while collecting (COLT included): the flower has to sit at UPP. */
    public boolean isDown() {
        return mode == Mode.COLLECT_POLLEN || mode == Mode.COLLECT_FLOARE || mode == Mode.COLT;
    }

    public void setMode(Mode mode) {
        this.mode = mode;
        setpos();
    }




    public void setpos(){
        tv1.setPosition(mode.position);
    }
    public Command setcom(){
        return instant(()->{
            tv1.setPosition(mode.position);
        });
    }
    public Command setModeC(Mode mode)
    {
        return instant(()->{
            this.mode=mode;
            setpos();
        });
    }

    public enum Mode {
        INIT(0.59), //0.7 buna

        COLT(0.6),
        COLLECT_POLLEN(0.54),
        COLLECT_FLOARE(0.56);// era 0.55 dar nu mergea mereu,
        public double position;

        Mode(double position) {
            this.position = position;
        }
    }
}