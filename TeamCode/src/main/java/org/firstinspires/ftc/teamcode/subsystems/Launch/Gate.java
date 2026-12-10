package org.firstinspires.ftc.teamcode.subsystems.Launch;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.acmerobotics.dashboard.config.Config;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

@Config
public class Gate {
    /** Servo positions, tunable in FTC Dashboard. */
    public static double OPEN_POS = 0.37;
    public static double CLOSE_POS = 0.60; //0.35

    private Servo g;
    //TODO 0.295 ,0.37
    Mode mode = Mode.CLOSE;
    public Gate(HardwareMap hardwareMap) {
        g = hardwareMap.get(Servo.class, "gatep");
        setpos();
    }

    public Mode getMode() {
        return mode;
    }
    public void setMode(Mode mode) {
        this.mode = mode;setpos();
    }
    public void setpos(){
        g.setPosition(mode.position());
    }
    public Command setcom(Mode mode ){
        return instant(()->{
            this.mode=mode;
            g.setPosition(mode.position());
        });
    }

    public enum Mode {
        OPEN,
        CLOSE;

        public double position() {
            return this == OPEN ? OPEN_POS : CLOSE_POS;
        }
    }
}
