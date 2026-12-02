package org.firstinspires.ftc.teamcode.subsystems.Launch;

import static com.pedropathing.ivy.commands.Commands.infinite;

import com.acmerobotics.dashboard.config.Config;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

@Config
public class Pivot {
    private Servo p;
    public static double target = 0;
    public static double pos = -1;
    public static double angle = 0;
    Mode mode = Mode.POSITION;
    /** Hood limits. Every hood value (table, tuning OpModes) is clamped to these. */
    public static final double MIN = 0.43, MAX = 0.62;

    public Pivot(HardwareMap hardwareMap) {
        p = hardwareMap.get(Servo.class, "hoodp");
        p.setPosition(0.24);
    }



    public void setPos(double pos) {
        mode=Mode.POSITION;
        Pivot.pos    = pos;
    }
    public double getPos()
    {
        return pos;
    }
    public Command periodic() {
        return infinite(this::tester);
    }

    /** Direct (non-scheduler) update. */
    public void tester() {
        target = pos;
        set(target);
    }
    public void set(double set){
        set = Math.max(MIN, Math.min(MAX, set));


        p.setPosition(set);
    }
    public enum Mode {
        POSITION,
    }
}