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

    // Hood recoil: when the flywheel drops below target (a ball just went through), shift the hood
    // to make up for the lost exit speed, then return as the RPM recovers.
    // Offset = RECOIL_PER_RPM * (rpm drop - deadband), capped at +-RECOIL_MAX.
    // Sign: in ShotTable farther shots use a LOWER hood value, so negative = "shoot longer".
    // If balls still fall short with recoil on, make it more negative; if they go long, flip/shrink it.
    public static boolean RECOIL = false;
    public static double RECOIL_PER_RPM = 0.0001;
    public static double RECOIL_DEADBAND_RPM = 40;
    public static double RECOIL_MAX = 0.0051;
    public static double recoil = 0; // current offset, visible in dashboard
    //TODO lim = 0.1,0.62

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
    /** Feed the flywheel RPM drop (target - actual, 0 when not spinning) every loop. */
    public void setRpmDrop(double drop) {
        if (!RECOIL || drop <= RECOIL_DEADBAND_RPM) {
            recoil = 0;
            return;
        }
        double off = RECOIL_PER_RPM * (drop - RECOIL_DEADBAND_RPM);
        recoil = Math.max(-RECOIL_MAX, Math.min(RECOIL_MAX, off));
    }

    public double getRecoil() {
        return recoil;
    }

    public Command periodic() {
        return infinite(this::tester);
    }

    /** Direct (non-scheduler) update. */
    public void tester() {
        target = pos + recoil;
        set(target);
    }
    public void set(double set){
        if(set>0.62)
            set=0.62;
        if(set <0.43)
            set=0.43;


        p.setPosition(set);
    }
    public enum Mode {
        POSITION,
    }
}