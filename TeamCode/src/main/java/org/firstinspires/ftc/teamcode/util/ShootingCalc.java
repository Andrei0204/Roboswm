package org.firstinspires.ftc.teamcode.util;

import com.acmerobotics.dashboard.config.Config;

import com.pedropathing.math.Pose;


@Config
public class ShootingCalc {
    public static Pose RED_AUD = new Pose(58, 56);
    public static Pose RED_REAR = new Pose(61, 78);
    /** Red goals used only in autonomous (TeleOp uses RED_AUD / RED_REAR). Tune them separately. */
    public static Pose RED_AUD_AUTO = new Pose(60, 52);
    public static Pose RED_REAR_AUTO = new Pose(60, 78);
    public static Pose RED_START = new Pose(6.9, 6.9, 0);
    public static Pose RED_START_new = new Pose(38, 58.8, 0);
    public static Pose BLUE_AUD = new Pose(88, 48 );
    public static Pose BLUE_REAR = new Pose(88, 79);
    public static Pose BLUE_START = new Pose(137, 127, Math.PI);
    public static Pose BLUE_START_new = new Pose(105, 71.8, Math.PI);

    private static boolean same(Pose a, Pose b) {
        return Math.abs(a.x() - b.x()) < 1e-6 && Math.abs(a.y() - b.y()) < 1e-6;
    }

    public static boolean isRear(Pose goal) {
        return goal != null && (same(goal, RED_REAR) || same(goal, RED_REAR_AUTO) || same(goal, BLUE_REAR));
    }

    public static Pose other(Alliance alliance, Pose goal) {
        if (alliance == Alliance.RED)
            return same(goal, RED_AUD) ? RED_REAR : RED_AUD;
        return same(goal, BLUE_AUD) ? BLUE_REAR : BLUE_AUD;
    }

    /** Same as other(), for autonomous: red switches between its auto goals. */
    public static Pose otherAuto(Alliance alliance, Pose goal) {
        if (alliance == Alliance.RED)
            return same(goal, RED_AUD_AUTO) ? RED_REAR_AUTO : RED_AUD_AUTO;
        return other(alliance, goal);
    }

}
