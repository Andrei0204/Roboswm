package org.firstinspires.ftc.teamcode.subsystems.Launch;

import static com.pedropathing.ivy.commands.Commands.infinite;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * Turret angle control for two position servos geared together, + external encoder.
 *
 * Both servos mesh with the same pinion, so they always get the same position:
 *     position = SERVO_CENTER + degrees / DEG_PER_SERVO_RANGE
 *
 * The servos do the closed loop themselves. The encoder only reports the real angle
 * (telemetry, atTarget, turret hold). Encoder zero must be the angle at SERVO_CENTER.
 */
@Config
public class Turret {
    // Servo position that points the turret at 0 deg (robot forward).
    public static double SERVO_CENTER = 0.5;
    // Turret degrees for a full servo move 0 -> 1. PLACEHOLDER: calibrate on the robot.
    public static double DEG_PER_SERVO_RANGE = 370;
    // Flip if a positive angle turns the turret clockwise (it should be counter-clockwise).
    public static boolean REVERSED = false;

    public static double TOLERANCE_DEG = 5;

    // Allowed turret range. The turret is never commanded outside it.
    public static double MIN_DEG = -170;
    public static double MAX_DEG = 200;

    // Encoder ticks per turret degree = 8192 ticks/rev * 2.923 encoder revs per turret rev / 360.
    public static double TICKS_PER_DEG = 8192 * 2.923 / 360.0;

    private final Servo servo1, servo2;
    private final DcMotorEx encoder;

    private double target = 0;
    private boolean enabled = false; // stays unpowered until a target is set

    public Turret(HardwareMap hardwareMap) {
        servo1 = hardwareMap.get(Servo.class, "turp");
        servo2 = hardwareMap.get(Servo.class, "turp2");
        // Not reset here on purpose: the angle carries over from auto to teleop.
        encoder = hardwareMap.get(DcMotorEx.class, "FR");
        encoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

    }

    public void resetEncoder() {
        encoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        encoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public double getRawAngleDegrees() {
        return encoder.getCurrentPosition() / TICKS_PER_DEG;
    }

    public void setTargetDegrees(double degrees) {
        if (Double.isNaN(degrees)) return;
        target = limit(degrees);
        enabled = true;
    }

    /**
     * Fits an angle into [MIN_DEG, MAX_DEG]. First tries the same direction shifted by
     * a full turn (e.g. 120 -> -240), since that points the turret the same way.
     * If no equivalent fits (the 80..90 gap), it stops at the nearest limit.
     */
    private static double limit(double degrees) {
        double a = degrees;
        while (a > MAX_DEG) a -= 360;
        while (a < MIN_DEG) a += 360;
        if (a <= MAX_DEG) return a;

        // Unreachable direction: go to whichever limit is closer (angle-wise).
        double toMax = Math.abs(wrap180(a - MAX_DEG));
        double toMin = Math.abs(wrap180(a - MIN_DEG));
        return toMax <= toMin ? MAX_DEG : MIN_DEG;
    }

    private static double wrap180(double d) {
        while (d > 180) d -= 360;
        while (d < -180) d += 360;
        return d;
    }

    public double getTargetDegrees() {
        return target;
    }

    /** Turret speed in deg/s, from the encoder. */
    public double getVelocityDegPerSec() {
        return encoder.getVelocity() / TICKS_PER_DEG;
    }

    public boolean atTarget() {
        return enabled && Math.abs(target - getRawAngleDegrees()) <= TOLERANCE_DEG;
    }

    public Command periodic() {
        return infinite(this::update);
    }

    public void tester() {
        update();
    }

    private void update() {
        if (!enabled) return; // no setPosition yet, so the servos don't move on init

        double offset = target / DEG_PER_SERVO_RANGE;
        double position = clamp(SERVO_CENTER + (REVERSED ? -offset : offset), 0, 1);
        servo1.setPosition(position);
        servo2.setPosition(position);
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
