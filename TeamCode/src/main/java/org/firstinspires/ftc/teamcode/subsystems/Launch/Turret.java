package org.firstinspires.ftc.teamcode.subsystems.Launch;

import static com.pedropathing.ivy.commands.Commands.infinite;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;

/**
 * Turret angle control for two position servos geared together, + external encoder.
 *
 * Both servos mesh with the same pinion, so they always get the same position:
 *     position = SERVO_CENTER + degrees / degPerServoRange()
 *
 * The servos do the closed loop themselves. The encoder only reports the real angle
 * (telemetry, atTarget, turret hold). Encoder zero must be the angle at SERVO_CENTER.
 */
@Config
public class Turret {
    // Servo position that points the turret at 0 deg (robot forward).
    public static double SERVO_CENTER = 0.526;
    // ---- Gear train: servo horn gear -> idler, compounded idler -> turret ring ----
    // Servo 60T drives 20T (x3 faster); the 31T on the same shaft drives the 76T turret ring.
    // Two meshes = the turret turns the SAME way as the servo horn.
    public static int SERVO_GEAR_T = 60, IDLER_IN_T = 20, IDLER_OUT_T = 31, TURRET_GEAR_T = 76;
    /** Servo horn degrees for a full position move 0 -> 1 (Axon Mini MK2, 500-2500 us = 360 deg). */
    public static double SERVO_TRAVEL_DEG = 348.13; // measured: 426 turret deg per 0..1 / 1.2237 gear ratio
    // Flip if a positive angle turns the turret clockwise (it should be counter-clockwise).
    public static boolean REVERSED = true;

    public static double TOLERANCE_DEG = 5;
    // New targets closer than this to the current target are ignored (the turret doesn't move).
    public static double DEADBAND_DEG = 2;

    // Allowed turret range (cables / hard stops). The turret is never commanded outside it.
    // The servo range (servoMinDeg()..servoMaxDeg(), about -220..220 with this gearing and center 0.5) is
    // ALSO applied on top, so a target the servos can't physically reach is never accepted
    // (before, MAX_DEG was 200 but the servos stop at 185: 185..200 was silently clamped).
    public static double MIN_DEG = -195;
    public static double MAX_DEG = 195;
    /**
     * During a shot the turret never swings a full turn around to the other end of its range: it stops
     * at the limit and goes around after the shot. false = the old behaviour (can swing mid-shot).
     */
    public static boolean NO_LOOP_WHILE_SHOOTING = true;

    // Encoder ticks per turret degree = 8192 ticks/rev * 2.923 encoder revs per turret rev / 360.
    public static double    TICKS_PER_DEG = 8192 * 2.923 / 360.0;

    /**
     * false (default): NO external encoder. The angle is ESTIMATED: it moves toward the target at
     * SERVO_SPEED_DEG_S (servos are position servos, they get there on their own).
     * true: the angle is read from the encoder on the "FR" port, like before.
     * Read once when the OpMode starts (constructor).
     */
    public static boolean USE_ENCODER = false;
    /**
     * Turret speed the servos reach, deg/s (only used without encoder). Too HIGH = shots fire
     * before the turret arrives; too LOW = shots wait longer than needed. Tune: give a 180 deg
     * turn, time how long it takes by eye (video), speed = 180 / seconds.
     */
    public static double SERVO_SPEED_DEG_S = 400;

    /** Axon Mini MK2 full PWM range, microseconds (FTC default is 600-2400). */
    public static final double PWM_MIN_US = 500, PWM_MAX_US = 2500;

    private final ServoImplEx servo1, servo2;
    private final DcMotorEx encoder; // null without encoder
    private final boolean useEncoder;

    private double target = 0;
    private boolean shooting = false; // a shot is in progress: no full-turn swings
    private boolean enabled = false; // stays unpowered until a target is set
    private double servoPosition = Double.NaN; // last position sent to both servos

    // Estimate (no encoder).
    private double estimate = 0, estimateRate = 0;
    private long lastNs = 0;

    public Turret(HardwareMap hardwareMap) {
        servo1 = hardwareMap.get(ServoImplEx.class, "tur1");
        servo2 = hardwareMap.get(ServoImplEx.class, "tur2");
        PwmControl.PwmRange axonRange = new PwmControl.PwmRange(PWM_MIN_US, PWM_MAX_US);
        servo1.setPwmRange(axonRange);
        servo2.setPwmRange(axonRange);
        useEncoder = USE_ENCODER;
        if (useEncoder) {
            // Not reset here on purpose: the angle carries over from auto to teleop.
            encoder = hardwareMap.get(DcMotorEx.class, "FR");
            encoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        } else {
            encoder = null;
        }
    }

    public boolean hasEncoder() {
        return useEncoder;
    }

    public void resetEncoder() {
        if (!useEncoder) return;
        encoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        encoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    /** Turret angle: from the encoder, or the estimate when there is no encoder. */
    public double getRawAngleDegrees() {
        if (!useEncoder) return estimate;
        return encoder.getCurrentPosition() / TICKS_PER_DEG;
    }

    /** Call every loop before setTargetDegrees(): true from the trigger press to the gate closing. */
    public void setShooting(boolean shooting) {
        this.shooting = shooting;
    }

    public void setTargetDegrees(double degrees) {
        setTargetDegrees(degrees, DEADBAND_DEG);
    }

    /** Same, with its own deadband (Tele uses a small one, so the turret moves smoothly while spinning). */
    public void setTargetDegrees(double degrees, double deadband) {
        if (Double.isNaN(degrees)) return;
        double t = shooting && enabled && NO_LOOP_WHILE_SHOOTING
                ? limitNoLoop(degrees, target)
                : limit(degrees, enabled ? target : 0);
        // Deadband: ignore changes smaller than DEADBAND_DEG from the last accepted target.
        if (!enabled || Math.abs(t - target) >= deadband) target = t;
        enabled = true;
    }

    /**
     * Fits an angle into [MIN_DEG, MAX_DEG]. The same direction can be reached a full turn apart
     * (e.g. 185 and -175): takes the one closest to the current target, so with the goal behind
     * the robot the turret continues past 180 instead of swinging 360 the other way.
     * If no equivalent fits (the gap between the limits), it stops at the nearest limit.
     */
    private static double limit(double degrees, double current) {
        double lo = Math.max(MIN_DEG, servoMinDeg());
        double hi = Math.min(MAX_DEG, servoMaxDeg());
        double a = degrees;
        while (a - 360 >= lo) a -= 360;
        while (a < lo) a += 360;
        if (a <= hi) { // a = the lowest equivalent angle in range
            double best = a;
            for (double c = a + 360; c <= hi; c += 360)
                if (Math.abs(c - current) < Math.abs(best - current)) best = c;
            return best;
        }

        // Unreachable direction: go to whichever limit is closer (angle-wise).
        double toMax = Math.abs(wrap180(a - hi));
        double toMin = Math.abs(wrap180(a - lo));
        return toMax <= toMin ? hi : lo;
    }

    /** Shortest way from the current target, stopped at the limit instead of going around. */
    private static double limitNoLoop(double degrees, double current) {
        double lo = Math.max(MIN_DEG, servoMinDeg());
        double hi = Math.min(MAX_DEG, servoMaxDeg());
        return clamp(current + wrap180(degrees - current), lo, hi);
    }

    /** Turret degrees per servo-horn degree: (60/20) * (31/76) = 1.224. */
    public static double gearRatio() {
        return ((double) SERVO_GEAR_T / IDLER_IN_T) * ((double) IDLER_OUT_T / TURRET_GEAR_T);
    }

    /** Turret degrees for a full servo move 0 -> 1: 360 * 1.224 = 440.5. */
    public static double degPerServoRange() {
        return SERVO_TRAVEL_DEG * gearRatio();
    }

    /** Lowest turret angle the servos can reach (servo position 0 or 1, depending on REVERSED). */
    public static double servoMinDeg() {
        return REVERSED ? -(1 - SERVO_CENTER) * degPerServoRange() : -SERVO_CENTER * degPerServoRange();
    }

    /** Highest turret angle the servos can reach. */
    public static double servoMaxDeg() {
        return REVERSED ? SERVO_CENTER * degPerServoRange() : (1 - SERVO_CENTER) * degPerServoRange();
    }

    /** Sends a raw servo position to both servos (calibration only; turns off normal control). */
    public void setRawServo(double position) {
        enabled = false;
        lastNs = 0;
        position = clamp(position, 0, 1);
        servo1.setPosition(position);
        servo2.setPosition(position);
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
        if (!useEncoder) return estimateRate;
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
        if (!enabled) return; // no setPosition yet, so the servUSE_ENCODERos don't move on init

        // Estimated angle: moves toward the target at the servo speed.
        long now = System.nanoTime();
        double dt = lastNs == 0 ? 0 : Math.min((now - lastNs) / 1e9, 0.1);
        lastNs = now;
        double step = SERVO_SPEED_DEG_S * dt;
        double before = estimate;
        estimate += Math.max(-step, Math.min(step, target - estimate));
        estimateRate = dt > 0 ? (estimate - before) / dt : 0;

        double offset = target / degPerServoRange();
        double position = clamp(SERVO_CENTER + (REVERSED ? -offset : offset), 0, 1);
        servoPosition = position;
        servo1.setPosition(position);
        servo2.setPosition(position);
    }

    /** Last position sent to both servos (NaN until the first target). */
    public double getServoPosition() {
        return servoPosition;
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
