package org.firstinspires.ftc.teamcode.subsystems;


import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.behaviors.ConflictBehavior;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.Intake.IntakeSystem;
import org.firstinspires.ftc.teamcode.subsystems.Launch.Gate;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.CommandOpMode;
import org.firstinspires.ftc.teamcode.util.ShootingCalc;
import org.firstinspires.ftc.teamcode.util.ShotTable;

@Config
public class Auto extends CommandOpMode {

    public static double flywheelspeed = 0, anglepivot = 0.24, anglenorm = 0, anglenou = 1;
    Alliance alliance;
    public Pose Goal;
    Pose robopose= null;
    Pose turpose=null;
    public static boolean useShotTable = true;
    // Turret hold: when true, auto-aim is ignored and the turret stays at turretHoldAngle.
    public static boolean turretHold = false, useCurrentAngleForHold = true;
    public static double turretHoldAngle = 0;
    public RoboModules r;
    double distance;
    public IntakeSystem is;


    ElapsedTime timp;

    public Auto(Alliance alliance,HardwareMap hardwaremap) {
        r = new RoboModules(hardwaremap);
        is = r.is;

        this.alliance = alliance;
        if (this.alliance == Alliance.RED)
            Goal = ShootingCalc.RED_AUD_AUTO;
        else
            Goal = ShootingCalc.BLUE_REAR;
        turretHold = false;
        useShotTable = true; // static: a stopped auto could have left it off
    }


    public void telemetry(Telemetry telemetry) {
        telemetry.addData("flywheelspeed", flywheelspeed);
        telemetry.addData("lRPM", r.l.getRPM());
        telemetry.addData("eroor", flywheelspeed - r.l.getRPM());
        telemetry.addData("errortur", Math.toDegrees(anglenorm) - r.t.getRawAngleDegrees());
        telemetry.addData("Pose",robopose);
        telemetry.addData("TurPose",turpose);
        telemetry.addData("turangle", r.t.getRawAngleDegrees());
        telemetry.addData("turlookup", Math.toDegrees(anglenorm) );
        telemetry.addData("distanta",distance);
        telemetry.update();
    }
    /** Set by enable() at start(); until then update() only tracks the pose (init_loop). */
    private boolean enabled = false;
    /** True from gate open to gate close. update() puts the intake in SHOOT while it is true. */
    boolean shooting = false;
    /** True from the start of launch() to gate close: the only time the hood servo is commanded. */
    boolean hoodActive = false;
    /** Intake mode the routine asked for; applied every loop unless shooting. */
    private IntakeSystem.State desiredIntake = IntakeSystem.State.OFF;

    public void enable() {
        enabled = true;
    }

    /**
     * Call every loop. Runs all subsystem updates directly (no scheduler), same order as Tele.update().
     */
    public void update(Pose pose){
        is.updatePid();
        if (pose == null) return;
        robopose=pose;
        turpose = getTurretPose(pose);
        if (!enabled) return;

        // RPM + hood keep updating during the shot too, same as Tele.
        shootcalc();
        r.l.updateshooting(flywheelspeed);
        r.t.setShooting(hoodActive); // no full-turn swing from launch() to gate close
        turret();
        r.t.tester();
        r.l.tester();
        // The hood only moves for a shot; otherwise the servo holds its last position.
        if (hoodActive) {
            r.p.setPos(anglepivot);
            r.p.tester();
        }
        // Intake is set directly every loop, so shooting can never block or override it.
        is.set(shooting ? IntakeSystem.State.SHOOT : desiredIntake);
        r.f.update(is.tavalug.isDown());
    }

    /** Selects the intake state; applied by update() every loop. */
    public CommandBuilder intake(IntakeSystem.State mode) {
        return sequential(instant(() -> desiredIntake = mode));
    }
    public void changegoal(){
        Goal=ShootingCalc.otherAuto(alliance,Goal);
    }

    /** Open gate + set hood, 250 ms for the hood to arrive (same as Tele), intake SHOOT for 400 ms, close gate. */
    public Command launch() {
        return sequential(
                instant(() -> {
                    hoodActive = true;
                    r.g.setMode(Gate.Mode.OPEN);
                }),
                waitMs(250),
                instant(()->      shooting = true),
                waitMs(400),
                instant(() -> {
                    r.g.setMode(Gate.Mode.CLOSE);
                    shooting = false;
                    hoodActive = false;
                })
        );
    }
    /**
     * Sets the flywheel RPM and hood angle by hand and turns the SpdhotTable lookup OFF,
     * so shootcalc() stops overwriting them. Use useTableShot() to go back to the table.
     * Example: auto.setShot(2450, 0.27)
     */
    public Command setShot(double rpm, double hoodAngle) {
        return instant(() -> {
            useShotTable = false;
            flywheelspeed = rpm;
            anglepivot = hoodAngle;
        });
    }

    /** Switches back to ShotTable-driven RPM + hood (distance to goal). */
    public Command useTableShot() {
        return instant(() -> useShotTable = true);
    }

    /**
     * Toggles turret hold. When turned on, goal-tracking is ignored and the turret is held at
     * turretHoldAngle (degrees, robot frame). If useCurrentAngleForHold is true, the angle the
     * turret is at when toggled on is captured and held instead. Toggle again to resume tracking.
     */
    public Command toggleTurretHold() {
        return instant(() -> {
            turretHold = !turretHold;
            if (turretHold && useCurrentAngleForHold)
                turretHoldAngle = r.t.getRawAngleDegrees();
        });
    }

    /**
     * Toggles turret hold, setting the hold angle (degrees, robot frame) when it turns on.
     * Calling it again turns hold off and resumes goal tracking.
     */
    public Command toggleTurretHold(double angleDeg) {
        return instant(() -> {
            turretHold = !turretHold;
            if (turretHold) turretHoldAngle = angleDeg;
        });
    }

    public void shootcalc() {
        if (!useShotTable || robopose == null || turpose == null || Goal == null) return;
        distance = Math.hypot(Goal.x() - turpose.x(), Goal.y() - turpose.y());
        ShotTable.Shot shot = ShotTable.get(ShootingCalc.isRear(Goal), Math.abs(distance));
        flywheelspeed = shot.rpm;
        anglepivot = shot.hood;
    }


    Pose getTurretPose(Pose robot) {
        double h = robot.heading();
        double cos = Math.cos(h), sin = Math.sin(h);
        return new Pose(
                robot.x() + Tele.TURRET_OFFSET_X * cos - Tele.TURRET_OFFSET_Y * sin,
                robot.y() + Tele.TURRET_OFFSET_X * sin + Tele.TURRET_OFFSET_Y * cos,
                h);
    }

    void turret() {
        if (turretHold) {
            r.t.setTargetDegrees(turretHoldAngle);
            return;
        }
        if (robopose == null || turpose == null) return;
        // Aim from the turret's own position, not from the robot center.
        double dx = Goal.x() - turpose.x();
        double dy = Goal.y() - turpose.y();
        // Too close to the goal: stop tracking, the turret keeps its last angle (same limit as Tele).
        if (Math.hypot(dx, dy) < Tele.TURRET_MIN_DIST) return;
        // Field-frame bearing from the turret to the goal.
        double theta = Math.atan2(dy, dx);

        anglenou = theta;
        // Turret angle relative to the robot: 0 = robot forward, CCW positive.
        anglenorm = theta - robopose.heading();

        // Wrap to [-180, 180] degrees.
        while (anglenorm > Math.PI) anglenorm -= 2 * Math.PI;
        while (anglenorm < -Math.PI) anglenorm += 2 * Math.PI;

        r.t.setTargetDegrees(Math.toDegrees(anglenorm));
    }



}
