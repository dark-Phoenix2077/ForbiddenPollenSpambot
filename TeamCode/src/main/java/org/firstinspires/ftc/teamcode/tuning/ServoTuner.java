package org.firstinspires.ftc.teamcode.tuning;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.globals.Axon;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

import java.util.ArrayList;

// left bumper right bumper pick servo, dpad up down +- stepDeg (10), dpad right left +- fineDeg (1),
// x go to the saved preset 1, y go to the saved preset 2, a write the current angle in the list
// servos: hood, stopper, ramp (Axon Mini) and the turret (both Axon Max together, ramped, kept inside the Turret limits)
// start: turret servo 1 on off, back: turret servo 2 on off (to check each one alone)
@Configurable
@TeleOp(name = "1 Servo Tuner", group = "tuning")
public class ServoTuner extends OpMode {

    public static double stepDeg = 10;
    public static double fineDeg = 1;

    private static final int COUNT = 4;
    private static final String[] NAMES = {"hood", "stopper", "ramp", "turret (both)"};
    private static final String[] PRESET1 = {"hood at hoodMinServoDeg", "stopper open", "ramp deployed", "turret at minServoDeg"};
    private static final String[] PRESET2 = {"hood at hoodMaxServoDeg", "stopper closed", "ramp raised", "turret at maxServoDeg"};

    private TelemetryManager panels;
    private Turret turret;
    private final ServoImplEx[] servos = new ServoImplEx[3];
    private final double[] deg = new double[COUNT];
    private final ArrayList<String> saved = new ArrayList<>();
    private int sel = 0;

    private static double preset(int servo, int which) {
        switch (servo) {
            case 0: return which == 1 ? Shooter.hoodMinServoDeg : Shooter.hoodMaxServoDeg;
            case 1: return which == 1 ? Intake.stopperOpenDeg : Intake.stopperClosedDeg;
            case 2: return which == 1 ? Intake.rampDeployedDeg : Intake.rampRaisedDeg;
            default: return which == 1 ? Turret.minServoDeg : Turret.maxServoDeg;
        }
    }

    @Override
    public void init() {
        panels = PanelsTelemetry.INSTANCE.getTelemetry();
        for (int i = 0; i < 3; i++) {
            servos[i] = hardwareMap.tryGet(ServoImplEx.class, NAMES[i]);
            Axon.setup(servos[i]);
        }
        turret = new Turret(hardwareMap, panels);
        deg[0] = preset(0, 1);
        deg[1] = preset(1, 2);
        deg[2] = preset(2, 2);
        deg[3] = Turret.straightServoDeg;
    }

    @Override
    public void start() {
        for (int i = 0; i < 3; i++) move(i);
        move(3);
    }

    private void move(int i) {
        if (i == 3) {
            deg[3] = Range.clip(deg[3], Math.min(Turret.minServoDeg, Turret.maxServoDeg),
                    Math.max(Turret.minServoDeg, Turret.maxServoDeg));
            turret.setTargetDeg(deg[3]);
            return;
        }
        deg[i] = Range.clip(deg[i], 0, Axon.rangeDeg);
        if (servos[i] != null) servos[i].setPosition(Axon.toPos(deg[i]));
    }

    @Override
    public void loop() {
        if (gamepad1.leftBumperWasPressed()) sel = (sel + COUNT - 1) % COUNT;
        if (gamepad1.rightBumperWasPressed()) sel = (sel + 1) % COUNT;
        if (gamepad1.startWasPressed()) Turret.useTurret1 = !Turret.useTurret1;
        if (gamepad1.backWasPressed()) Turret.useTurret2 = !Turret.useTurret2;

        if (gamepad1.dpadUpWasPressed()) deg[sel] += stepDeg;
        if (gamepad1.dpadDownWasPressed()) deg[sel] -= stepDeg;
        if (gamepad1.dpadRightWasPressed()) deg[sel] += fineDeg;
        if (gamepad1.dpadLeftWasPressed()) deg[sel] -= fineDeg;
        if (gamepad1.xWasPressed()) deg[sel] = preset(sel, 1);
        if (gamepad1.yWasPressed()) deg[sel] = preset(sel, 2);
        move(sel);
        turret.periodic();

        if (gamepad1.aWasPressed()) {
            saved.add(NAMES[sel] + " = " + round(deg[sel]) + " deg");
        }

        panels.addData("range deg (Axon.rangeDeg)", Axon.rangeDeg);
        for (int i = 0; i < COUNT; i++) {
            String tag = (i == sel ? ">> " : "   ") + NAMES[i];
            String missing = i < 3 ? (servos[i] == null ? " (NOT FOUND)" : "")
                    : (turret.hasServo1() && turret.hasServo2() ? "" : " (turret1 or turret2 NOT FOUND)");
            panels.addData(tag, round(deg[i]) + " deg, pos " + round(Axon.toPos(deg[i])) + missing);
        }
        if (sel == 3) {
            panels.addData("turret servo now (ramping to the target)", round(turret.getCommandDeg()));
            panels.addData("turret angle from straight deg", round(turret.getTurretAngleDeg()));
            panels.addData("turret servo 1 on (start) / servo 2 on (back)", Turret.useTurret1 + " / " + Turret.useTurret2);
            panels.addData("travel limits (Turret.minServoDeg, maxServoDeg)", Turret.minServoDeg + " to " + Turret.maxServoDeg);
        }
        panels.addData("saved 1 " + PRESET1[sel], round(preset(sel, 1)) + " deg");
        panels.addData("saved 2 " + PRESET2[sel], round(preset(sel, 2)) + " deg");
        if (sel == 0) {
            panels.addData("hood travel limits (Shooter.hoodMinServoDeg, hoodMaxServoDeg)", Shooter.hoodMinServoDeg + " to " + Shooter.hoodMaxServoDeg);
        }
        int from = Math.max(0, saved.size() - 8);
        for (int i = from; i < saved.size(); i++) {
            panels.addData("list " + (i + 1), saved.get(i));
        }
        panels.update(telemetry);
    }

    private static double round(double v) {
        return Math.round(v * 1000.0) / 1000.0;
    }
}
