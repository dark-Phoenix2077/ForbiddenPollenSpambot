package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

public class turret {

    // all variables to be tuned/confirmed
    private String[] turretServoNames = {"turretA", "turretB", "turretC", "turretD"};
    private int[] turretServoDirs = {1, 1, 1, 1};
    private String turretFeedbackName = "turretFeedback";
    private String flywheelName = "flywheel";
    private String flywheel2Name = "flywheel2";
    private String hoodName = "hood";

    private double turretFeedbackMaxVolts = 3.3;
    private double turretFeedbackMinValidVolts = 0.05;
    private double turretServoZeroDeg = 180;
    private double turretGearRatio = (60.0 / 20.0) * (30.0 / 81.0);
    private double turretLimitDeg = 170;
    private double turretKp = 0.01;
    private double turretKff = 0.0004;
    private double turretTolDeg = 1.5;
    private double turretMaxPower = 1.0;
    private int turretDir = 1;

    private double turretOffsetX = 0;
    private double turretOffsetY = 0;
    private double latencySeconds = 0.10;
    private int virtualIterations = 3;

    private double pivotX = 3.0;
    private double pivotZ = 10.0;
    private double exitRadius = 5.0;
    private double exitPhiDeg = 20;
    private double hoodMinDeg = 25;
    private double hoodMaxDeg = 65;
    private double launchA0 = 5;
    private double launchA1 = 0.95;

    private double hoodServoAtZero = 0.0;
    private double hoodServoPerDeg = 0.01;
    private double hoodDegPerSec = 200;
    private double hoodDeadbandDeg = 0.1;
    private double hoodTolDeg = 1.0;

    private double wheelRadius = 1.417;
    private double speedEfficiency = 0.45;
    private double efficiencyPerThousandRpm = 0.0;
    private double efficiencyReferenceRpm = 3000;
    private double maxRpm = 6000;
    private double minForwardDistance = 1.0;

    private double ballDiameter = 2.8;
    private double ballMassKg = 0.025;
    private double gapAtHoodMin = 2.5;
    private double gapAtHoodMax = 2.5;
    private double efficiencyReferenceHoodDeg = 45;
    private double efficiencyPerCompressionFraction = 0.0;
    private double exitRadiusPerCompression = 0.0;

    private double dragCoefficient = 0.5;
    private double magnusLiftRatio = 0.0;

    private double targetHeight = 38;
    private double entryAngleDeg = -45;

    private double tableMin = 20;
    private double tableMax = 170;
    private double tableStep = 1.0;

    private double flyTicksPerRev = 28;
    private double flyKv = 1.0 / 2800.0;
    private double flyKp = 0.0005;
    private double flyBangError = 250;
    private double flyTolFraction = 0.015;
    private double idleRpm = 1500;

    private double nominalVoltage = 12.5;
    private double voltageFilter = 0.3;
    private double voltageReadInterval = 0.1;
    private double minBatteryVolts = 9.0;
    private double usableRpmFraction = 0.9;


    // static variables
    private final double gravity = 386.09;
    private final double airDensity = 1.2;
    private final double integrationStep = 0.004;
    private final double maxFlightSeconds = 3.0;
    private final double lowestSpeed = 30;
    private final int hoodSearchIterations = 9;
    private final int speedSearchIterations = 14;

    private CRServo[] turretServos;
    private AnalogInput turretFeedback;
    private DcMotorEx fly;
    private DcMotorEx fly2;
    private Servo hood;
    private VoltageSensor battery;
    private final ElapsedTime clock = new ElapsedTime();

    private int rows;
    private double[] hoodTable;
    private double[] rpmTable;
    private double[] timeTable;
    private double[] entryTable;
    private boolean[] validTable;

    private double shotHoodDeg = 45;
    private double shotRpm = 0;
    private double shotFlightTime = 0;
    private double shotEntryDeg = 0;
    private boolean shotValid = false;
    private boolean enabled = false;

    private double virtualX = 0;
    private double virtualY = 0;
    private double turretTargetDeg = 0;
    private double hoodEstimateDeg = 45;
    private double lastHoodWritten = -999;
    private double lastTime = 0;
    private double lastVoltageRead = -1;
    private double voltage = 12.5;

    public void init(HardwareMap hw) {
        turretServos = new CRServo[turretServoNames.length];
        for (int i = 0; i < turretServos.length; i++) {
            turretServos[i] = hw.get(CRServo.class, turretServoNames[i]);
        }
        turretFeedback = hw.get(AnalogInput.class, turretFeedbackName);

        fly = hw.get(DcMotorEx.class, flywheelName);
        fly2 = hw.tryGet(DcMotorEx.class, flywheel2Name);
        fly.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        fly.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        if (fly2 != null) {
            fly2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            fly2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        hood = hw.get(Servo.class, hoodName);
        battery = hw.voltageSensor.iterator().next();
        voltage = battery.getVoltage();
        buildTable();
        clock.reset();
    }

    public void track(double x, double y, double headingRad,
                      double vx, double vy, double omegaRadPerSec,
                      double targetX, double targetY) {
        double predictedHeading = headingRad + omegaRadPerSec * latencySeconds;
        double c = Math.cos(predictedHeading);
        double s = Math.sin(predictedHeading);
        double axisX = x + vx * latencySeconds + turretOffsetX * c - turretOffsetY * s;
        double axisY = y + vy * latencySeconds + turretOffsetX * s + turretOffsetY * c;

        virtualX = targetX;
        virtualY = targetY;
        for (int i = 0; i < virtualIterations; i++) {
            if (!lookup(Math.hypot(virtualX - axisX, virtualY - axisY))) {
                break;
            }
            virtualX = targetX - vx * shotFlightTime;
            virtualY = targetY - vy * shotFlightTime;
        }
        lookup(Math.hypot(virtualX - axisX, virtualY - axisY));

        aimAzimuth(Math.atan2(virtualY - axisY, virtualX - axisX), headingRad, omegaRadPerSec);
        drive();
    }

    public void aimAzimuth(double angleToTargetRad, double headingRad, double omegaRadPerSec) {
        double relative = wrapDeg(Math.toDegrees(angleToTargetRad - headingRad));
        turretTargetDeg = clamp(relative, -turretLimitDeg, turretLimitDeg);

        double volts = turretFeedback.getVoltage();
        if (volts < turretFeedbackMinValidVolts || volts > turretFeedbackMaxVolts + 0.2) {
            setTurretPower(0);
            return;
        }

        double omegaDeg = Math.toDegrees(omegaRadPerSec);
        double error = turretTargetDeg - getTurretAngleDeg();
        double power = turretKp * error + turretKff * (-omegaDeg);
        setTurretPower(clamp(power, -1, 1));
    }

    public void setTrajectory(double horizontalDistance) {
        lookup(horizontalDistance);
        drive();
    }

    public void setEnabled(boolean on) {
        enabled = on;
    }

    public void setTargetProfile(double height, double entryAngleDegrees) {
        if (height != targetHeight || entryAngleDegrees != entryAngleDeg) {
            targetHeight = height;
            entryAngleDeg = entryAngleDegrees;
            buildTable();
        }
    }

    public boolean isReady() {
        return shotValid && isRpmReachable() && flywheelReady() && hoodReady() && turretReady();
    }

    public boolean flywheelReady() {
        double target = shotRpm / 60.0 * flyTicksPerRev;
        return enabled && target > 0 && voltage >= minBatteryVolts
                && Math.abs(fly.getVelocity() - target) < flyTolFraction * target;
    }

    public boolean hoodReady() {
        return Math.abs(hoodEstimateDeg - clamp(shotHoodDeg, hoodMinDeg, hoodMaxDeg)) < hoodTolDeg;
    }

    public boolean turretReady() {
        return Math.abs(turretTargetDeg - getTurretAngleDeg()) < turretTolDeg;
    }

    public boolean isRpmReachable() {
        return shotRpm <= reachableRpm();
    }

    public boolean isTrajectoryValid() {
        return shotValid;
    }

    public double getFlightTime() {
        return shotFlightTime;
    }

    public double getHoodDeg() {
        return shotHoodDeg;
    }

    public double getTargetRpm() {
        return shotRpm;
    }

    public double getEntryAngleDeg() {
        return shotEntryDeg;
    }

    public double getReachableRpm() {
        return reachableRpm();
    }

    public double getBatteryVolts() {
        return voltage;
    }

    public double getCompressionAtHood(double hoodDeg) {
        return compressionAt(hoodDeg);
    }

    public double getFlywheelRpm() {
        return fly.getVelocity() / flyTicksPerRev * 60.0;
    }

    public double getTurretAngleDeg() {
        return turretDir * wrapDeg(getTurretServoDeg() - turretServoZeroDeg) * turretGearRatio;
    }

    public double getTurretServoDeg() {
        return turretFeedback.getVoltage() / turretFeedbackMaxVolts * 360.0;
    }

    public double getTurretTargetDeg() {
        return turretTargetDeg;
    }

    public double getVirtualX() {
        return virtualX;
    }

    public double getVirtualY() {
        return virtualY;
    }

    private double reachableRpm() {
        return maxRpm * usableRpmFraction * Math.min(1.0, voltage / nominalVoltage);
    }

    private double gapAt(double hoodDeg) {
        double t = (hoodDeg - hoodMinDeg) / (hoodMaxDeg - hoodMinDeg);
        return gapAtHoodMin + clamp(t, 0, 1) * (gapAtHoodMax - gapAtHoodMin);
    }

    private double compressionAt(double hoodDeg) {
        return Math.max(0, ballDiameter - gapAt(hoodDeg));
    }

    private double efficiencyAt(double hoodDeg) {
        double fraction = compressionAt(hoodDeg) / ballDiameter;
        double reference = compressionAt(efficiencyReferenceHoodDeg) / ballDiameter;
        return speedEfficiency + efficiencyPerCompressionFraction * (fraction - reference);
    }

    private double exitRadiusAt(double hoodDeg) {
        return exitRadius + exitRadiusPerCompression
                * (compressionAt(hoodDeg) - compressionAt(efficiencyReferenceHoodDeg));
    }

    private double rpmFor(double ballSpeed, double hoodDeg) {
        double base = efficiencyAt(hoodDeg);
        double rpm = ballSpeed / (Math.max(0.05, base) * wheelRadius) * 60.0 / (2 * Math.PI);
        for (int i = 0; i < 3; i++) {
            double eff = base + efficiencyPerThousandRpm * (rpm - efficiencyReferenceRpm) / 1000.0;
            rpm = ballSpeed / (Math.max(0.05, eff) * wheelRadius) * 60.0 / (2 * Math.PI);
        }
        return rpm;
    }

    private double dragK() {
        double radiusMeters = ballDiameter * 0.0254 / 2.0;
        double area = Math.PI * radiusMeters * radiusMeters;
        double perMeter = 0.5 * airDensity * dragCoefficient * area / ballMassKg;
        return perMeter * 0.0254;
    }

    private double[] simulate(double theta, double speed, double distance) {
        double k = dragK();
        double x = 0;
        double z = 0;
        double vx = speed * Math.cos(theta);
        double vz = speed * Math.sin(theta);
        double t = 0;
        double px = 0;
        double pz = 0;
        double pt = 0;
        while (x < distance) {
            if (t > maxFlightSeconds || vx <= 0) {
                return null;
            }
            double sp = Math.sqrt(vx * vx + vz * vz);
            double ax = -k * sp * (vx + magnusLiftRatio * vz);
            double az = -gravity - k * sp * (vz - magnusLiftRatio * vx);
            vx += ax * integrationStep;
            vz += az * integrationStep;
            px = x;
            pz = z;
            pt = t;
            x += vx * integrationStep;
            z += vz * integrationStep;
            t += integrationStep;
        }
        double f = (distance - px) / (x - px);
        return new double[]{pz + f * (z - pz), Math.atan2(vz, vx), pt + f * integrationStep};
    }

    private double solveSpeed(double theta, double distance, double heightGap) {
        double lo = lowestSpeed;
        double hi = maxRpm * usableRpmFraction / 60.0 * 2 * Math.PI * wheelRadius;
        double[] top = simulate(theta, hi, distance);
        if (top == null || top[0] < heightGap) {
            return Double.NaN;
        }
        double[] bottom = simulate(theta, lo, distance);
        if (bottom != null && bottom[0] > heightGap) {
            return Double.NaN;
        }
        for (int i = 0; i < speedSearchIterations; i++) {
            double mid = 0.5 * (lo + hi);
            double[] r = simulate(theta, mid, distance);
            if (r == null || r[0] < heightGap) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        return 0.5 * (lo + hi);
    }

    private double entryAtHood(double hoodDeg, double distance) {
        double a = Math.toRadians(hoodDeg + exitPhiDeg);
        double r = exitRadiusAt(hoodDeg);
        double d = distance - (pivotX + r * Math.cos(a));
        double dh = targetHeight - (pivotZ + r * Math.sin(a));
        if (d <= minForwardDistance) {
            return Double.NaN;
        }
        double theta = Math.toRadians(launchFromHood(hoodDeg));
        double v = solveSpeed(theta, d, dh);
        if (Double.isNaN(v)) {
            return Double.NaN;
        }
        double[] r2 = simulate(theta, v, d);
        return r2 == null ? Double.NaN : r2[1];
    }

    private boolean lookup(double distance) {
        double f = (distance - tableMin) / tableStep;
        shotValid = false;
        if (f < 0 || f > rows - 1) {
            return false;
        }
        int i = (int) Math.min(rows - 2, Math.floor(f));
        double t = f - i;
        if (!validTable[i] || !validTable[i + 1]) {
            return false;
        }
        shotHoodDeg = hoodTable[i] + t * (hoodTable[i + 1] - hoodTable[i]);
        shotRpm = rpmTable[i] + t * (rpmTable[i + 1] - rpmTable[i]);
        shotFlightTime = timeTable[i] + t * (timeTable[i + 1] - timeTable[i]);
        shotEntryDeg = entryTable[i] + t * (entryTable[i + 1] - entryTable[i]);
        shotValid = true;
        return true;
    }

    private void drive() {
        double now = clock.seconds();
        double dt = Math.max(1e-3, now - lastTime);
        lastTime = now;

        double hoodCommand = clamp(shotHoodDeg, hoodMinDeg, hoodMaxDeg);
        if (Math.abs(hoodCommand - lastHoodWritten) > hoodDeadbandDeg) {
            hood.setPosition(clamp(hoodServoAtZero + hoodServoPerDeg * hoodCommand, 0, 1));
            lastHoodWritten = hoodCommand;
        }
        double step = hoodDegPerSec * dt;
        hoodEstimateDeg += clamp(lastHoodWritten - hoodEstimateDeg, -step, step);

        double rpm = !enabled ? 0 : (shotValid ? shotRpm : idleRpm);
        double targetTps = rpm / 60.0 * flyTicksPerRev;

        if (now - lastVoltageRead > voltageReadInterval) {
            double raw = battery.getVoltage();
            voltage += voltageFilter * (raw - voltage);
            lastVoltageRead = now;
        }
        double safeVoltage = Math.max(voltage, minBatteryVolts);

        double power;
        if (targetTps <= 0) {
            power = 0;
        } else {
            double error = targetTps - fly.getVelocity();
            if (error > flyBangError) {
                power = 1.0;
            } else if (error < -flyBangError) {
                power = 0.0;
            } else {
                power = (flyKv * targetTps + flyKp * error) * (nominalVoltage / safeVoltage);
            }
        }
        power = clamp(power, 0, 1);
        fly.setPower(power);
        if (fly2 != null) {
            fly2.setPower(power);
        }
    }

    private void setTurretPower(double p) {
        for (int i = 0; i < turretServos.length; i++) {
            turretServos[i].setPower(clamp(p * turretServoDirs[i], -turretMaxPower, turretMaxPower));
        }
    }

    private void buildTable() {
        rows = (int) Math.floor((tableMax - tableMin) / tableStep) + 1;
        hoodTable = new double[rows];
        rpmTable = new double[rows];
        timeTable = new double[rows];
        entryTable = new double[rows];
        validTable = new boolean[rows];
        double wantedEntry = Math.toRadians(entryAngleDeg);
        double tableMaxRpm = maxRpm * usableRpmFraction;

        for (int i = 0; i < rows; i++) {
            double distance = tableMin + i * tableStep;
            double lo = hoodMinDeg;
            double hi = hoodMaxDeg;
            for (int k = 0; k < hoodSearchIterations; k++) {
                double mid = 0.5 * (lo + hi);
                double entry = entryAtHood(mid, distance);
                if (Double.isNaN(entry) || entry > wantedEntry) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            double h = 0.5 * (lo + hi);

            double a = Math.toRadians(h + exitPhiDeg);
            double r = exitRadiusAt(h);
            double d = distance - (pivotX + r * Math.cos(a));
            double dh = targetHeight - (pivotZ + r * Math.sin(a));
            boolean ok = d > minForwardDistance;
            if (ok) {
                double theta = Math.toRadians(launchFromHood(h));
                double v = solveSpeed(theta, d, dh);
                if (Double.isNaN(v)) {
                    ok = false;
                } else {
                    double[] result = simulate(theta, v, d);
                    double rpm = rpmFor(v, h);
                    if (result == null || rpm > tableMaxRpm) {
                        ok = false;
                    } else {
                        hoodTable[i] = h;
                        rpmTable[i] = rpm;
                        timeTable[i] = result[2];
                        entryTable[i] = Math.toDegrees(result[1]);
                    }
                }
            }
            validTable[i] = ok;
        }
    }

    private double launchFromHood(double hoodDeg) {
        return launchA0 + launchA1 * hoodDeg;
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    private static double wrapDeg(double a) {
        while (a > 180) a -= 360;
        while (a <= -180) a += 360;
        return a;
    }
}