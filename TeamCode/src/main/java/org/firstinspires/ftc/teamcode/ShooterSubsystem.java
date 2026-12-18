package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

public class ShooterSubsystem {
    private static final double TICKS_PER_REV = 28.0;

    private final DcMotorEx flywheelMotor;
    private final CRServo feeder;

    private double targetVelocityRps = 0.0;
    private boolean enabled = false;

    private double currentP = -1, currentI = -1, currentD = -1, currentF = -1;

    public ShooterSubsystem(HardwareMap hardwareMap) {
        flywheelMotor = hardwareMap.get(DcMotorEx.class, "FW");
        feeder = hardwareMap.get(CRServo.class, "FD");

        flywheelMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        flywheelMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        setPIDF(25.0, 0.1, 0.0, 14.45);
        feeder.setPower(0.0);
        stop();
    }

    public void setPIDF(double p, double i, double d, double f) {
        if (p != currentP || i != currentI || d != currentD || f != currentF) {
            currentP = p;
            currentI = i;
            currentD = d;
            currentF = f;
            flywheelMotor.setPIDFCoefficients(
                    DcMotor.RunMode.RUN_USING_ENCODER,
                    new PIDFCoefficients(p, i, d, f)
            );
        }
    }

    public void setEnabled(boolean enabled) {
        this.enabled = enabled;
    }

    public void toggle(double presetVelocityRps) {
        enabled = !enabled;
        targetVelocityRps = enabled ? presetVelocityRps : 0.0;
    }

    public void setTargetVelocity(double velocityRps) {
        targetVelocityRps = velocityRps;
        if (enabled) {
            flywheelMotor.setVelocity(targetVelocityRps * TICKS_PER_REV);
        }
    }

    public void setFeederPower(double power) {
        feeder.setPower(power);
    }

    public void update(double presetVelocityRps) {
        if (enabled) {
            targetVelocityRps = presetVelocityRps;
        }
        flywheelMotor.setVelocity(enabled ? targetVelocityRps * TICKS_PER_REV : 0.0);
    }

    public void update(double p, double i, double d, double f, double presetVelocityRps) {
        setPIDF(p, i, d, f);
        update(presetVelocityRps);
    }

    public double getTargetVelocity() {
        return targetVelocityRps;
    }

    public double getCurrentVelocity() {
        return flywheelMotor.getVelocity() / TICKS_PER_REV;
    }

    public void stop() {
        enabled = false;
        targetVelocityRps = 0.0;
        flywheelMotor.setVelocity(0.0);
        feeder.setPower(0.0);
    }
}