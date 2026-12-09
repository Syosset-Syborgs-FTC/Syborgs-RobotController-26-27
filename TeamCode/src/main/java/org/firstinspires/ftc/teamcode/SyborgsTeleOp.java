package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

@TeleOp(name = "SyborgsTeleOp")
@Config
public class SyborgsTeleOp extends OpMode {

    public static double P = 25.0;
    public static double I = 0.1;
    public static double D = 0.0;
    public static double F = 14.45;
    public static double FLYWHEEL_VELOCITY = 50.0;

    private DcMotor leftFront;
    private DcMotor rightFront;
    private DcMotor leftBack;
    private DcMotor rightBack;

    private DcMotor intakeMotor;
    private DcMotorEx flywheelMotor;
    private CRServo intakeLeft;
    private CRServo intakeRight;
    private CRServo feeder;

    private double flywheelTarget = 0.0;
    private boolean flywheelEnabled = false;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        FLYWHEEL_VELOCITY = 50.0;

        leftFront = hardwareMap.get(DcMotor.class, "FL");
        rightFront = hardwareMap.get(DcMotor.class, "FR");
        leftBack = hardwareMap.get(DcMotor.class, "BL");
        rightBack = hardwareMap.get(DcMotor.class, "BR");

        intakeMotor = hardwareMap.get(DcMotor.class, "IN");
        intakeLeft = hardwareMap.get(CRServo.class, "IL");
        intakeRight = hardwareMap.get(CRServo.class, "IR");
        feeder = hardwareMap.get(CRServo.class, "FD");
        flywheelMotor = hardwareMap.get(DcMotorEx.class, "FW");

        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);
        leftBack.setDirection(DcMotorSimple.Direction.REVERSE);
        rightFront.setDirection(DcMotorSimple.Direction.FORWARD);
        rightBack.setDirection(DcMotorSimple.Direction.FORWARD);
        intakeLeft.setDirection(DcMotorSimple.Direction.REVERSE);

        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        stopAndResetEncoders();
        setRunMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        flywheelMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheelMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        flywheelMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        flywheelTarget = 0.0;
        flywheelEnabled = false;
    }

    @Override
    public void loop() {
        drive(gamepad1);
        intake();
        shoot();
        runFlywheel();
    }

    public void drive(Gamepad gamepad) {
        double y = -gamepad.left_stick_y;
        double x = gamepad.left_stick_x;
        double rx = gamepad.right_stick_x;
        drive(x, y, rx);
    }

    public void drive(double x, double y, double rx) {
        double strafeX = 1.1 * x;
        double denominator = Math.max(Math.abs(y) + Math.abs(strafeX) + Math.abs(rx), 1.0);

        double frontLeftPower = (y + strafeX + rx) / denominator;
        double backLeftPower = (y - strafeX + rx) / denominator;
        double frontRightPower = (y - strafeX - rx) / denominator;
        double backRightPower = (y + strafeX - rx) / denominator;

        leftFront.setPower(frontLeftPower);
        leftBack.setPower(backLeftPower);
        rightFront.setPower(frontRightPower);
        rightBack.setPower(backRightPower);
    }

    public void setIntake(double power) {
        intakeMotor.setPower(power);
        intakeLeft.setPower(power);
        intakeRight.setPower(power);
    }

    public void intake() {
        if (gamepad1.left_bumper) {
            setIntake(-1.0);
            feeder.setPower(-1.0);
        } else if (gamepad1.right_bumper) {
            setIntake(1.0);
        } else {
            setIntake(0.0);
        }
    }

    public void shoot() {
        if (gamepad1.right_trigger_pressed) {
            feeder.setPower(1.0);
        } else if (!gamepad1.left_bumper) {
            feeder.setPower(0.0);
        }
    }

    public void runFlywheel() {
        if (gamepad1.dpadUpWasPressed()) {
            FLYWHEEL_VELOCITY += 2.5;
            flywheelTarget = FLYWHEEL_VELOCITY;
        }
        if (gamepad1.dpadDownWasPressed()) {
            FLYWHEEL_VELOCITY -= 2.5;
            flywheelTarget = FLYWHEEL_VELOCITY;
        }
        if (gamepad1.aWasPressed()) {
            flywheelEnabled = !flywheelEnabled;
            flywheelTarget = flywheelEnabled ? FLYWHEEL_VELOCITY : 0.0;
        }

        flywheelMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(P, I, D, F));
        flywheelMotor.setVelocity(flywheelTarget * 28.0);

        telemetry.addData("Flywheel target (if enabled)", FLYWHEEL_VELOCITY);
        telemetry.addData("Target velocity", flywheelTarget);
        telemetry.addData("Flywheel velocity", flywheelMotor.getVelocity() / 28.0);
    }

    @Override
    public void stop() {
        drive(0.0, 0.0, 0.0);
    }

    public void setRunMode(DcMotor.RunMode mode) {
        leftFront.setMode(mode);
        rightFront.setMode(mode);
        leftBack.setMode(mode);
        rightBack.setMode(mode);
    }
    public void stopAndResetEncoders() {
        setRunMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
    }
}
