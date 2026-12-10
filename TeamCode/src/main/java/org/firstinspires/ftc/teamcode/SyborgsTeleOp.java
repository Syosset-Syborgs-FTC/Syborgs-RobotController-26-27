package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "SyborgsTeleOp")
@Config
public class SyborgsTeleOp extends OpMode {

    public static double P = 25.0;
    public static double I = 0.1;
    public static double D = 0.0;
    public static double F = 14.45;
    public static double FLYWHEEL_VELOCITY = 50.0;

    private DriveSubsystem drive;
    private IntakeSubsystem intake;
    private ShooterSubsystem shooter;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        FLYWHEEL_VELOCITY = 50.0;

        drive = new DriveSubsystem(hardwareMap);
        intake = new IntakeSubsystem(hardwareMap);
        shooter = new ShooterSubsystem(hardwareMap);
    }

    @Override
    public void loop() {
        updateDrive();
        updateIntakeAndFeeder();
        updateFlywheel();
        updateTelemetry();
    }

    private void updateDrive() {
        double y = -gamepad1.left_stick_y;
        double x = gamepad1.left_stick_x;
        double rx = gamepad1.right_stick_x;
        drive.drive(x, y, rx);
    }

    private void updateIntakeAndFeeder() {
        if (gamepad1.left_bumper) {
            intake.outtake();
            shooter.setFeederPower(-1.0);
        } else if (gamepad1.right_bumper) {
            intake.intakeIn();
            shooter.setFeederPower(gamepad1.right_trigger_pressed ? 1.0 : 0.0);
        } else {
            intake.stop();
            shooter.setFeederPower(gamepad1.right_trigger_pressed ? 1.0 : 0.0);
        }
    }

    private void updateFlywheel() {
        if (gamepad1.dpadUpWasPressed()) {
            FLYWHEEL_VELOCITY += 2.5;
        }
        if (gamepad1.dpadDownWasPressed()) {
            FLYWHEEL_VELOCITY -= 2.5;
        }
        if (gamepad1.aWasPressed()) {
            shooter.toggle(FLYWHEEL_VELOCITY);
        }

        shooter.update(P, I, D, F, FLYWHEEL_VELOCITY);
    }

    private void updateTelemetry() {
        telemetry.addData("Flywheel target (if enabled)", FLYWHEEL_VELOCITY);
        telemetry.addData("Target velocity", shooter.getTargetVelocity());
        telemetry.addData("Flywheel velocity", shooter.getCurrentVelocity());
    }

    @Override
    public void stop() {
        drive.stop();
        intake.stop();
        shooter.stop();
    }
}