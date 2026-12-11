package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

@Autonomous(name = "Auton", group = "Autonomous")
@Config
public class Auton extends LinearOpMode {

    public static double P = 25.0;
    public static double I = 0.1;
    public static double D = 0.0;
    public static double F = 14.45;
    public static double FLYWHEEL_VELOCITY = 50.0;

    private DriveSubsystem drive;
    private IntakeSubsystem intake;
    private ShooterSubsystem shooter;

    @Override
    public void runOpMode() {
        // Telemetry setup with FTC Dashboard support
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        // Initialize hardware subsystems (transferred from TeleOp)
        drive = new DriveSubsystem(hardwareMap);
        intake = new IntakeSubsystem(hardwareMap);
        shooter = new ShooterSubsystem(hardwareMap);

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        // Step 1: Drive forward towards shooting position
        telemetry.addData("Auto Phase", "Driving forward");
        telemetry.update();
        driveForTime(0.0, 0.5, 0.0, 1000);

        // Step 2: Spin up flywheel & shoot
        telemetry.addData("Auto Phase", "Spinning up flywheel & shooting");
        telemetry.update();
        shoot(FLYWHEEL_VELOCITY, 3000);

        // Step 3: Intake while moving forward
        telemetry.addData("Auto Phase", "Intaking");
        telemetry.update();
        intakeAndDrive(1.0, 0.0, 0.3, 0.0, 1500);

        // Step 4: Park / Move back
        telemetry.addData("Auto Phase", "Parking");
        telemetry.update();
        driveForTime(0.0, -0.4, 0.0, 800);

        // Stop all subsystems
        stopAll();
        telemetry.addData("Status", "Complete");
        telemetry.update();
    }

    /**
     * Drives for a specified duration in milliseconds.
     */
    private void driveForTime(double x, double y, double rx, long durationMs) {
        long startTime = System.currentTimeMillis();
        while (opModeIsActive() && (System.currentTimeMillis() - startTime < durationMs)) {
            drive.drive(x, y, rx);
            idle();
        }
        drive.stop();
    }

    /**
     * Spins up the flywheel and feeds items to shoot for a specified duration.
     */
    private void shoot(double velocityRps, long durationMs) {
        shooter.toggle(velocityRps);

        long startTime = System.currentTimeMillis();
        long spinUpTime = 1000; // Allow 1 sec for flywheel to reach target speed

        while (opModeIsActive() && (System.currentTimeMillis() - startTime < durationMs)) {
            shooter.update(P, I, D, F, velocityRps);

            long elapsedTime = System.currentTimeMillis() - startTime;
            if (elapsedTime > spinUpTime) {
                shooter.setFeederPower(1.0);
            }

            telemetry.addData("Flywheel Velocity", shooter.getCurrentVelocity());
            telemetry.addData("Target Velocity", shooter.getTargetVelocity());
            telemetry.update();
            idle();
        }

        shooter.stop();
    }

    /**
     * Runs intake while simultaneously driving.
     */
    private void intakeAndDrive(double intakePower, double x, double y, double rx, long durationMs) {
        long startTime = System.currentTimeMillis();
        intake.setPower(intakePower);

        while (opModeIsActive() && (System.currentTimeMillis() - startTime < durationMs)) {
            drive.drive(x, y, rx);
            idle();
        }

        intake.stop();
        drive.stop();
    }

    /**
     * Stops all hardware subsystems.
     */
    private void stopAll() {
        drive.stop();
        intake.stop();
        shooter.stop();
    }
}
