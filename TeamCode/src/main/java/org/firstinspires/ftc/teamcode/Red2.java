package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous(name = "Red 2", group = "Autonomous")
@Config
public class Red2 extends LinearOpMode {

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

        telemetry.addData("Status", "Initialized (Red 2)");
        telemetry.update();

        double shot_speed = 40;
        waitForStart();
        ElapsedTime t = new ElapsedTime();
        t.reset();

        // Step 1: Flywheel ramp-up phase (4s, Feeder OFF)
        telemetry.addData("Auto Phase", "Ramping Up Flywheel");
        telemetry.update();
        shooter.setEnabled(true);
        shooter.setTargetVelocity(shot_speed);
        shooter.setFeederPower(0.0);
        t.reset();
        while (opModeIsActive() && t.seconds() < 4) {
            shooter.update(P, I, D, F, shot_speed);
            idle();
        }

        // Step 2: Shooting phase with anti-jam feeder (15s total)
        // Pattern: 2.0s forward (+1.0), 0.5s reverse (-1.0) to clear jams
        telemetry.addData("Auto Phase", "Shooting with Anti-Jam Feeder");
        telemetry.update();
        t.reset();
        while (opModeIsActive() && t.seconds() < 15) {
            double cycleTime = t.seconds() % 2.5;
            if (cycleTime < 2.0) {
                shooter.setFeederPower(1.0);  // Feed forward for 2.0s
            } else {
                shooter.setFeederPower(-1.0); // Reverse for 0.5s to unjam
            }
            shooter.update(P, I, D, F, shot_speed);
            idle();
        }
        shooter.stop();

        telemetry.addData("Auto Phase", "Parking");
        telemetry.update();
        driveForTime(-0.2, 0.0, 0.0, 500);
        driveForTime(-0.2, -0.14, 0.0, 2800);

        stopAll();
        telemetry.addData("Status", "Complete (Red 2)");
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
