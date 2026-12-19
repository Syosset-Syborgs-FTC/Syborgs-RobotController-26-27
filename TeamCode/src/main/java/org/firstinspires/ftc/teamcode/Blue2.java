package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous(name = "Blue 2", group = "Autonomous")
@Config
public class Blue2 extends LinearOpMode {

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

        telemetry.addData("Status", "Initialized (Blue 2)");
        telemetry.update();
        double shot_speed = 41.5;

        waitForStart();
        ElapsedTime t = new ElapsedTime();

        // Step 1: Wait phase (11s: 10s delay + original 1s wait)
        telemetry.addData("Auto Phase", "Waiting");
        telemetry.update();
        t.reset();
        while (opModeIsActive() && t.seconds() < 11) {
            idle();
        } //<- delay

        // Step 2: Flywheel ramp-up phase (4s, Feeder OFF)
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

        // Step 3: Shooting phase with anti-jam feeder (15s total)
        // Pattern: 2.0s forward (+1.0), 0.5s reverse (-1.0) to clear jams
        // In the last 10 seconds (from t = 5.0s to 15.0s), shake in place to dislodge stuck elements
        telemetry.addData("Auto Phase", "Shooting with Anti-Jam Feeder & Shaking");
        telemetry.update();
        t.reset();
        while (opModeIsActive() && t.seconds() < 15.0) {
            double currentSec = t.seconds();

            // Feeder cycle: 2.0s forward, 0.5s reverse
            double cycleTime = currentSec % 2.5;
            if (cycleTime < 2.0) {
                shooter.setFeederPower(1.0);  // Feed forward for 2.0s
            } else {
                shooter.setFeederPower(-1.0); // Reverse for 0.5s to unjam
            }
            shooter.update(P, I, D, F, shot_speed);

            // Shaking in place during the last 10 seconds (5.0s to 15.0s)
            if (currentSec >= 5.0) {
                shakeDrive(0.15, 0.2, currentSec);
            } else {
                drive.stop();
            }

            idle();
        }
        shooter.stop();
        drive.stop();

        // Step 4: Move FORWARD ~2 feet (negative Y is forward on this robot)
        telemetry.addData("Auto Phase", "Moving Forward ~2ft");
        telemetry.update();
        driveForTime(0.0, 0.4, 0.0, 1200);

        // Step 5: Move straight LEFT for ~4 seconds into the park (negative X is left)
        telemetry.addData("Auto Phase", "Parking (Strafe Left)");
        telemetry.update();
        driveForTime(-0.4, 0.0, 0.0, 4000);


        stopAll();
        telemetry.addData("Status", "Complete (Blue 2)");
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
     * Drives with a small back-and-forth oscillation to shake the robot in place without net movement.
     */
    private void shakeDrive(double power, double periodSec, double currentSec) {
        double cycle = currentSec % periodSec;
        double yDrive = (cycle < (periodSec / 3.0)) ? power : -power;
        drive.drive(0.0, yDrive, 0.0);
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
