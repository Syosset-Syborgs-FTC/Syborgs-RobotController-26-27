package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

@Autonomous(name = "Forward", group = "Autonomous")
@Config
public class Forward extends LinearOpMode {

    private DriveSubsystem drive;

    @Override
    public void runOpMode() {
        // Telemetry setup with FTC Dashboard support
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        // Initialize drive subsystem only
        drive = new DriveSubsystem(hardwareMap);

        telemetry.addData("Status", "Initialized (Forward)");
        telemetry.update();

        waitForStart();

        telemetry.addData("Auto Phase", "Moving Forward");
        telemetry.update();

        driveForTime(0.0, 0.6, 0.0, 600);

        drive.stop();
        telemetry.addData("Status", "Complete (Forward)");
        telemetry.update();
    }
    //y = intake front
    //-y = intake back
    //x = right intake
    //-x = right intake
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
}
