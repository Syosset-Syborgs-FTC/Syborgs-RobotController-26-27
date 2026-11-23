package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;

@TeleOp
public class SyborgsTeleOp extends OpMode {
    // Motor field declarations using official FTC SDK interfaces
    private DcMotor leftFront = null;
    private DcMotor rightFront = null;
    private DcMotor leftBack = null;
    private DcMotor rightBack = null;

    /**
     * Initializes the motors from the hardware map.
     *
     */
    public void init() {
        // Retrieve motors configured in the Robot Controller app / Driver Station configuration
        leftFront  = hardwareMap.get(DcMotor.class, "FL");
        rightFront = hardwareMap.get(DcMotor.class, "FR");
        leftBack   = hardwareMap.get(DcMotor.class, "BL");
        rightBack  = hardwareMap.get(DcMotor.class, "BR");

        // Reverse left motors so positive power moves the robot forward.
        // Adjust these if your specific drive train is geared differently.
        leftFront.setDirection(DcMotor.Direction.REVERSE);
        leftBack.setDirection(DcMotor.Direction.REVERSE);
        rightFront.setDirection(DcMotor.Direction.FORWARD);
        rightBack.setDirection(DcMotor.Direction.FORWARD);

        // Set zero power behavior to BRAKE for better driver control
        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Reset motor encoders and run without encoders for teleop (or using RUN_USING_ENCODER for velocity control)
        stopAndResetEncoders();
        setRunMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    /**
     * Drives the robot using explicit vector values.
     *
     * @param x   Strafe power (negative = left, positive = right)
     * @param y   Forward power (negative = backward, positive = forward)
     * @param rx  Turn power (negative = counter-clockwise, positive = clockwise)
     */
    public void drive(double x, double y, double rx) {
        // Counteract imperfect strafing dynamics by scaling x
        double strafeX = x * 1.1;

        // Kinematic equation for Mecanum wheel power calculation
        double denominator = Math.max(Math.abs(y) + Math.abs(strafeX) + Math.abs(rx), 1.0);
        double frontLeftPower  = (y + strafeX + rx) / denominator;
        double backLeftPower   = (y - strafeX + rx) / denominator;
        double frontRightPower = (y - strafeX - rx) / denominator;
        double backRightPower  = (y + strafeX - rx) / denominator;

        // Output normalized powers to hardware
        leftFront.setPower(frontLeftPower);
        leftBack.setPower(backLeftPower);
        rightFront.setPower(frontRightPower);
        rightBack.setPower(backRightPower);
    }
    public void loop() {
        drive(gamepad1);
    }
    /**
     * Convenience method to drive directly from an FTC Gamepad instance.
     * Handles FTC SDK joystick inverted Y axis automatically.
     *
     * @param gamepad The active gamepad instance (e.g., gamepad1)
     */
    public void drive(Gamepad gamepad) {
        // FTC SDK gamepads invert the Y-axis (pushing forward returns negative value)
        double y  = -gamepad.left_stick_y;
        double x  =  gamepad.left_stick_x;
        double rx =  gamepad.right_stick_x;

        drive(x, y, rx);
    }

    /**
     * Sets all motor powers to 0.
     */
    public void stop() {
        drive(0, 0, 0);
    }

    /**
     * Sets the run mode for all drive motors.
     */
    public void setRunMode(DcMotor.RunMode mode) {
        leftFront.setMode(mode);
        rightFront.setMode(mode);
        leftBack.setMode(mode);
        rightBack.setMode(mode);
    }

    /**
     * Resets encoder positions for all drive motors.
     */
    public void stopAndResetEncoders() {
        setRunMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
    }

}

