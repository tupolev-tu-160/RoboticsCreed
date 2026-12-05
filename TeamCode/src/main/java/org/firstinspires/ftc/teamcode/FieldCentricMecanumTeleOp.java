package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@TeleOp
public class FieldCentricMecanumTeleOp extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        // Declare our motors
        DcMotor frontLeftMotor = hardwareMap.dcMotor.get("frontLeft");
        DcMotor backLeftMotor = hardwareMap.dcMotor.get("backLeft");
        DcMotor frontRightMotor = hardwareMap.dcMotor.get("frontRight");
        DcMotor backRightMotor = hardwareMap.dcMotor.get("backRight");
        DcMotor intakeMotor = hardwareMap.dcMotor.get("intakeMotor"); // declares intake motor
        DcMotor outtakeMotor = hardwareMap.dcMotor.get("outtakeMotor");
        // Reverse the right side motors
        frontRightMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        backRightMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        // Set motors to brake when power is zero
        frontLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE); // brake intake motor when power is 0
        outtakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        // Retrieve the IMU
        IMU imu = hardwareMap.get(IMU.class, "imu");

        IMU.Parameters parameters = new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.UP,
                        RevHubOrientationOnRobot.UsbFacingDirection.BACKWARD
                )
        );

        imu.initialize(parameters);
        waitForStart();

        if (isStopRequested()) return;

        // Intake states: 0 = off, 1 = on, 2 = reverse
        int intakeState = 0;
        boolean previousLB = false;

        // Outtake states: false = off, true = on
        boolean outtakeState = false;
        boolean previousRB = false;

        while (opModeIsActive()) {

            // Detect when A is pressed (not held)
            boolean currentLB = gamepad1.left_bumper;

            // Outtake toggle using Right Bumper
            boolean currentRB = gamepad1.right_bumper;

            if (currentRB && !previousRB) {
                outtakeState = !outtakeState;
            }

            previousRB = currentRB;

            // Set outtake motor power
            if (outtakeState) {
                outtakeMotor.setPower(1.0);
            } else {
                outtakeMotor.setPower(0);
            }

            if (currentLB && !previousLB) {
                intakeState = (intakeState + 1) % 3;
            }

            previousLB = currentLB;

            // Set intake power depending on state
            if (intakeState == 0) {
                intakeMotor.setPower(0);       // Off
            } else if (intakeState == 1) {
                intakeMotor.setPower(1.0);     // On
            } else if (intakeState == 2) {
                intakeMotor.setPower(-1.0);    // Reverse
            }

            // Automatic braking when B is pressed
            if (gamepad1.b) {
                frontLeftMotor.setPower(0);
                backLeftMotor.setPower(0);
                frontRightMotor.setPower(0);
                backRightMotor.setPower(0);
                intakeMotor.setPower(gamepad1.a ? 1.0 : 0);

                continue;
            }

            double y = gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x;
            double rx = gamepad1.right_stick_x;

            // Precision mode
            double multiplier = gamepad1.left_trigger > 0.1 ? 0.3 : 1.0;

            // Reset yaw when Options is pressed
            if (gamepad1.options) {
                imu.resetYaw(); //sets current angle to 0
            }

            double botHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

            // Rotate movement direction counter to robot rotation
            double rotX = x * Math.cos(-botHeading) - y * Math.sin(-botHeading);
            double rotY = x * Math.sin(-botHeading) + y * Math.cos(-botHeading);

            rotX = rotX * 1.1;

            // Calculate motor powers
            double denominator = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1);

            double frontLeftPower = (rotY + rotX + rx) / denominator;
            double backLeftPower = (rotY - rotX + rx) / denominator;
            double frontRightPower = (rotY - rotX - rx) / denominator;
            double backRightPower = (rotY + rotX - rx) / denominator;

            frontLeftMotor.setPower(frontLeftPower*multiplier);
            backLeftMotor.setPower(backLeftPower*multiplier);
            frontRightMotor.setPower(frontRightPower*multiplier);
            backRightMotor.setPower(backRightPower*multiplier);
        }
    }
}
