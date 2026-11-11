package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;


@TeleOp(name = "Driving_Code", group = "Examples")
public class Driving_Code extends LinearOpMode {
    private boolean Inake_On = false;
    private boolean prevDpadRight = false;

    private double Left_FW_Strength = .5;
    private double Right_FW_Strength = .5;
    private double Strength_Inc = .05;

    private double Left_FW_RPM = 0;
    private double Right_FW_RPM = 0;

    DcMotorEx frontLeft;
    DcMotorEx frontRight;
    DcMotorEx backLeft;
    DcMotorEx backRight;

    DcMotor intake;
    DcMotorEx flywheel_Left;
    DcMotorEx flywheel_Right;

    IMU imu;
    @Override
    public void runOpMode() throws InterruptedException {

        Initialize_Hardware();

        telemetry.addData("Status", "Ready");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            Initialize_IMU();

            double drive = -gamepad1.left_stick_y;
            double strafe = gamepad1.left_stick_x;
            double rotate = gamepad1.right_stick_x;

            double[] speeds = {
                    (drive + strafe + rotate),
                    (drive - strafe - rotate),
                    (drive - strafe + rotate),
                    (drive + strafe - rotate)
            };

            Drive(speeds);

            if (gamepad1.left_bumper && !prevDpadRight) {
                Inake_On = !Inake_On;
            }
            prevDpadRight = gamepad1.left_bumper;

            if (gamepad1.right_bumper) {
                intake.setDirection(DcMotor.Direction.FORWARD);
                intake.setPower(1);
            } else if (Inake_On) {
                intake.setDirection(DcMotor.Direction.REVERSE);
                intake.setPower(1);
            } else {
                intake.setPower(0);
            }
            Update_FW_Strengths();
            Run_FlyWheels();
            getCurrentRPM();

            telemetry.addData("Left FW Strength", Left_FW_Strength);
            telemetry.addData("Right FW Strength", Right_FW_Strength);
            telemetry.addData("Left FW RPM", Left_FW_RPM);
            telemetry.addData("Right FW RPM", Right_FW_RPM);
            telemetry.update();
        }
    }
    private void Initialize_Hardware() {
        frontLeft = hardwareMap.get(DcMotorEx.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotorEx.class, "frontRight");
        backLeft = hardwareMap.get(DcMotorEx.class, "backLeft");
        backRight = hardwareMap.get(DcMotorEx.class, "backRight");

        intake = hardwareMap.get(DcMotor.class, "intake");

        flywheel_Left = hardwareMap.get(DcMotorEx.class, "flywheel_Left");
        flywheel_Right = hardwareMap.get(DcMotorEx.class, "flywheel_Right");

        frontLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        backRight.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backLeft.setDirection(DcMotorSimple.Direction.FORWARD);

        intake.setDirection(DcMotor.Direction.REVERSE);

        flywheel_Left.setDirection(DcMotorSimple.Direction.REVERSE);
        flywheel_Right.setDirection(DcMotorSimple.Direction.FORWARD);
    }

    private void Initialize_IMU() {
        RevHubOrientationOnRobot.LogoFacingDirection logoFacingDirection = RevHubOrientationOnRobot.LogoFacingDirection.DOWN;
        RevHubOrientationOnRobot.UsbFacingDirection usbFacingDirection = RevHubOrientationOnRobot.UsbFacingDirection.LEFT;
        RevHubOrientationOnRobot orientationOnRobot = new RevHubOrientationOnRobot(logoFacingDirection, usbFacingDirection);
        imu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters parameters = new IMU.Parameters(orientationOnRobot);
        imu.initialize(parameters);
    }

    private void Drive(double[] speeds) {
        double max = Math.abs(speeds[0]);
        for( int i = 0; i < speeds.length; i++ ) {
            if ( max < Math.abs(speeds[i]) ) {
                max = Math.abs(speeds[i]);
            }
        }

        if ( max > 1.0 ) {
            for (int i = 0; i < speeds.length; i++ ) {
                speeds[i] /= max;
            }
        }

        frontLeft.setPower(speeds[0]);
        frontRight.setPower(speeds[1]);
        backLeft.setPower(speeds[2]);
        backRight.setPower(speeds[3]);
    }

    private void Update_FW_Strengths() {
        boolean Increase_Clicked = false;
        boolean Decrease_Clicked = false;

        if (gamepad2.left_bumper) {
            if (gamepad2.dpad_up && !Increase_Clicked) {
                Left_FW_Strength += Strength_Inc;
            } else if (gamepad2.dpad_down && !Decrease_Clicked) {
                Left_FW_Strength -= Strength_Inc;
            }
        } else if (gamepad2.right_bumper) {
            if (gamepad2.dpad_up && !Increase_Clicked) {
                Right_FW_Strength += Strength_Inc;
            } else if (gamepad2.dpad_down && !Decrease_Clicked) {
                Right_FW_Strength -= Strength_Inc;
            }
        }
        Increase_Clicked = gamepad2.dpad_up;
        Decrease_Clicked = gamepad2.dpad_down;
    }

    private void Run_FlyWheels() {
        if (gamepad1.right_trigger > .5) {
            flywheel_Left.setPower(Left_FW_Strength);
            flywheel_Right.setPower(Right_FW_Strength);
        } else {
            flywheel_Left.setPower(0);
            flywheel_Right.setPower(0);
        }
    }

    private void getCurrentRPM() {
        try {
            Left_FW_RPM = Math.abs((flywheel_Left.getVelocity() * 60.0) / (28.0*3.0) );
            Right_FW_RPM = Math.abs((flywheel_Right.getVelocity() * 60.0) / (28.0*3.0) );
        } catch (Exception ignored) {
            Left_FW_RPM = 0.0;
            Right_FW_RPM = 0.0;
        }
    }
}