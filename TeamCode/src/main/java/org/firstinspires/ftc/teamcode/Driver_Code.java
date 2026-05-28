package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;


@TeleOp(name = "Driver_Code", group = "Examples")
public class Driver_Code extends LinearOpMode {

    // Shooting Yap
    private int TargetShootingRPM = 2400;
    private int TargetShootingMin = 2000;
    private int TargetShootingMax = 4500;
    private double Shooter_Diameter = 0.1016; // 4in in meters
    private double Current_Shooter_RPM = 0;
    private int TPR_Shooter = 28 * 1;

    private double kP_Shooter = 0.002;
    private double kI_Shooter = 0.000001;
    private double kD_Shooter = 0.0;
    private double kV_Shooter = 1.25 / 5500.0;
    private double integral_Shooter = 0;
    private double lastError_Shooter = 0;
    private boolean Use_Shooter_PID = true;

    private boolean PAD_UP_PRESS = false;
    private boolean PAD_DOWN_PRESS = false;

    private boolean flywheelOn = false;

    @Override
    public void runOpMode() throws InterruptedException {

        //define all motors
        DcMotorEx frontLeft = hardwareMap.get(DcMotorEx.class, "frontLeft");
        DcMotorEx frontRight = hardwareMap.get(DcMotorEx.class, "frontRight");
        DcMotorEx backLeft = hardwareMap.get(DcMotorEx.class, "backLeft");
        DcMotorEx backRight = hardwareMap.get(DcMotorEx.class, "backRight");

        DcMotorEx flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        DcMotorEx intake = hardwareMap.get(DcMotorEx.class, "intake");
        Servo stopper = hardwareMap.get(Servo.class, "CameraS");

        flywheel.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        flywheel.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);

        flywheel.setDirection(DcMotorSimple.Direction.REVERSE);
        intake.setDirection(DcMotorSimple.Direction.REVERSE);

        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backRight.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backLeft.setDirection(DcMotorSimple.Direction.FORWARD);

        telemetry.addData("Status", "Initialize");
        telemetry.update();

        waitForStart();


        while(opModeIsActive()) {

            //IMU
            RevHubOrientationOnRobot.LogoFacingDirection logoFacingDirection = RevHubOrientationOnRobot.LogoFacingDirection.DOWN;
            RevHubOrientationOnRobot.UsbFacingDirection usbFacingDirection = RevHubOrientationOnRobot.UsbFacingDirection.LEFT;

            RevHubOrientationOnRobot orientationOnRobot = new RevHubOrientationOnRobot(logoFacingDirection, usbFacingDirection);

            IMU imu = hardwareMap.get(IMU.class, "imu");
            IMU.Parameters parameters = new IMU.Parameters(orientationOnRobot);

            imu.initialize(parameters);

            //drive math
            //Drive train control
            double drive = gamepad1.left_stick_y;
            double strafe = -gamepad1.left_stick_x;
            double rotate = -gamepad1.right_stick_x * .67;


            //gyro code here



            //Mecanum drive calculations
            double [] speeds = {
                    (drive - strafe + rotate), // Front Left
                    (drive - strafe - rotate), // Front Right
                    (drive + strafe + rotate), // Back Left
                    (drive + strafe - rotate)  // Back Right
            };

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

            //set motor powers
            frontLeft.setPower(speeds[0]); // Front Left
            frontRight.setPower(speeds[1]); // Front Right
            backLeft.setPower(speeds[2]); // Back Left
            backRight.setPower(speeds[3]); // Back Right

            //servo logic
            boolean lastYState = false;
            boolean isAtPositionA = true;

            if (gamepad1.y && !lastYState) {
                isAtPositionA = !isAtPositionA;

                if (isAtPositionA) {
                    stopper.setPosition(0.0);
                } else {
                    stopper.setPosition(1.0);
                }
            }

            lastYState = gamepad1.y;

            if (gamepad1.dpad_up && !PAD_UP_PRESS && TargetShootingRPM < TargetShootingMax) {TargetShootingRPM += 100;}
            if (gamepad1.dpad_down && !PAD_DOWN_PRESS && TargetShootingRPM > TargetShootingMin) {TargetShootingRPM -= 100;}

            PAD_DOWN_PRESS = gamepad1.dpad_down;
            PAD_UP_PRESS = gamepad1.dpad_up;

            if (gamepad1.right_bumper) {
                if (Current_Shooter_RPM <= 250) {
                    intake.setPower(-1);
                } else {
                    intake.setPower(-0.55);
                }
            } else if (gamepad1.right_trigger > 0.1) {
                intake.setPower(gamepad1.right_trigger);
            } else {
                intake.setPower(0.0);
            }

            //shooting logic
            double targetFlywheelPower = 0.8;
            flywheelOn = false;
            boolean lastBumperState = false;

            boolean currentBumperState = gamepad1.left_bumper;
            double currentTriggerState = gamepad1.left_trigger;

            if (currentBumperState && !lastBumperState) {
                flywheelOn = currentBumperState;
            }
            lastBumperState = currentBumperState;

            if (!flywheelOn && (currentTriggerState >= .5))
            {flywheelOn = true; TargetShootingRPM = 3100;} else
            {if (flywheelOn) {TargetShootingRPM = 2400;} else {flywheelOn = false;}}
            Current_Shooter_RPM = (flywheel.getVelocity() * 60.0) / TPR_Shooter;
            double Power = Shooter_PID();

            if (flywheelOn) {
                flywheel.setPower(Power);
            } else {
                flywheel.setPower(0.0);
            }


            telemetry.addData("Power ", Power);
            telemetry.addData("flywheel RPM ", Current_Shooter_RPM);
            telemetry.addData("Target flywheel RPM ", TargetShootingRPM);
            telemetry.addData("flywheelOn ", flywheelOn);

            //telemetry.addData("Yaw", imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES));
            telemetry.addData("Y Pressed", gamepad1.y);
            telemetry.update();
        }

    }

    public double Shooter_PID()
    {
        if (Use_Shooter_PID == false)  return 1;
        double error = TargetShootingRPM - Current_Shooter_RPM;
        integral_Shooter += error;
        integral_Shooter = Math.max(-TargetShootingRPM, Math.min(TargetShootingRPM, integral_Shooter));
        double derivative = error - lastError_Shooter;
        lastError_Shooter = error;

        double P = kP_Shooter * error;
        double I = kI_Shooter * integral_Shooter;
        double D = kD_Shooter * derivative;

        double FF = kV_Shooter * TargetShootingRPM;

        double Power = P + I + D + FF;
        Power = Math.max(0, Math.min(1, Power));

        return Power;
    }
}
