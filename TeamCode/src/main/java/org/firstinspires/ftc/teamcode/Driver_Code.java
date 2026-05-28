package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;


@TeleOp(name = "Driver_Code", group = "Examples")
public class Driver_Code extends LinearOpMode {

    @Override
    public void runOpMode() throws InterruptedException {

        //define all motors
        DcMotorEx frontLeft = hardwareMap.get(DcMotorEx.class, "Front Left Motor");
        DcMotorEx frontRight = hardwareMap.get(DcMotorEx.class, "Front Right Motor");
        DcMotorEx backLeft = hardwareMap.get(DcMotorEx.class, "Back Left Motor");
        DcMotorEx backRight = hardwareMap.get(DcMotorEx.class, "Back Right Motor");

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

            double rotate = gamepad1.left_stick_y;
            double strafe = -gamepad1.left_stick_x;
            double drive = -gamepad1.right_stick_x;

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

            frontLeft.setPower(speeds[0]); // Front Left
            frontRight.setPower(speeds[1]); // Front Right
            backLeft.setPower(speeds[2]); // Back Left
            backRight.setPower(speeds[3]); // Back Right

            telemetry.addData("Yaw", imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES));
            telemetry.update();
        }

    }
}
