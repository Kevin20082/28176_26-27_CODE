package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

@TeleOp(name = "Driver_Code", group = "Examples")
public class Driver_Code extends LinearOpMode {

    private double frontLeft_RPM = 0;
    private double frontRight_RPM = 0;
    private double backLeft_RPM = 0;
    private double backRight_RPM = 0;


    @Override
    public void runOpMode() throws InterruptedException {

        DcMotorEx frontLeft  = hardwareMap.get(DcMotorEx.class, "Front Left Motor");
        DcMotorEx frontRight = hardwareMap.get(DcMotorEx.class, "Front Right Motor");
        DcMotorEx backLeft   = hardwareMap.get(DcMotorEx.class, "Back Left Motor");
        DcMotorEx backRight  = hardwareMap.get(DcMotorEx.class, "Back Right Motor");

        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.FORWARD); // flip from REVERSE
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backRight.setDirection(DcMotorSimple.Direction.FORWARD);

        IMU imu = hardwareMap.get(IMU.class, "imu");
        RevHubOrientationOnRobot orientation = new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.RIGHT);
        imu.initialize(new IMU.Parameters(orientation));
        
        GoBildaPinpointDriver pinpoint =
                hardwareMap.get(GoBildaPinpointDriver.class, "DeadWheel Computer");

        pinpoint.setOffsets(50.0, 170.0, DistanceUnit.MM);

        pinpoint.setEncoderResolution(
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);

        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD);

        pinpoint.resetPosAndIMU();

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            double drive =  -gamepad1.left_stick_y;
            double strafe =  gamepad1.left_stick_x;
            double rotate  =  gamepad1.right_stick_x;

            double[] speeds = {
                    (drive + strafe + rotate), // Front Left
                    (drive - strafe - rotate), // Front Right
                    (drive - strafe + rotate), // Back Left
                    (drive + strafe - rotate)  // Back Right
            };

            double max = Math.abs(speeds[0]);
            for (double s : speeds) max = Math.max(max, Math.abs(s));
            if (max > 1.0) {
                for (int i = 0; i < speeds.length; i++) speeds[i] /= max;
            }

            frontLeft.setPower(speeds[0]);
            frontRight.setPower(speeds[1]);
            backLeft.setPower(speeds[2]);
            backRight.setPower(speeds[3]);

            frontLeft_RPM = (frontLeft.getVelocity() * 60.0) / 28;
            frontRight_RPM = (frontRight.getVelocity() * 60.0) / 28;
            backLeft_RPM = (backLeft.getVelocity() * 60.0) / 28;
            backRight_RPM = (backRight.getVelocity() * 60.0) / 28;

            pinpoint.update();
            Pose2D pos = pinpoint.getPosition();

            telemetry.addData("frontLeft_RPM", frontLeft_RPM);
            telemetry.addData("frontRight_RPM", frontRight_RPM);
            telemetry.addData("backLeft_RPM", backLeft_RPM);
            telemetry.addData("backRight_RPM", backRight_RPM);

            telemetry.addData("X encoder (ticks)", pinpoint.getEncoderX());
            telemetry.addData("Y encoder (ticks)", pinpoint.getEncoderY());

            telemetry.addData("Pos X (mm)", "%.1f", pos.getX(DistanceUnit.MM));
            telemetry.addData("Pos Y (mm)", "%.1f", pos.getY(DistanceUnit.MM));
            telemetry.addData("Pinpoint heading (deg)", "%.1f", pos.getHeading(AngleUnit.DEGREES));

            telemetry.addData("Pinpoint status", pinpoint.getDeviceStatus());
            telemetry.addData("Pinpoint freq (Hz)", "%.0f", pinpoint.getFrequency());

            telemetry.addData("Hub IMU yaw (deg)", "%.1f",
                    imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES));

            telemetry.update();
        }
    }
}
