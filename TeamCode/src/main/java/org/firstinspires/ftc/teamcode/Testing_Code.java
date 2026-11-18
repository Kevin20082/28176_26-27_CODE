package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;


@TeleOp(name = "Testing_Code", group = "Examples")
public class Testing_Code extends LinearOpMode {
    private boolean Inake_On = false;
    DcMotorEx flywheel;
    DcMotorEx flywheel_Counter;

    private double flywheel_RPM = 0;
    private double flywheel_Counter_RPM = 0;

    IMU imu;
    @Override
    public void runOpMode() throws InterruptedException {

        Initialize_Hardware();

        telemetry.addData("Status", "Ready");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.left_bumper) {
                flywheel.setPower(1);
                flywheel_Counter.setPower(1);
            } else {
                flywheel.setPower(0);
                flywheel_Counter.setPower(0);
            }
            getCurrentRPM();

            telemetry.addData("Left FW RPM", flywheel_RPM);
            telemetry.addData("Right FW RPM", flywheel_Counter_RPM);
            telemetry.update();
        }
    }
    private void Initialize_Hardware() {
        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        flywheel_Counter = hardwareMap.get(DcMotorEx.class, "flywheel_C");

        flywheel.setDirection(DcMotorSimple.Direction.REVERSE);
        flywheel_Counter.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    private void getCurrentRPM() {
        try {
            flywheel_RPM = Math.abs((flywheel.getVelocity() * 60.0) / (28.0*3.0) );
            flywheel_Counter_RPM = Math.abs((flywheel_Counter.getVelocity() * 60.0) / (28.0*3.0) );
        } catch (Exception ignored) {
            flywheel_RPM = 0.0;
            flywheel_Counter_RPM = 0.0;
        }
    }
}