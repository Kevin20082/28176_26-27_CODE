package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.hardware.CRServo;

/*
 *   Controls
 *   Left bumper (tap) = toggle intake on/off
 *   Right bumper (hold) = run intake in reverse
 *   Right trigger (hold) = spin the flywheel and counter wheel
 *   D-pad up/down (tap) = flywheel power up/down by 0.05
 *   D-pad right/left (tap) = counter wheel power up/down by 0.05
 */

@TeleOp(name = "Driving_Code", group = "Examples")
public class Driving_Code extends LinearOpMode {
    private boolean intakeOn = false;
    private boolean prevLeftBumper = false;
    private boolean prevDpadUp = false;
    private boolean prevDpadDown = false;
    private boolean prevDpadRight = false;
    private boolean prevDpadLeft = false;
    
    private double flywheelPower = 1.0;
    private double counterPower = 1.0;

    private double Strength_Inc = .05;

    private DcMotorEx frontLeft, frontRight, backLeft, backRight;
    private DcMotor intake;
    private DcMotorEx flywheel, flywheelCounter;
    private CRServo TServo;
    private IMU imu;

    private static final double TPR = 28.0 * 3 / 2;

    private double FlyWheel_RPM = 0.0;
    private double T_RPM_Lim = 2000;
    
    @Override
    public void runOpMode() throws InterruptedException {

        Initialize_Hardware();

        telemetry.addData("Status", "Ready");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            Drive();
            Update_Intake();
            Update_FW_Strengths();
            Run_FlyWheels();
            Run_Transfer();
            Update_Teletuby();
        }
    }
    private void Initialize_Hardware() {
        frontLeft = hardwareMap.get(DcMotorEx.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotorEx.class, "frontRight");
        backLeft = hardwareMap.get(DcMotorEx.class, "backLeft");
        backRight = hardwareMap.get(DcMotorEx.class, "backRight");

        TServo = hardwareMap.get(CRServo.class, "TServo");

        intake = hardwareMap.get(DcMotor.class, "intake");

        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        flywheelCounter = hardwareMap.get(DcMotorEx.class, "flywheel_C");

        frontLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        backRight.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backLeft.setDirection(DcMotorSimple.Direction.FORWARD);

        intake.setDirection(DcMotor.Direction.REVERSE);

        flywheel.setDirection(DcMotorSimple.Direction.REVERSE);
        flywheelCounter.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    private void Initialize_IMU() {
        RevHubOrientationOnRobot.LogoFacingDirection logoFacingDirection = RevHubOrientationOnRobot.LogoFacingDirection.DOWN;
        RevHubOrientationOnRobot.UsbFacingDirection usbFacingDirection = RevHubOrientationOnRobot.UsbFacingDirection.LEFT;
        RevHubOrientationOnRobot orientationOnRobot = new RevHubOrientationOnRobot(logoFacingDirection, usbFacingDirection);
        imu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters parameters = new IMU.Parameters(orientationOnRobot);
        imu.initialize(parameters);
    }

    private void Drive() {
        double drive = -gamepad1.left_stick_y;
        double strafe = gamepad1.left_stick_x;
        double rotate = gamepad1.right_stick_x;

        double[] speeds = {
                (drive + strafe + rotate),
                (drive - strafe - rotate),
                (drive - strafe + rotate),
                (drive + strafe - rotate)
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

        frontLeft.setPower(speeds[0]);
        frontRight.setPower(speeds[1]);
        backLeft.setPower(speeds[2]);
        backRight.setPower(speeds[3]);
    }

    private void Update_Intake() {
        if (gamepad1.left_bumper && !prevLeftBumper) {
            intakeOn = !intakeOn;
        }
        prevLeftBumper = gamepad1.left_bumper;

        if (gamepad1.right_bumper) {
            intake.setPower(-1.0);
        } else if (intakeOn) {
            intake.setPower(1.0);
        } else {
            intake.setPower(0.0);
        }
    }
    
    private void Update_FW_Strengths() {
        if (gamepad1.dpad_up && !prevDpadUp) {
            flywheelPower = Range.clip(flywheelPower + Strength_Inc, 0.0, 1.0);
        }
        if (gamepad1.dpad_down && !prevDpadDown) {
            flywheelPower = Range.clip(flywheelPower - Strength_Inc, 0.0, 1.0);
        }
        if (gamepad1.dpad_right && !prevDpadRight) {
            counterPower = Range.clip(counterPower + Strength_Inc, 0.0, 1.0);
        }
        if (gamepad1.dpad_left && !prevDpadLeft) {
            counterPower = Range.clip(counterPower - Strength_Inc, 0.0, 1.0);
        }

        prevDpadUp = gamepad1.dpad_up;
        prevDpadDown = gamepad1.dpad_down;
        prevDpadRight = gamepad1.dpad_right;
        prevDpadLeft = gamepad1.dpad_left;
    }

    private void Run_FlyWheels() {
        if (gamepad1.right_trigger > 0.5) {
            flywheel.setPower(flywheelPower);
            flywheelCounter.setPower(counterPower);
        } else {
            flywheel.setPower(0.0);
            flywheelCounter.setPower(0.0);
        }
        FlyWheel_RPM = getCurrentRPM(flywheel);
    }

    private void Run_Transfer() {
        if ((FlyWheel_RPM >= T_RPM_Lim) && (intakeOn)) {
            TServo.setPower(-1);
        } else {TServo.setPower(0);
        }
    }

    private double getCurrentRPM(DcMotorEx motor) {
        try {
            return Math.abs(motor.getVelocity() * 60.0 / TPR);
        } catch (Exception ignored) {
            return 0;
        }
    }

    private void Update_Teletuby() {
        telemetry.addData("Intake", intakeOn ? "ON" : "OFF");
        telemetry.addData("Flywheel Power", "%.2f", flywheelPower);
        telemetry.addData("Counter Power", "%.2f", counterPower);
        telemetry.addData("Flywheel RPM", getCurrentRPM(flywheel));
        telemetry.addData("Counter RPM", getCurrentRPM(flywheelCounter));
        telemetry.update();
    }
}
