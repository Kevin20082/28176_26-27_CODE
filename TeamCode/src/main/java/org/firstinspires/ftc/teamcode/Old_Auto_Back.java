package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

@Autonomous(name = "Old_Auto_Back")
public class Old_Auto_Back extends LinearOpMode {
    private DcMotorEx FrontLeftWheels;
    private DcMotorEx FrontRightWheels;
    private DcMotorEx BackLeftWheels;
    private DcMotorEx BackRightWheels;
    private DcMotorEx Shooter;
    private DcMotor Intake;
    private Servo Blocker;
    private Servo Hood;

    private double forward = 0;
    private double turn = 0;
    private double strafe = 0;
    private int TargetShootingRPM = 3000;
    private int TPR_Shooter = 28;
    private double Current_Shooter_RPM = 0;
    private double kP_Shooter = 0.001;
    private double kI_Shooter = 0.0005;
    private double kD_Shooter = 0.0;
    private double kV_Shooter = 1.25 / 5500.0;
    private double integral_Shooter = 0;
    private double lastError_Shooter = 0;
    private double Servo_Closed_Angle = .3;
    private double Servo_Opened_Angle = .8;
    @Override
    public void runOpMode() {

        FrontLeftWheels = hardwareMap.get(DcMotorEx.class, "frontLeft");
        FrontRightWheels = hardwareMap.get(DcMotorEx.class, "frontRight");
        BackLeftWheels = hardwareMap.get(DcMotorEx.class, "backLeft");
        BackRightWheels = hardwareMap.get(DcMotorEx.class, "backRight");
        Shooter = hardwareMap.get(DcMotorEx.class, "flywheel");
        Intake = hardwareMap.get(DcMotorEx.class, "intake");

        FrontLeftWheels.setDirection(DcMotorSimple.Direction.REVERSE);
        BackRightWheels.setDirection(DcMotorSimple.Direction.REVERSE);
        FrontRightWheels.setDirection(DcMotorSimple.Direction.FORWARD);
        BackLeftWheels.setDirection(DcMotorSimple.Direction.FORWARD);

        Shooter.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        Shooter.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);

        Shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        waitForStart();

        forward = -0.6;
        turn = 0;
        strafe = 0;
        Drive();
        sleep(500);
        StopDriving();

        forward = 0;
        turn = 0.35;
        strafe = 0;
        Drive();
        sleep(400);
        StopDriving();

        Shooter.setPower(1.5);
        forward = 0;
        turn = 0;
        strafe = 0;
        Drive();
        sleep(400);
        StopDriving();

        sleep(3000);

        Intake.setPower(.7);
        // Shooter_Control();
        sleep(500);

        Intake.setPower(-.3);
        sleep(500);
        Intake.setPower(1);
        sleep(1000);
        Shooter.setPower(0);
        Intake.setPower(0);

        forward = 0;
        turn = 0;
        strafe = 0.5;
        Drive();
        sleep(1500);
        StopDriving();
    }
    public void Drive() {
        double[] speeds = {
                (forward + strafe + turn), // Front Left
                (forward - strafe - turn), // Front Right
                (forward - strafe + turn), // Back Left
                (forward + strafe - turn)  // Back Right
        };
        FrontLeftWheels.setPower(speeds[0]);
        FrontRightWheels.setPower(speeds[1]);
        BackLeftWheels.setPower(speeds[2]);
        BackRightWheels.setPower(speeds[3]);
    }
    public void StopDriving() {
        FrontLeftWheels.setPower(0);
        FrontRightWheels.setPower(0);
        BackLeftWheels.setPower(0);
        BackRightWheels.setPower(0);
    }

    public double Shooter_PID()
    {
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

