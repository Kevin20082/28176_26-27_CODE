package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.IMU;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.VisionPortal;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import java.util.List;

@Autonomous(name="Red_Goal_Auto")
public class Red_Goal_Auto extends LinearOpMode {

    public static final double Shooting_Distance = 50.0;
    public static final double Shooting_X = 15;
    public static final double Shooting_YAW = 0;

    public int Row_Base_X = 0;
    public int Row_Increments = 24;
    public int Row_Orientation = 45;
    public double Row_Intake_Distance = 12;

    public boolean Use_Camera = true;
    public double ServoMax = 1.0;
    public double ServoMin = 0.0;
    public double ServoCenter = 0.5;
    public double MAX_SERVO_RANGE = 180.0;
    
    public double Servo_P_GAIN = 0.15;
    public double Servo_I_GAIN = 0.0;
    public double Servo_D_GAIN = 0.01;
    private double lastError_Servo = 0;
    private double integral_Servo = 0;
    private double lastServoPos = 0.5;

    public static final int DESIRED_TAG_ID = 24;
    public double Tag_X = 0, Tag_Y = 0, Tag_Z = 0;
    public double Tag_Pitch_Angle = 0, Tag_Roll_Angle = 0, Tag_Yaw_Angle = 0;
    public double Tag_Range = 0, Tag_Bearing = 0;
    public boolean Tag_Targeting = false;

    public double IMU_Pitch_Angle = 0, IMU_Roll_Angle = 0, IMU_Yaw_Angle = 0;

    private double forward = 0;
    private double turn = 0;
    private double strafe = 0;

    private int TargetShootingRPM = 2400;
    private int TPR_Shooter = 28;
    private double Current_Shooter_RPM = 0;
    private double kP_Shooter = 0.002;
    private double kI_Shooter = 0.000001;
    private double kD_Shooter = 0;
    private double kV_Shooter = 1.25 / 5500.0;
    private double integral_Shooter = 0;
    private double lastError_Shooter = 0;

    private double kP_Turn = 0.00225;
    private double kI_Turn = 0.0;
    private double kD_Turn = 0.0;
    private double integral_Turn = 0;
    private double lastError_Turn = 0;

    private double kP_Strafe = 0.00225;
    private double kI_Strafe = 0.0;
    private double kD_Strafe = 0.0;
    private double integral_Strafe = 0;
    private double lastError_Strafe = 0;

    private double kP_Range = 0.00175;
    private double kI_Range = 0.0;
    private double kD_Range = 0.0;
    private double integral_Range = 0;
    private double lastError_Range = 0;

    private int Row_To_Intake = 1;
    private int Balls_Shot_This_Cycle = 0;
    private boolean Initiate_Driving_Corrections = false;
    private boolean Initiate_RangeC = false;

    private double Target_X_Position = 0;
    private double Target_IMU_YAW = 0;
    private double Y_Tolerance = 2;
    private double X_Tolerance = 2;
    private double Range_Tolerance = 5;
    private double Yaw_Tolerance = 2;
    private double Bearing_Tolerance = 1;

    ElapsedTime Timer = new ElapsedTime();
    public double Waited_Time = Timer.seconds();
    public double Wait_Time = 0;
    Position Camera_Position = new Position(DistanceUnit.INCH, 0, 0, 0, 0);
    YawPitchRollAngles Camera_Orientation = new YawPitchRollAngles(AngleUnit.DEGREES, 0, 0, 0, 0);

    enum AutoState {
        Start,
        Shoot_Preload,           // Shoot initial 3 balls
        Rotate_To_Row,           // Face the row and align X position
        Intake_Row,              // Move forward while intaking
        Return_To_Shoot_Pos,     // Come back to shooting position
        Align_Before_Shoot,      // Fine-tune alignment at shoot position
        Shoot_Intaked,           // Shoot the 3 intaked balls
        Set_Up_Next_Row,         // Increment row counter
        End_Auto
    }

    AutoState state = AutoState.Start;

    DcMotorEx FrontLeftWheels, FrontRightWheels, BackLeftWheels, BackRightWheels, Shooter;
    DcMotor Intake;
    Servo Camera_Servo;
    IMU imu;

    AprilTagProcessor aprilTag;
    VisionPortal visionPortal;

    @Override
    public void runOpMode() {
        initializeHardware();
        waitForStart();

        if (isStopRequested()) return;
        imu.resetYaw();
        Timer.reset();

        while (opModeIsActive()) {
            UpdateData();
            Camera_Targeting();
            Driving_Correction();
            Waited_Time = Timer.seconds();

            switch (state) {
                case Start:
                    /*forward = -0.8;
                    turn = 0;
                    strafe = 0;
                    Drive();*/
                    Wait_Time = 1.5;
                    if (Waited_Time >= Wait_Time) {
                        StopDriving();
                        Wait_Time = 0;
                        Timer.reset();
                        state = AutoState.Shoot_Preload;
                    }
                    break;

                case Shoot_Preload:
                    Wait_Time = 5;
                    
                    double Power = Shooter_Control();
                    Shooter.setPower(Power);

                    // Start intake when shooter is up to speed
                    if (Current_Shooter_RPM >= TargetShootingRPM) {
                        Intake.setPower(1);
                    } else {
                        Intake.setPower(0);
                    }

                    if (Waited_Time >= Wait_Time) {
                        Shooter.setPower(0);
                        Intake.setPower(0);
                        Wait_Time = 0;
                        Timer.reset();
                        Row_To_Intake = 1;
                        state = AutoState.Rotate_To_Row;
                    }
                    break;

                case Rotate_To_Row:
                    Wait_Time = 4;
                    forward = 0;
                    Target_X_Position = Row_Base_X + Row_To_Intake * Row_Increments;
                    Target_IMU_YAW = Row_Orientation;
                    Initiate_Driving_Corrections = true;

                    boolean Turn_Aligned = Check_Tolerance(IMU_Yaw_Angle, Row_Orientation, Yaw_Tolerance);
                    boolean Tag_X_Aligned = Check_Tolerance(Tag_X, Target_X_Position, X_Tolerance);
                    
                    if ((Turn_Aligned && Tag_X_Aligned) || (Waited_Time >= Wait_Time)) {
                        StopDriving();
                        Wait_Time = 0;
                        Timer.reset();
                        Initiate_Driving_Corrections = false;
                        state = AutoState.Intake_Row;
                    }
                    break;

                case Intake_Row:
                    Wait_Time = 6;

                    if (Waited_Time >= Wait_Time) {
                        Intake.setPower(0);
                        StopDriving();
                        Wait_Time = 0;
                        Timer.reset();
                        state = AutoState.Return_To_Shoot_Pos;
                    } else {
                        forward = 0.4;
                        strafe = 0;
                        turn = 0;
                        Drive();
                        if (Current_Shooter_RPM >= 500) {
                            Intake.setPower(0);
                        } else {
                            Intake.setPower(1);
                        }
                    }
                    break;

                case Return_To_Shoot_Pos:
                    Wait_Time = 8;
                    forward = 0;
                    Target_X_Position = Shooting_X;
                    Target_IMU_YAW = Shooting_YAW;
                    Initiate_Driving_Corrections = true;
                    Initiate_RangeC = true;

                    boolean Turn_Aligned_Return = Check_Tolerance(IMU_Yaw_Angle, Shooting_YAW, Yaw_Tolerance);
                    boolean Tag_X_Aligned_Return = Check_Tolerance(Tag_X, Shooting_X, X_Tolerance);
                    boolean Tag_Range_Aligned_Return = Check_Tolerance(Tag_Range, Shooting_Distance, Range_Tolerance);
                    
                    if ((Turn_Aligned_Return && Tag_X_Aligned_Return && Tag_Range_Aligned_Return) || (Waited_Time >= Wait_Time)) {
                        StopDriving();
                        Wait_Time = 0;
                        Timer.reset();
                        Initiate_Driving_Corrections = false;
                        Initiate_RangeC = false;
                        state = AutoState.Align_Before_Shoot;
                    }
                    break;

                case Align_Before_Shoot:
                    Wait_Time = 8;
                    forward = 0;
                    Target_X_Position = Shooting_X;
                    Target_IMU_YAW = Shooting_YAW;
                    Initiate_Driving_Corrections = true;
                    Initiate_RangeC = false;

                    if (Waited_Time >= Wait_Time) {
                        StopDriving();
                        Wait_Time = 0;
                        Timer.reset();
                        Initiate_Driving_Corrections = false;
                        state = AutoState.Shoot_Intaked;
                    }
                    break;

                case Shoot_Intaked:
                    Wait_Time = 12;
                    
                    Target_X_Position = Shooting_X;
                    Target_IMU_YAW = Shooting_YAW;
                    Initiate_Driving_Corrections = true;
                    Initiate_RangeC = true;

                    double Power_Shoot = Shooter_Control();
                    Shooter.setPower(Power_Shoot);

                    if (Current_Shooter_RPM >= TargetShootingRPM - 200) {
                        Intake.setPower(1);
                    } else {
                        Intake.setPower(0);
                    }

                    if (Waited_Time >= Wait_Time) {
                        StopDriving();
                        Shooter.setPower(0);
                        Intake.setPower(0);
                        Wait_Time = 0;
                        Timer.reset();
                        Initiate_Driving_Corrections = false;
                        Initiate_RangeC = false;
                        state = AutoState.Set_Up_Next_Row;
                    }
                    break;

                case Set_Up_Next_Row:
                    Row_To_Intake += 1;
                    if (Row_To_Intake >= 4) {
                        state = AutoState.End_Auto;
                    } else {
                        state = AutoState.Rotate_To_Row;
                    }
                    break;

                case End_Auto:
                    StopDriving();
                    Shooter.setPower(0);
                    Intake.setPower(0);
                    break;
            }
        }
    }

    private void initializeHardware() {
        FrontLeftWheels = hardwareMap.get(DcMotorEx.class, "frontLeft");
        FrontRightWheels = hardwareMap.get(DcMotorEx.class, "frontRight");
        BackLeftWheels = hardwareMap.get(DcMotorEx.class, "backLeft");
        BackRightWheels = hardwareMap.get(DcMotorEx.class, "backRight");

        Shooter = hardwareMap.get(DcMotorEx.class, "flywheel");
        Intake = hardwareMap.get(DcMotor.class, "intake");
        Camera_Servo = hardwareMap.get(Servo.class, "CameraS");

        FrontLeftWheels.setDirection(DcMotorEx.Direction.REVERSE);
        BackRightWheels.setDirection(DcMotorEx.Direction.REVERSE);
        FrontRightWheels.setDirection(DcMotorEx.Direction.FORWARD);
        BackLeftWheels.setDirection(DcMotorEx.Direction.FORWARD);

        Shooter.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        Shooter.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        Shooter.setDirection(DcMotorEx.Direction.REVERSE);

        imu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters parameters = new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.DOWN,
                        RevHubOrientationOnRobot.UsbFacingDirection.LEFT
                )
        );
        imu.initialize(parameters);

        if (Use_Camera) {
            aprilTag = new AprilTagProcessor.Builder()
                    .setCameraPose(Camera_Position, Camera_Orientation)
                    .build();

            visionPortal = VisionPortal.easyCreateWithDefaults(
                    hardwareMap.get(WebcamName.class, "Webcam 1"),
                    aprilTag
            );
        }
    }

    private void UpdateData() {
        UpdateAprilTagData();
        UpdateShooterRPM();
        UpdateIMUData();
        UpdateTelemetry();
    }

    private void UpdateAprilTagData() {
        if (!Use_Camera) { return; }
        List<AprilTagDetection> detections = aprilTag.getDetections();
        boolean Found_Yet = false;
        for (AprilTagDetection detection : detections) {
            if (detection.metadata != null && detection.id == DESIRED_TAG_ID) {
                Found_Yet = true;

                Tag_X = detection.robotPose.getPosition().x;
                Tag_Y = detection.robotPose.getPosition().y;
                Tag_Z = detection.robotPose.getPosition().z;

                Tag_Pitch_Angle = FilterAngles(detection.robotPose.getOrientation().getPitch(AngleUnit.DEGREES), Tag_Pitch_Angle);
                Tag_Roll_Angle = FilterAngles(detection.robotPose.getOrientation().getRoll(AngleUnit.DEGREES), Tag_Roll_Angle);
                Tag_Yaw_Angle = FilterAngles(detection.robotPose.getOrientation().getYaw(AngleUnit.DEGREES), Tag_Yaw_Angle);

                Tag_Range = detection.ftcPose.range;
                Tag_Bearing = detection.ftcPose.bearing;
            }
        }
        Tag_Targeting = Found_Yet;
        if (!Found_Yet) {
            Tag_X = 0;
            Tag_Y = 0;
            Tag_Z = 0;
            Tag_Pitch_Angle = 0;
            Tag_Roll_Angle = 0;
            Tag_Yaw_Angle = 0;
        }
    }

    private void UpdateShooterRPM() {
        Current_Shooter_RPM = (Shooter.getVelocity() * 60.0) / TPR_Shooter;
    }

    private void UpdateIMUData() {
        IMU_Pitch_Angle = imu.getRobotYawPitchRollAngles().getPitch(AngleUnit.DEGREES);
        IMU_Roll_Angle = imu.getRobotYawPitchRollAngles().getRoll(AngleUnit.DEGREES);
        IMU_Yaw_Angle = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }

    private void UpdateTelemetry() {
        telemetry.addData("State", state);
        telemetry.addData("Row", Row_To_Intake);
        telemetry.addData("Shooter RPM", String.format("%.0f", Current_Shooter_RPM));
        telemetry.addData("Tag Range", String.format("%.1f", Tag_Range));
        telemetry.addData("Tag Bearing", String.format("%.1f", Tag_Bearing));

        telemetry.addLine();
        telemetry.addData("Tag X", String.format("%.1f", Tag_X));
        telemetry.addData("Target_X_Position", Target_X_Position);

        telemetry.addLine();
        telemetry.addData("Target_IMU_YAW", Target_IMU_YAW);
        telemetry.addData("IMU Yaw", String.format("%.1f", IMU_Yaw_Angle));

        telemetry.addLine();
        telemetry.addData("Servo Pos", String.format("%.3f", Camera_Servo.getPosition()));

        telemetry.addData("Wait_Time", Wait_Time);
        telemetry.addData("Waited_Time", Waited_Time);
        telemetry.update();
    }

    public void Drive() {
        double[] speeds = {
                (-forward + strafe + turn),
                (-forward - strafe + turn),
                (-forward - strafe - turn),
                (-forward + strafe - turn)
        };

        double max = Math.max(Math.max(Math.abs(speeds[0]), Math.abs(speeds[1])), 
                             Math.max(Math.abs(speeds[2]), Math.abs(speeds[3])));

        if (max > 1.0) {
            for (int i = 0; i < 4; i++) {
                speeds[i] /= max;
            }
        }

        FrontLeftWheels.setPower(speeds[0]);
        FrontRightWheels.setPower(speeds[1]);
        BackLeftWheels.setPower(speeds[2]);
        BackRightWheels.setPower(speeds[3]);
    }

    public void StopDriving() {
        forward = 0;
        turn = 0;
        strafe = 0;
        FrontLeftWheels.setPower(0);
        FrontRightWheels.setPower(0);
        BackLeftWheels.setPower(0);
        BackRightWheels.setPower(0);
    }

    public double Shooter_Control() {
        Current_Shooter_RPM = (Shooter.getVelocity() * 60.0) / TPR_Shooter;
        double error = TargetShootingRPM - Current_Shooter_RPM;
        integral_Shooter += error;
        double derivative = error - lastError_Shooter;
        lastError_Shooter = error;
        double power = (kP_Shooter * error)
                + (kI_Shooter * integral_Shooter)
                + (kD_Shooter * derivative)
                + (kV_Shooter * TargetShootingRPM);
        power = Math.max(0, Math.min(1, power));
        return power;
    }

    public double Turn_Control(double error, double Target) {
        integral_Turn += error;
        double derivative = error - lastError_Turn;
        lastError_Turn = error;
        double power = (kP_Turn * error)
                + (kI_Turn * integral_Turn)
                + (kD_Turn * derivative);
        power = Math.max(-1, Math.min(1, power));
        return power;
    }

    public double Strafe_Control(double error, double Target) {
        integral_Strafe += error;
        double derivative = error - lastError_Strafe;
        lastError_Strafe = error;
        double power = (kP_Strafe * error)
                + (kI_Strafe * integral_Strafe)
                + (kD_Strafe * derivative);
        power = Math.max(-1, Math.min(1, power));
        return power;
    }

    public double Range_Control(double error, double Target) {
        integral_Range += error;
        double derivative = error - lastError_Range;
        lastError_Range = error;
        double power = (kP_Range * error)
                + (kI_Range * integral_Range)
                + (kD_Range * derivative);
        power = Math.max(-1, Math.min(1, power));
        return power;
    }

    public boolean Check_Tolerance(double Number, double Target, double Tolerance) {
        return (Number <= (Target + Tolerance)) && (Number >= (Target - Tolerance));
    }

    public double FilterAngles(double N, double Prev) {
        return 0.8 * Prev + 0.2 * N;
    }

    public void Driving_Correction() {
        if (!Initiate_Driving_Corrections) { return; }
        
        boolean Turn_Aligned = Check_Tolerance(IMU_Yaw_Angle, Target_IMU_YAW, Yaw_Tolerance);
        boolean Tag_X_Aligned = Check_Tolerance(Tag_X, Target_X_Position, X_Tolerance);
        boolean Tag_Range_Aligned = Check_Tolerance(Tag_Range, Shooting_Distance, Range_Tolerance);

        if (!Turn_Aligned) {
            double error = Target_IMU_YAW - IMU_Yaw_Angle;
            turn = Turn_Control(error, Target_IMU_YAW);
        } else {
            turn = 0;
        }

        if (!Tag_X_Aligned) {
            double error = Tag_X - Target_X_Position;
            strafe = Strafe_Control(error, Target_X_Position);
        } else {
            strafe = 0;
        }

        if (Initiate_RangeC && !Tag_Range_Aligned) {
            double error = Shooting_Distance - Tag_Range;
            forward = Range_Control(error, Shooting_Distance);
        } else {
            forward = 0;
        }

        Drive();
    }

    public void Camera_Targeting() {
        if (!Tag_Targeting) {
            //Camera_Servo.setPosition(ServoCenter);
            resetCameraServoState();
            return;
        }

        if (Math.abs(Tag_Bearing) <= Bearing_Tolerance) {
            integral_Servo = 0;
            return;
        }

        double error = Tag_Bearing;

        double pTerm = Servo_P_GAIN * error;

        integral_Servo += error;
        integral_Servo = Math.max(-100, Math.min(100, integral_Servo));
        double iTerm = Servo_I_GAIN * integral_Servo;

        double dTerm = Servo_D_GAIN * (error - lastError_Servo);
        lastError_Servo = error;

        double adjustment = (pTerm + iTerm + dTerm) / MAX_SERVO_RANGE;
        double newPos = ServoCenter + adjustment;

        newPos = Math.max(ServoMin, Math.min(ServoMax, newPos));

        newPos = (0.8 * lastServoPos) + (0.2 * newPos);
        lastServoPos = newPos;

        Camera_Servo.setPosition(newPos);
    }

    private void resetCameraServoState() {
        lastError_Servo = 0;
        integral_Servo = 0;
        lastServoPos = ServoCenter;
    }
}
