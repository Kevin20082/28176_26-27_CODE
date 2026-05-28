package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.IMU;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import java.util.List;

@Autonomous(name = "Camera_Tracking_Test")
public class Camera_Tracking_Test extends LinearOpMode {

    // Servo Configuration
    public double ServoMax = 1.0;
    public double ServoMin = 0.0;
    public double ServoCenter = 0.5;
    public double Servo_Updated = 0.5;
    
    // PID Gains for Servo Control
    public double Servo_P_GAIN = 0.15;  // Increased from 0.01 - tune this!
    public double Servo_I_GAIN = 0.0; // Add integral control
    public double Servo_D_GAIN = 0.01;    // Add derivative if needed
    
    // Servo position limits (in degrees of movement)
    public double MAX_SERVO_RANGE = 180.0; // Total range the servo can move
    
    // Tracking state
    public double Tag_Bearing = 0;
    public double Tag_Range = 0;
    public double Tag_X = 0;
    public double Bearing_Tolerance = 2.0; // degrees

    public boolean Tag_Targeting = false;
    public static final int DESIRED_TAG_ID = 24;
    
    // PID state variables
    private double lastError_Servo = 0;
    private double integral_Servo = 0;
    private double lastServoPos = 0.5;
    
    // Vision
    private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;
    private Servo Camera_Servo;
    private IMU imu;
    
    @Override
    public void runOpMode() {
        initializeHardware();
        
        telemetry.addLine("Initialized. Press Play to start tracking.");
        telemetry.update();
        
        waitForStart();
        
        while (opModeIsActive()) {
            updateAprilTagData();
            updateServoPosition();
            updateTelemetry();
            sleep(20);
        }
        
        visionPortal.close();
    }
    
    private void initializeHardware() {
        // Initialize servo
        Camera_Servo = hardwareMap.get(Servo.class, "CameraS");
        Camera_Servo.setPosition(ServoCenter);
        
        // Initialize IMU
        imu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters parameters = new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.DOWN,
                        RevHubOrientationOnRobot.UsbFacingDirection.LEFT
                )
        );
        imu.initialize(parameters);
        
        // Initialize AprilTag processor
        aprilTag = new AprilTagProcessor.Builder()
                .setDrawAxes(true)
                .setDrawCubeProjection(true)
                .setDrawTagOutline(true)
                .build();
        
        visionPortal = VisionPortal.easyCreateWithDefaults(
                hardwareMap.get(WebcamName.class, "Webcam 1"),
                aprilTag
        );
    }
    
    private void updateAprilTagData() {
        List<AprilTagDetection> detections = aprilTag.getDetections();
        Tag_Targeting = false;
        
        for (AprilTagDetection detection : detections) {
            if (detection.metadata != null && detection.id == DESIRED_TAG_ID) {
                Tag_Targeting = true;
                
                Tag_X = detection.robotPose.getPosition().x;
                Tag_Bearing = detection.ftcPose.bearing;
                Tag_Range = detection.ftcPose.range;
                
                break; // Found target tag, stop searching
            }
        }
        
        // Reset values if tag not found
        if (!Tag_Targeting) {
            Tag_Bearing = 0;
            Tag_Range = 0;
            Tag_X = 0;
        }
    }
    
    private void updateServoPosition() {
        if (!Tag_Targeting) {
            // Center servo when tag is lost
            Camera_Servo.setPosition(ServoCenter);
            resetPIDState();
            return;
        }
        
        // Check if already aligned
        if (Math.abs(Tag_Bearing) <= Bearing_Tolerance) {
            // Maintain position but reset integral to prevent windup
            integral_Servo = 0;
            return;
        }
        
        // PID calculation
        // Error: positive bearing = tag to the right, need to move servo right
        double error = Tag_Bearing;
        
        // Proportional term
        double pTerm = Servo_P_GAIN * error;
        
        // Integral term (with anti-windup)
        integral_Servo += error;
        integral_Servo = Math.max(-100, Math.min(100, integral_Servo)); // Clamp integral
        double iTerm = Servo_I_GAIN * integral_Servo;
        
        // Derivative term
        double dTerm = Servo_D_GAIN * (error - lastError_Servo);
        lastError_Servo = error;
        
        // Combined output (normalize by MAX_SERVO_RANGE since bearing is in degrees)
        double adjustment = (pTerm + iTerm + dTerm) / MAX_SERVO_RANGE;
        
        // Calculate new servo position
        double newPos = Servo_Updated - adjustment;
        
        // Clamp to servo limits
        newPos = Math.max(ServoMin, Math.min(ServoMax, newPos));
        
        // Optional: Add smoothing to prevent jerky movements
        double smoothingFactor = 0.8;
        newPos = (smoothingFactor * lastServoPos) + (0.2 * newPos);
        lastServoPos = newPos;
        Servo_Updated = newPos;

        Camera_Servo.setPosition(newPos);
    }
    
    private void resetPIDState() {
        lastError_Servo = 0;
        integral_Servo = 0;
        lastServoPos = ServoCenter;
    }
    
    private void updateTelemetry() {
        telemetry.addLine("=== CAMERA TRACKING TEST ===");
        telemetry.addData("Tag Found", Tag_Targeting);
        telemetry.addData("Tag ID (searching for)", DESIRED_TAG_ID);
        telemetry.addData("Servo_Updated", Servo_Updated);

        telemetry.addLine();
        telemetry.addLine("--- Tag Data ---");
        telemetry.addData("Bearing (deg)", String.format("%.2f", Tag_Bearing));
        telemetry.addData("Range (in)", String.format("%.2f", Tag_Range));
        telemetry.addData("X Position (in)", String.format("%.2f", Tag_X));
        telemetry.addData("Bearing Tolerance", Bearing_Tolerance);
        
        telemetry.addLine();
        telemetry.addLine("--- Servo Control ---");
        telemetry.addData("Servo Position", String.format("%.3f", Camera_Servo.getPosition()));
        telemetry.addData("P Gain", Servo_P_GAIN);
        telemetry.addData("I Gain", Servo_I_GAIN);
        telemetry.addData("D Gain", Servo_D_GAIN);
        
        telemetry.addLine();
        telemetry.addLine("--- Instructions ---");
        telemetry.addLine("Adjust gains in updateServoPosition()");
        telemetry.addLine("Start with P_GAIN: 0.003-0.005");
        telemetry.addLine("If oscillating, reduce P or increase D");
        telemetry.addLine("If too slow, increase P");
        
        telemetry.update();
    }
}
