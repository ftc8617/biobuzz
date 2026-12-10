package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;
import java.util.Optional;

@TeleOp(name = "AimAngle TeleOp", group = "TeleOp")
public class AimAngleTeleOp extends LinearOpMode {
    private final LAUNCH_EFFICIENCY = 0.9;
    private final MAX_LAUNCHER_ANGULAR_VELOCITY = 193.33 * Math.PI; // assuming 5800 RPM max
    private final LAUNCHER_RADIUS = 1.42; // inches
    private final LAUNCHER_HEIGHT = 5.25; // inches
    private final TARGET_HEIGHT = 60; // inches
    private final LAUNCH_ANGLE = 85; // degrees

    private Position cameraPosition = new Position(
            DistanceUnit.INCH, 0, 0, 0, 0);
    private YawPitchRollAngles cameraOrientation = new YawPitchRollAngles(
            AngleUnit.DEGREES, 0, -90, 0, 0);

    private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;

    private final RobotHardware robot = new RobotHardware();

    private final g = 386.088583; // inches/s^2

    @Override
    public void runOpMode() {
        robot.init(hardwareMap);

        initAprilTag();

        robot.odo.resetPosAndIMU();
        sleep(100);

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        robot.driveMecanum(y, x, rx, speedMultiplier);

        waitForStart();

        double cosSqrLaunchAngle = Math.cos(LAUNCH_ANGLE) * Math.cos(Math.toRadians(LAUNCH_ANGLE));
        double sinLaunchAngle = Math.sin(Math.toRadians(LAUNCH_ANGLE));
        double motorSpeedTerm = (MAX_LAUNCHER_ANGULAR_VELOCITY * LAUNCH_EFFICIENCY * LAUNCHER_RADIUS) * 
                                (MAX_LAUNCHER_ANGULAR_VELOCITY * LAUNCH_EFFICIENCY * LAUNCHER_RADIUS) >> 2;
        double partOfCosSqrTerm = 2 * (LAUNCHER_HEIGHT - TARGET_HEIGHT);
        double cosSqrTerm = partOfCosSqrTerm * cosSqrLaunchAngle * motorSpeedTerm;
        double sinTerm = sinLaunchAngle * motorSpeedTerm;

        while (opModeIsActive()) {
            robot.odo.update();
            double y  = -gamepad1.left_stick_y;
            double x  = gamepad1.left_stick_x;
            double rx = gamepad1.right_stick_x;
            double speed = gamepad1.right_bumper ? 0.65 : 0.35;

            robot.driveMecanum(y, x, rx, speed);

            if (gamepad2.square) {
                tryAim();
            }

            if (gamepad2.left_bumper) {
                shooterPower = 0.0;
            } else {
                if (gamepad2.dpad_up && !lastDpadUp) {
                    shooterPower = 0.65;
                } else if (gamepad2.dpad_down && !lastDpadDown) {
                    shooterPower = 0;
                }
            }

            telemetry.update();
            sleep(20);
        }

        if (visionPortal != null) {
            visionPortal.close();
        }
    }

    private void initAprilTag() {
        aprilTag = new AprilTagProcessor.Builder()
                .setTagLibrary(AprilTagGameDatabase.getCurrentGameTagLibrary())
                .setCameraPose(cameraPosition, cameraOrientation)
                .build();

        VisionPortal.Builder builder = new VisionPortal.Builder();

        builder.setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"));

        builder.addProcessor(aprilTag);
        visionPortal = builder.build();
    }

    private void tryAim() {
        List<AprilTagDetection> currentDetections = aprilTag.getDetections();

        if (currentDetections.isEmpty()) {
            telemetry.addData("Status", "No targets detected");
            return;
        }

        for (AprilTagDetection detection : currentDetections) {
            if (detection instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;

                boolean isMyAlliance = cluster.metadata != null
                        && cluster.metadata.name != null
                        && cluster.metadata.name.contains("RED");
                boolean isUpwardFacing = Math.abs(cluster.ftcPose.roll) < 90.0;

                if (isMyAlliance && isUpwardFacing) {
                    telemetry.addData("Target Cell", cluster.metadata.name);
                    telemetry.addData("Center Offset (X, Y, Z)", "%.1f, %.1f, %.1f",
                            cluster.ftcPose.x, cluster.ftcPose.y, cluster.ftcPose.z);
                    telemetry.addData("Bearing / Range", "%.1f deg / %.1f in",
                            cluster.ftcPose.bearing, cluster.ftcPose.range);
                    
                    double distSqrd = cluster.ftcPose.x * cluster.ftcPose.x + fixedY * fixedY;
                    
                    fixedY = cluster.ftcPose.y * Math.cos(Math.toRadians(pitchAngle)) - cluster.ftcPose.z * Math.sin(2 * Math.toRadians(pitchAngle));

                    shooterPower = Math.sqrt((g * distSqrd / (
                    cosSqrTerm + Math.sqrt(distSqrd) * sinTerm)));

                    robot.driveMecanum(0, 0, cluster.ftcPose.bearing, speed);
                }
            }
        }
    }
}
