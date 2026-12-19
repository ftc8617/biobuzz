package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "BlueAimTeleOp", group = "TeleOp")
public class BlueAimTeleOp extends LinearOpMode {
    private static final double DRIVE_NORMAL_MULTIPLIER = 0.65;
    private static final double DRIVE_PRECISION_MULTIPLIER = 0.35;
    private static final double SHOOTER_STEP = 0.05;
    private static final double SHOOTER_POWER = .61;
    private double intakePower = 0.0;
    private boolean lastDpadUp = false;
    private boolean lastDpadDown = false;
    private boolean lastDpadLeft = false;
    private boolean lastRightBumper2 = false;
    private boolean lastL2 = false;
    private boolean lastR2 = false;
    private boolean lastX2 = false;
    private boolean isWallUp = false;
    private boolean isSwaying = false;
    private boolean isRampOut = false;
    private final double LAUNCH_EFFICIENCY = 0.9;
    private final double MAX_LAUNCHER_ANGULAR_VELOCITY = 193.33 * Math.PI; // assuming 5800 RPM max
    private final double LAUNCHER_RADIUS = 1.42; // inches
    private final double LAUNCHER_HEIGHT = 5.25; // inches
    private final double TARGET_HEIGHT = 60; // inches
    private final double LAUNCH_ANGLE = 85; // degrees

    private final RobotHardware robot = new RobotHardware();

    private double shooterPower = 0.0;

    private final double cosSqrLaunchAngle = Math.cos(LAUNCH_ANGLE) * Math.cos(Math.toRadians(LAUNCH_ANGLE));
    private final double sinLaunchAngle = Math.sin(Math.toRadians(LAUNCH_ANGLE));
    private final double motorSpeedTerm = (MAX_LAUNCHER_ANGULAR_VELOCITY * LAUNCH_EFFICIENCY * LAUNCHER_RADIUS) *
         (MAX_LAUNCHER_ANGULAR_VELOCITY * LAUNCH_EFFICIENCY * LAUNCHER_RADIUS) / 4;
    private final double partOfCosSqrTerm = 2 * (LAUNCHER_HEIGHT - TARGET_HEIGHT);
    private final double cosSqrTerm = partOfCosSqrTerm * cosSqrLaunchAngle * motorSpeedTerm;
    private final double sinTerm = sinLaunchAngle * motorSpeedTerm;
    public double speed;

    @Override
    public void runOpMode() {
        robot.init(hardwareMap);

        robot.odo.resetPosAndIMU();
        sleep(100);

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        while (opModeIsActive()) {
            robot.odo.update();
            double y  = -gamepad1.left_stick_y;
            double x  = gamepad1.left_stick_x;
            double rx = gamepad1.right_stick_x;
            speed = gamepad1.right_bumper ? 0.65 : 0.35;

            robot.driveMecanum(y, x, rx, speed);

            if (gamepad1.left_bumper) {
                if (robot.tryAim(telemetry, false)) {
                    gamepad1.rumble(200);
                }
            }

            boolean lastDpadUp = gamepad2.dpad_up;

            if (gamepad2.left_bumper) {
                shooterPower = 0.0;
            } else {
                boolean lastDpadDown = false;
                if (gamepad2.dpad_up && !lastDpadUp) {
                    shooterPower = 0.65;
                } else if (gamepad2.dpad_down && !lastDpadDown) {
                    shooterPower = 0;
                }
            }

            shooterPower = Math.max(-1.0, Math.min(1.0, Math.round(shooterPower * 100.0) / 100.0));

            double targetVelocity = shooterPower * RobotHardware.MAX_SHOOTER_VELOCITY;
            robot.setShooterVelocity(targetVelocity);

            boolean currentL2 = gamepad1.left_trigger > 0.5;
            boolean currentR2 = gamepad1.right_trigger > 0.5;

            if (currentL2 && !lastL2) {
                intakePower = 1.0;
            }
            else if (currentR2 && !lastR2) {
                intakePower = -1.0;
            }
            else if (gamepad1.cross) {
                intakePower = 0.0;
            }

            lastL2 = currentL2;
            lastR2 = currentR2;
            robot.setIntakePower(intakePower);

            telemetry.update();
            sleep(20);

            if (gamepad2.triangle) {
                robot.wallUp();
                isWallUp = false;
            } else {
                robot.wallFlat();
                isWallUp = true;
            }

            if (gamepad2.right_bumper && !lastRightBumper2) {
                isWallUp = !isWallUp;
                if (isWallUp) {
                    robot.wallUp();
                } else {
                    robot.wallFlat();
                }
            }
            lastRightBumper2 = gamepad2.right_bumper;

            if (gamepad2.dpad_left && !lastDpadLeft) {
                isSwaying = !isSwaying;
            }
            lastDpadLeft = gamepad2.dpad_left;

            if (isSwaying) {
                double swayPos = (Math.sin(getRuntime() * 3.0) + 1.0) / 2.0;
                robot.setSwayPosition(swayPos);
            } else {
                robot.setSwayPosition(.5);
            }

            if (gamepad2.x && !lastX2) {
                isRampOut = !isRampOut;
                if (isRampOut) {
                    robot.rampOut();
                } else {
                    robot.rampRetracted();
                }
            }
            lastX2 = gamepad2.x;
        }

        robot.closeVisionPortal();
    }
}
