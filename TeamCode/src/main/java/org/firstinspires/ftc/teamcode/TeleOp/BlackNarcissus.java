package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorControllerEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.Memory;

@TeleOp(name = "BlackNarcissus", group = "Swerve")
//@Disabled
public class BlackNarcissus extends LinearOpMode {

    private DcMotor frontLeftDrive, frontRightDrive, backLeftDrive, backRightDrive;
    private CRServo frontLeftSteer, frontRightSteer, backLeftSteer, backRightSteer;
    private AnalogInput frontLeftEncoder, frontRightEncoder, backLeftEncoder, backRightEncoder;
    private DcMotor intake1, intake2;
    private DcMotorEx launcher1, launcher2;
    private Servo blocker;
    private CRServo turret;
    private AnalogInput turretEncoder;
    private Servo aimingFlap;
    private Servo flowerMech;

    private GoBildaPinpointDriver pinpoint;
    private IMU imu;
    private VoltageSensor voltageSensor;

    private PIDFCoefficients pidf;


    // SWERVE GEOMETRY
    final double TRACK_WIDTH = 17.258;
    final double WHEELBASE   = 13.544;
    final double R = Math.hypot(TRACK_WIDTH, WHEELBASE);

    final double FRONT_LEFT_OFFSET  = 0.05;
    final double FRONT_RIGHT_OFFSET = 1.33;
    final double BACK_LEFT_OFFSET   = 3.09;
    final double BACK_RIGHT_OFFSET  = 0.45;


    final double STEER_SPEED = 0.6;
    final double DRIVE_DEADBAND = 0.05;
    final double STEER_DEADBAND = 0.05;
    final double TURRET_DEADBAND = 0.03;

    private boolean lockWheels = false;
    double fieldCentricOffset = 0.0; // Set at the start of TeleOp.

    // SPEED CONTROL
    final double MAX_SPEED_DEFAULT = 0.8;
    final double MAX_SPEED_SLOW_MODE = 0.2;

    // Normalize motors
    final double MAX_BATTERY_VOLTAGE = 14.5;
    private boolean launching = false;
    private boolean wasLauncherTriggerPressed = false;
    private boolean flowerMechActive = false;
    private boolean wasFlowerMechTriggerPressed = false;
    double FLYWHEEL_KF = 32767.0 / 2150;
    double FLYWHEEL_KP = FLYWHEEL_KF * 0.145;
    double FLYWHEEL_KI = 0.0;//FLYWHEEL_KP * 0.1;
    double FLYWHEEL_KD = 0.0;

    // TURRET
    final double TURRET_SPEED = 0.8;
    final double TURRET_ENCODER_OFFSET = 3.13;

    // Poses (Using positions from the blue side of the field when viewed though the Pedro Pathing Visualizer website)
    private final Pose2D gardenCornerPosition = new Pose2D(DistanceUnit.INCH, 141.5 - 6.47, 141.5 - 6.5, AngleUnit.DEGREES, 180.0);
    final double FIRST_HIVE_Y = 85.8;
    final double SECOND_HIVE_Y = 55.8;
    final double HIVE_X = 84.1; // 84.1


    @Override
    public void runOpMode() {

        initializeHardware();

        initializePIDF(FLYWHEEL_KP, FLYWHEEL_KI, FLYWHEEL_KD, FLYWHEEL_KF);

        waitForStart();

        //imu.resetYaw();
        pinpoint.setHeading(Memory.storedPosition.getHeading(AngleUnit.RADIANS), AngleUnit.RADIANS);
        pinpoint.setPosition(Memory.storedPosition);
        fieldCentricOffset = pinpoint.getHeading(AngleUnit.RADIANS);

        double targetAngleFL = 0, targetAngleFR = 0, targetAngleBL = 0, targetAngleBR = 0;


        while (opModeIsActive()) {

            // MISC
            double batteryVoltage = (voltageSensor != null) ? voltageSensor.getVoltage() : Double.NaN;

            if (gamepad1.x) {
                lockWheels = true;
            }

            // FIELD-CENTRIC RESETTING
            if (gamepad1.dpad_up) { // Reset heading
                imu.resetYaw();
                pinpoint.setHeading(180.0, AngleUnit.DEGREES);
                fieldCentricOffset = pinpoint.getHeading(AngleUnit.RADIANS);
            }

            if (gamepad1.dpad_down) { // Reset location
                pinpoint.setPosX(gardenCornerPosition.getX(DistanceUnit.INCH), DistanceUnit.INCH);
                pinpoint.setPosY(gardenCornerPosition.getY(DistanceUnit.INCH), DistanceUnit.INCH);
            }

            // PINPOINT
            pinpoint.update();
            Pose2D pinpointPosition = pinpoint.getPosition();
            double pinpointPositionX = pinpointPosition.getX(DistanceUnit.INCH);
            double pinpointPositionY = pinpointPosition.getY(DistanceUnit.INCH);
            double pinpointHeading = pinpointPosition.getHeading(AngleUnit.RADIANS);

            if (gamepad1.dpad_left) { // Soft reset heading
                fieldCentricOffset = pinpoint.getHeading(AngleUnit.RADIANS);
            }

            double heading = pinpointHeading - fieldCentricOffset;

            // SWERVE-DRIVE CODE
            // Slow speed
            double speedMultiplier = MAX_SPEED_DEFAULT;
            if (gamepad1.right_bumper) {
                speedMultiplier = MAX_SPEED_SLOW_MODE;
            }
            // Raw inputs
            double rawY = -gamepad1.left_stick_y * speedMultiplier; // Forward/Backward
            double rawX = gamepad1.left_stick_x * speedMultiplier;  // Strafe Left/Right
            double rot = gamepad1.right_stick_x * speedMultiplier;  // Rotation

            // Field-centric inputs
            double robotX = rawX * Math.cos(heading) + rawY * Math.sin(heading);
            double robotY = -rawX * Math.sin(heading) + rawY * Math.cos(heading);

            // Swerve math
            double A = robotX - rot * (WHEELBASE / R);
            double B = robotX + rot * (WHEELBASE / R);
            double C = robotY - rot * (TRACK_WIDTH / R);
            double D = robotY + rot * (TRACK_WIDTH / R);

            double speedFrontLeft  = Math.hypot(B, D);
            double speedFrontRight = Math.hypot(B, C);
            double speedBackLeft   = Math.hypot(A, D);
            double speedBackRight  = Math.hypot(A, C);
            double maxSpeed = Math.max(Math.max(speedFrontLeft, speedFrontRight), Math.max(speedBackLeft, speedBackRight));
            if (maxSpeed > 1.0) {
                speedFrontLeft /= maxSpeed;
                speedFrontRight /= maxSpeed;
                speedBackLeft /= maxSpeed;
                speedBackRight /= maxSpeed;
            }

            // Steering Logic
            if (Math.abs(robotX) > DRIVE_DEADBAND || Math.abs(robotY) > DRIVE_DEADBAND || Math.abs(rot) > DRIVE_DEADBAND) {
                targetAngleFL = Math.atan2(B, D);
                targetAngleFR = Math.atan2(B, C);
                targetAngleBL = Math.atan2(A, D);
                targetAngleBR = Math.atan2(A, C);
                lockWheels = false;
            } else {
                speedFrontLeft = 0; speedFrontRight = 0; speedBackLeft = 0; speedBackRight = 0;
            }

            // Lock wheels
            if (lockWheels) {
                targetAngleFL = -Math.PI / 4; targetAngleFR = Math.PI / 4;
                targetAngleBL = Math.PI / 4; targetAngleBR = -Math.PI / 4;
                speedFrontLeft = 0; speedFrontRight = 0; speedBackLeft = 0; speedBackRight = 0;
            }

            // Run swerve modules
            runModule(frontLeftDrive, frontLeftSteer, frontLeftEncoder, FRONT_LEFT_OFFSET, speedFrontLeft, targetAngleFL);
            runModule(frontRightDrive, frontRightSteer, frontRightEncoder, FRONT_RIGHT_OFFSET, speedFrontRight, targetAngleFR);
            runModule(backLeftDrive, backLeftSteer, backLeftEncoder, BACK_LEFT_OFFSET, speedBackLeft, targetAngleBL);
            runModule(backRightDrive, backRightSteer, backRightEncoder, BACK_RIGHT_OFFSET, speedBackRight, targetAngleBR);

            // TURRET
            double hiveY = Math.min(Math.max(
                    SECOND_HIVE_Y,
                    pinpointPositionY),
                    FIRST_HIVE_Y
            );
            double radiansToHive = Math.atan2(
                    hiveY - pinpointPositionY,
                    HIVE_X - pinpointPositionX
            );
            double targetAngle = radiansToHive - heading; // Rotate by 180°
            runTurret(turret, turretEncoder, TURRET_ENCODER_OFFSET, targetAngle);

            double distanceToHive = Math.sqrt(Math.pow(HIVE_X - pinpointPositionX, 2) + Math.pow(hiveY - pinpointPositionY, 2));

            // Set aiming flap
            aimingFlap.setPosition(0.56);

            // INTAKE AND BLOCKER
            if (gamepad1.left_trigger > 0.5) {
                blocker.setPosition(0.5); // Open
                //intake1.setPower(0.55);
                //intake2.setPower(0.55);
            } else {
                blocker.setPosition(0.35); // Closed
                intake1.setPower(0.0);
                intake2.setPower(0.0);
            }
            if (gamepad1.right_trigger > 0.5) {
                intake1.setPower(1.0); // Fast intake
                intake2.setPower(1.0);
            }

            // LAUNCHER
            boolean toggleLauncher = gamepad1.left_bumper;
            if (toggleLauncher && !wasLauncherTriggerPressed) {
                launching = !launching;
            }
            pidf.f = FLYWHEEL_KF * (MAX_BATTERY_VOLTAGE / batteryVoltage);
            launcher1.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
            launcher2.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
            double targetLaunchVelocity = 1800; // Perfect at 12.4 V
            if (launching) {
                launcher1.setVelocity(targetLaunchVelocity); // 1400 works even at low voltage.
                launcher2.setVelocity(targetLaunchVelocity); // 1400
            } else {
                launcher1.setVelocity(0.0);
                launcher2.setVelocity(0.0);
            }
            wasLauncherTriggerPressed = toggleLauncher;

            // FLOWER MECHANISM
            // LAUNCHER
            boolean toggleFlowerMech = gamepad1.y;
            if (toggleFlowerMech && !wasFlowerMechTriggerPressed) {
                flowerMechActive = !flowerMechActive;
            }
            if (flowerMechActive) {
                flowerMech.setPosition(0.52); // Active
            } else if (launching && launcher1.getVelocity() >= targetLaunchVelocity) {
                flowerMech.setPosition(0.90); // Inactive - Flywheel spun up
            } else {
                flowerMech.setPosition(1.0); // Inactive
            }
            wasFlowerMechTriggerPressed = toggleFlowerMech;

            // TELEMETRY
            telemetry.addData("--- PINPOINT ---", "");
            telemetry.addData("Pinpoint X:", pinpointPositionX);
            telemetry.addData("Pinpoint Y:", pinpointPositionY);
            telemetry.addData("Pinpoint Heading Raw:", heading);
            telemetry.addData("Pinpoint Heading Degrees:", toDegrees(heading));
            telemetry.addData("", "");
            telemetry.addData("--- HIVE ---", "");
            telemetry.addData("Hive Y:", hiveY);
            telemetry.addData("Distance To Hive:", distanceToHive);
            telemetry.addData("", "");
            telemetry.addData("--- FLYWHEEL ---", "");
            telemetry.addData("flywheel1 Velocity:", launcher1.getVelocity());
            telemetry.addData("flywheel2 Velocity:", launcher2.getVelocity());
            telemetry.addData("", "");
            telemetry.addData("--- ROBOT ---", "");
            telemetry.addData("Battery Voltage:", voltageSensor.getVoltage());
            telemetry.update();
        }
    }

    private void initializeHardware() {
        // Swerve Drive Hardware
        frontLeftDrive  = hardwareMap.get(DcMotor.class, "frontLeftDrive"); // Motor Port 3
        frontRightDrive = hardwareMap.get(DcMotor.class, "frontRightDrive"); // Motor Port 2
        backLeftDrive   = hardwareMap.get(DcMotor.class, "backLeftDrive"); // Motor Port 1
        backRightDrive  = hardwareMap.get(DcMotor.class, "backRightDrive"); // Motor Port 0
        frontLeftSteer  = hardwareMap.get(CRServo.class, "frontLeftSteer"); // Servo Port 5
        frontRightSteer = hardwareMap.get(CRServo.class, "frontRightSteer"); // Servo Port 1
        backLeftSteer   = hardwareMap.get(CRServo.class, "backLeftSteer"); // Servo Port 0
        backRightSteer  = hardwareMap.get(CRServo.class, "backRightSteer"); // Servo Port 4
        frontLeftEncoder  = hardwareMap.get(AnalogInput.class, "frontLeftEncoder"); // Analog Input Devices Port 1
        frontRightEncoder = hardwareMap.get(AnalogInput.class, "frontRightEncoder"); // Analog Input Devices Port 0
        backLeftEncoder   = hardwareMap.get(AnalogInput.class, "backLeftEncoder"); // Analog Input Devices Port 2
        backRightEncoder  = hardwareMap.get(AnalogInput.class, "backRightEncoder"); // Analog Input Devices Port 3

        intake1  = hardwareMap.get(DcMotor.class, "intake1"); // Expansion Motor Port 2
        intake2 = hardwareMap.get(DcMotor.class, "intake2"); // Expansion Motor Port 3
        launcher1 = hardwareMap.get(DcMotorEx.class, "launcher1"); // Expansion Motor Port 0
        launcher2 = hardwareMap.get(DcMotorEx.class, "launcher2"); // Expansion Motor Port 1
        turret = hardwareMap.get(CRServo.class, "turret"); // Expansion Servo Port 5
        turretEncoder = hardwareMap.get(AnalogInput.class, "turretEncoder"); // Expansion Analog Input Devices Port 0
        blocker = hardwareMap.get(Servo.class, "blocker"); // Expansion Servo Port 3
        aimingFlap = hardwareMap.get(Servo.class, "aimingFlap"); // Expansion Servo Port 0
        flowerMech = hardwareMap.get(Servo.class, "flowerMech"); // Expansion Servo Port ?

        voltageSensor = hardwareMap.voltageSensor.iterator().next();
        imu = hardwareMap.get(IMU.class, "imu");
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        IMU.Parameters parameters = new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.UP,
                        RevHubOrientationOnRobot.UsbFacingDirection.RIGHT
                )
        );
        imu.initialize(parameters);

        // Pinpoint Odometry
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setOffsets(1.1417, -5.2437, DistanceUnit.INCH);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.REVERSED,
                GoBildaPinpointDriver.EncoderDirection.REVERSED);
        pinpoint.resetPosAndIMU();

        // Motor Directions
        launcher1.setDirection(DcMotorSimple.Direction.FORWARD);
        launcher2.setDirection(DcMotorSimple.Direction.REVERSE);

        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotor.Direction.FORWARD);
        backRightDrive.setDirection(DcMotor.Direction.FORWARD);

        // Set Zero Power Behavior
        frontLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Reset RunMode for all DC motors
        resetMotors(frontLeftDrive, frontRightDrive, backLeftDrive, backRightDrive);
    }

    private void initializePIDF(double KP, double KI, double KD, double KF) {
        pidf = new PIDFCoefficients(KP, KI, KD, KF);

        launcher1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        launcher1.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
        launcher2.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
    }

    private void runModule(DcMotor driveMotor, CRServo steerServo, AnalogInput encoder, double encoderOffset, double speed, double targetAngle) {
        double rawAngle = getRawAngle(encoder);
        double currentAngle = rawAngle - encoderOffset;
        currentAngle = wrapAngle(currentAngle);

        double delta = wrapAngle(targetAngle - currentAngle);

        if (Math.abs(delta) > Math.PI / 2) {
            delta = wrapAngle(delta + Math.PI);
            speed *= -1;
        }

        double servoPower = STEER_SPEED * delta;
        servoPower *= -1.0;

        if (Math.abs(servoPower) < STEER_DEADBAND) servoPower = 0;

        servoPower = Math.max(-1, Math.min(1, servoPower));

        steerServo.setPower(servoPower);
        driveMotor.setPower(speed);
    }

    private void runTurret(CRServo steerServo, AnalogInput encoder, double encoderOffset, double targetAngle) {
        double rawAngle = (2.0 * Math.PI) - getRawAngle(encoder); // module() rotation. REVERSE CRServo direction.
        double currentAngle = rawAngle - encoderOffset;
        currentAngle = wrapAngle(currentAngle);

        double delta = wrapAngle(targetAngle - currentAngle);

        double servoPower = TURRET_SPEED * delta;

        if (Math.abs(servoPower) < TURRET_DEADBAND) servoPower = 0;

        servoPower = Math.max( -1, Math.min(servoPower, 1 ));

        steerServo.setPower(servoPower);
    }

    private double wrapAngle(double angle) {
        while (angle > Math.PI) angle -= 2 * Math.PI;
        while (angle < -Math.PI) angle += 2 * Math.PI;
        return angle;
    }

    private void resetMotors(DcMotor... motors) {
        for (DcMotor m : motors) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
    }

    private double getRawAngle(AnalogInput encoder) {
        return encoder.getVoltage() / 3.3 * (2 * Math.PI);
    }

    private double normalizeVoltage(double batteryVoltage, double targetVoltage, double slopeGain) {
        return Math.min(Math.max(targetVoltage * (MAX_BATTERY_VOLTAGE / batteryVoltage) * slopeGain, 0.0), 1.0);
    }

    private double toDegrees(double radians) {
        return radians / Math.PI * 180;
    }
}

//&%@&$%&@%$&$%&$&$%%&$%&%$
/*///---------------------------------------------------------------------*//*
 • • • • • • • • • • • • • • • • • • • • • • • • • • • • •
 • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • •
 • • • • • • • • • • • • • • # • • • • # • • • • • • • • • • •
 • • • • • • • • • • • • • @&$@      $@& • • • • • • • • • • • • • • • • • •
 • • • • • • • • • • • • •    ##@      #&& • • • • • • • • • • • •
 • • • • • • • @&$%&@%$&$%@&$%&@%$&$%&$&$@&$%&@%$&$%$&$• • • • • • • • •
 • • • • • • • • • • • • • ......   ...... • • • • • • • • • • •
 • • • • • • • • • • • • ## ..    #   ..  ## • • • • • • • • • • • •
 • • • • • • • • • • • •  ###&@#  #  ##@%&#  • • • • • • • • • • • • • • •
 • • • • • • • • • • • • • :     # ##    : • • • • • • • • • • • • • • •
 • • • • • • • • • • • • • ###         ### • • • • • • • • • • • •
 • • • • • • • • • • • • • • #  ## ##  # • • • • • • • • • • • • • • • •
 • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • •
 • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • •
 • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • •
 • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • •
 • • • • • • • • • • • • • • • • • • • • • • • • • • • • •
 • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • •
 • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • •
 • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • •
  • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • •
 • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • •
 • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • •
 • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • •
 • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • •
  • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • •
 • • • • • • • • • • • • • • • • • • • • • • • • • • • • •
 • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • •
 • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • •
 • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • •
 • • • • • • • • • • • • • • • • • • • • • • • • • • • • •
 • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • •
 • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • •
 • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • •
 • • • • • • • • • • • • • • • • • • • • • • • • • • • • •
 • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • •
 • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • •
 • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • •
 • • • • • • • • • • • • • • • • • • • • • • • • • • • • •
 • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • •
 • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • •
 • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • • •


/*///---------------------------------------------------------------------*//*