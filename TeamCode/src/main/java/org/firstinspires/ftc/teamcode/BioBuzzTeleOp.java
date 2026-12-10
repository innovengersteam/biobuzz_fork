package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "BioBuzz TeleOp", group = "BioBuzz")
public class BioBuzzTeleOp extends LinearOpMode {

    // ==========================================
    // HARDWARE
    // ==========================================

    // CONTROL HUB
    // Motor Port 0 = leftFront
    // Motor Port 1 = rightFront
    // Motor Port 3 = leftRear
    private DcMotor leftFront;
    private DcMotor rightFront;
    private DcMotor leftRear;

    // EXPANSION HUB
    // Motor Port 0 = intake
    // Motor Port 1 = outtake (encoder connected)
    // Motor Port 2 = rightRear
    private DcMotor intake;
    private DcMotorEx outtake;
    private DcMotor rightRear;

    // CONTROL HUB SERVOS
    // Servo Port 0 = transfer
    // Servo Port 2 = leftIntakeServo
    private CRServo transfer;
    private CRServo leftIntakeServo;

    // EXPANSION HUB SERVOS
    // Servo Port 0 = rightIntakeServo
    private CRServo rightIntakeServo;

    // CONTROL HUB LED
    // Servo Port 3 = intakeLED (white PWM headlight)
    private Servo intakeLED;

    // EXPANSION HUB LEDS
    // Servo Port 2 = outtakeLED (white PWM headlight)
    // Servo Port 4 = transferLED (white PWM headlight)
    private Servo outtakeLED;
    private Servo transferLED;

    // ==========================================
    // SETTINGS
    // ==========================================

    private static final double DRIVE_SPEED = 0.75;
    private static final double INTAKE_POWER = 1.0;
    private static final double TRANSFER_POWER = 1.0;
    private static final double INTAKE_SERVO_POWER = 1.0;

    // PWM headlight brightness commands.
    private static final double LED_ON = 1.0;
    private static final double LED_OFF = 0.0;

    private static final double START_RPM = 2650.0;
    private static final double RPM_STEP = 50.0;
    private static final double MAX_RPM = 6000.0;

    // Transfer may run only when measured flywheel speed
    // is within this many RPM of the target.
    private static final double FLYWHEEL_READY_TOLERANCE_RPM = 50.0;

    // Converted goBILDA 1:1 outtake motor
    private static final double OUTTAKE_TICKS_PER_REV = 28.0;
    private static final double OUTTAKE_GEAR_RATIO = 1.0;
    private static final double OUTTAKE_RATED_RPM = 6000.0;

    // Change this in software if the shooting direction
    // needs reversing. Keep the corrected power wiring.
    private static final DcMotorSimple.Direction OUTTAKE_DIRECTION =
            DcMotorSimple.Direction.FORWARD;

    private double targetRPM = START_RPM;

    // ==========================================
    // TOGGLE STATES
    // ==========================================

    private PinpointLocalizer pedroLocalizer;
    private Follower follower;
    private boolean holdActive = false;
    private boolean lastY = false;
    private Pose holdPose;

    private boolean intakeOn = false;

    // This records the driver's transfer request.
    // Actual transfer movement also requires flywheelReady.
    private boolean transferOn = false;

    private boolean outtakeOn = false;

    // Previous inputs for one action per press
    private boolean lastLeftTrigger = false;
    private boolean lastLeftBumper = false;
    private boolean lastRightTrigger = false;
    private boolean lastDpadUp = false;
    private boolean lastDpadDown = false;

    @Override
    public void runOpMode() {

        // ------------------------------------------
        // GET HARDWARE
        // ------------------------------------------

        leftFront = hardwareMap.get(DcMotor.class, "leftFront");
        rightFront = hardwareMap.get(DcMotor.class, "rightFront");
        leftRear = hardwareMap.get(DcMotor.class, "leftRear");
        rightRear = hardwareMap.get(DcMotor.class, "rightRear");

        intake = hardwareMap.get(DcMotor.class, "intake");
        outtake = hardwareMap.get(DcMotorEx.class, "outtake");

        transfer = hardwareMap.get(CRServo.class, "transfer");
        leftIntakeServo = hardwareMap.get(
                CRServo.class, "leftIntakeServo");
        rightIntakeServo = hardwareMap.get(
                CRServo.class, "rightIntakeServo");

        // PWM-controlled white LED headlights.
        intakeLED = hardwareMap.get(Servo.class, "intakeLED");
        outtakeLED = hardwareMap.get(Servo.class, "outtakeLED");
        transferLED = hardwareMap.get(Servo.class, "transferLED");

        // ------------------------------------------
        // OUTTAKE MOTOR CONFIGURATION OVERRIDE
        // ------------------------------------------

        // The generic dropdown definition does not match
        // the converted 1:1 gearbox.
        // Clone first so other motors are unaffected.
        MotorConfigurationType outtakeType =
                outtake.getMotorType().clone();

        outtakeType.setTicksPerRev(OUTTAKE_TICKS_PER_REV);
        outtakeType.setGearing(OUTTAKE_GEAR_RATIO);
        outtakeType.setMaxRPM(OUTTAKE_RATED_RPM);

        outtake.setMotorType(outtakeType);

        // ------------------------------------------
        // DIRECTIONS
        // ------------------------------------------

        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);
        leftRear.setDirection(DcMotorSimple.Direction.REVERSE);

        rightFront.setDirection(DcMotorSimple.Direction.FORWARD);
        rightRear.setDirection(DcMotorSimple.Direction.FORWARD);

        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        transfer.setDirection(DcMotorSimple.Direction.REVERSE);

        leftIntakeServo.setDirection(
                DcMotorSimple.Direction.REVERSE);
        rightIntakeServo.setDirection(
                DcMotorSimple.Direction.FORWARD);

        outtake.setDirection(OUTTAKE_DIRECTION);

        // Use normal brightness direction for all LEDs.
        intakeLED.setDirection(Servo.Direction.FORWARD);
        outtakeLED.setDirection(Servo.Direction.FORWARD);
        transferLED.setDirection(Servo.Direction.FORWARD);

        // ------------------------------------------
        // ZERO-POWER BEHAVIOR
        // ------------------------------------------

        leftFront.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);
        leftRear.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);
        rightRear.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        intake.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        outtake.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT);

        // ------------------------------------------
        // MOTOR MODES
        // ------------------------------------------

        // Drive and intake encoders are not connected.
        leftFront.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightFront.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        leftRear.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightRear.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // Restore closed-loop outtake velocity control.
        outtake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Keep existing PIDF coefficients unchanged.
        // Stop all mechanisms and turn OFF all LEDs.
        stopEverything();

        // Initialize the robot-specific Pedro profile once.
        pedroLocalizer = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
        follower = Constants.create(hardwareMap, pedroLocalizer);
        follower.setPose(Pose.zero());
        // Preserve the manual drivetrain setup after Pedro initialization.
        configureManualDrive();

        // ------------------------------------------
        // INITIAL TELEMETRY
        // ------------------------------------------

        telemetry.addLine("=== BIOBUZZ TELEOP READY ===");
        telemetry.addLine("Left stick = Drive / Strafe");
        telemetry.addLine("Right stick X = Turn");
        telemetry.addLine("LT = Toggle intake");
        telemetry.addLine("LB = Request / cancel transfer");
        telemetry.addLine("RT = Toggle outtake");
        telemetry.addLine("D-pad Up/Down = +/- 50 RPM");
        telemetry.addLine("Transfer waits for flywheel target speed.");
        telemetry.addLine("Outtake OFF clears transfer request.");
        telemetry.addLine("LEDs follow mechanism commands.");

        telemetry.addData(
                "Starting target RPM", "%.0f", targetRPM);

        telemetry.addData(
                "Flywheel ready tolerance",
                "+/- %.0f RPM",
                FLYWHEEL_READY_TOLERANCE_RPM
        );

        telemetry.addData(
                "Outtake ticks/rev",
                "%.2f",
                outtake.getMotorType().getTicksPerRev()
        );

        telemetry.addData(
                "Outtake gearing",
                "%.2f",
                outtake.getMotorType().getGearing()
        );

        telemetry.addData(
                "Outtake rated RPM",
                "%.0f",
                outtake.getMotorType().getMaxRPM()
        );

        telemetry.addData("Selected robot profile", "Robot");
        telemetry.addData("Pedro constants", "Constants");
        telemetry.addLine("Y press/release = Toggle Pedro Hold ON/OFF");
        telemetry.addLine("Pedro Hold is independent of outtake.");
        telemetry.addLine("Press PLAY to start.");
        telemetry.update();

        try {
            waitForStart();

            if (isStopRequested()) {
                return;
            }

            while (opModeIsActive()) {

                // ==================================
                // DRIVE
                // ==================================

                double forward = -gamepad1.left_stick_y;
                double strafe = gamepad1.left_stick_x;
                double turn = gamepad1.right_stick_x;

                double lf = forward + strafe + turn;
                double rf = forward - strafe - turn;
                double lr = forward - strafe + turn;
                double rr = forward + strafe - turn;

                // Preserve wheel-power ratios while keeping
                // each normalized command within -1 to +1.
                double max = Math.max(
                        1.0,
                        Math.max(
                                Math.abs(lf),
                                Math.max(
                                        Math.abs(rf),
                                        Math.max(
                                                Math.abs(lr),
                                                Math.abs(rr)
                                        )
                                )
                        )
                );

                // Drive commands are applied after flywheel feedback below.


                // ==================================
                // READ BUTTONS
                // ==================================

                boolean leftTrigger =
                        gamepad1.left_trigger > 0.5;

                boolean leftBumper =
                        gamepad1.left_bumper;

                boolean rightTrigger =
                        gamepad1.right_trigger > 0.5;

                boolean dpadUp =
                        gamepad1.dpad_up;

                boolean dpadDown =
                        gamepad1.dpad_down;

                // ==================================
                // TOGGLE MECHANISMS
                // ==================================

                if (leftTrigger && !lastLeftTrigger) {
                    intakeOn = !intakeOn;
                }

                if (rightTrigger && !lastRightTrigger) {
                    outtakeOn = !outtakeOn;
                }

                // Transfer toggle is handled below, after
                // checking the outtake state and target RPM.

                // ==================================
                // ADJUST TARGET RPM
                // ==================================

                if (dpadUp && !lastDpadUp) {
                    targetRPM += RPM_STEP;
                }

                if (dpadDown && !lastDpadDown) {
                    targetRPM -= RPM_STEP;
                }

                targetRPM = Range.clip(
                        targetRPM, 0.0, MAX_RPM);

                // ==================================
                // TRANSFER REQUEST
                // ==================================

                if (!outtakeOn || targetRPM <= 0.0) {

                    // Ignore transfer presses when outtake
                    // is OFF or its target speed is zero.
                    //
                    // Clear any previous request so transfer
                    // cannot restart automatically when
                    // outtake is turned back ON.
                    transferOn = false;

                } else if (leftBumper && !lastLeftBumper) {

                    // Request or cancel transfer.
                    //
                    // If flywheel is still accelerating,
                    // remember the request but keep transfer
                    // stopped until target speed is reached.
                    transferOn = !transferOn;
                }

                // Remember inputs for the next loop.
                // This must happen after checking all toggles.
                lastLeftTrigger = leftTrigger;
                lastLeftBumper = leftBumper;
                lastRightTrigger = rightTrigger;
                lastDpadUp = dpadUp;
                lastDpadDown = dpadDown;

                // ==================================
                // COMMAND MECHANISMS
                // ==================================

                intake.setPower(
                        intakeOn ? INTAKE_POWER : 0.0);

                // Run both intake servos with the intake motor.
                leftIntakeServo.setPower(
                        intakeOn ? INTAKE_SERVO_POWER : 0.0);
                rightIntakeServo.setPower(
                        intakeOn ? INTAKE_SERVO_POWER : 0.0);

                double commandedRPM =
                        outtakeOn ? targetRPM : 0.0;

                double requestedTicksPerSecond =
                        commandedRPM
                                * OUTTAKE_TICKS_PER_REV
                                / 60.0;

                outtake.setVelocity(requestedTicksPerSecond);

                // Transfer power is commanded below, only
                // after checking measured flywheel speed.

                // ==================================
                // READ OUTTAKE FEEDBACK
                // ==================================

                // One velocity sample per loop.
                double actualTicksPerSecond =
                        outtake.getVelocity();

                double signedActualRPM =
                        actualTicksPerSecond
                                * 60.0
                                / OUTTAKE_TICKS_PER_REV;

                double actualRPM =
                        Math.abs(signedActualRPM);

                double signedRPMError =
                        commandedRPM - signedActualRPM;

                // ==================================
                // TRANSFER SPEED INTERLOCK
                // ==================================

                // Require the flywheel to be commanded ON
                // with a positive target.
                //
                // Use signed RPM so reverse rotation cannot
                // incorrectly satisfy the speed check.
                //
                // Example: for a 2500 RPM target and 50 RPM
                // tolerance, flywheel is ready at 2450–2550 RPM.
                boolean flywheelReady =
                        outtakeOn
                                && targetRPM > 0.0
                                && Math.abs(signedRPMError)
                                <= FLYWHEEL_READY_TOLERANCE_RPM;

                // Exactly one drivetrain owner per loop: manual or Pedro.
                // Toggle only on Y release, independent of outtake and RPM.
                boolean y = gamepad1.y;
                if (!holdActive) {
                    // Keep odometry current while driving manually.
                    pedroLocalizer.update();
                }
                if (!y && lastY) {
                    if (holdActive) {
                        holdActive = false;
                        configureManualDrive();
                    } else {
                        Pose current = pedroLocalizer.pose();
                        holdPose = new Pose(current.x(), current.y(), current.heading());
                        follower.hold(holdPose);
                        holdActive = true;
                    }
                }
                lastY = y;
                if (holdActive) {
                    follower.update();
                } else {
                    leftFront.setPower(lf / max * DRIVE_SPEED);
                    rightFront.setPower(rf / max * DRIVE_SPEED);
                    leftRear.setPower(lr / max * DRIVE_SPEED);
                    rightRear.setPower(rr / max * DRIVE_SPEED);
                }

                // Transfer requires BOTH:
                // 1. A transfer request from the driver.
                // 2. Flywheel speed within target tolerance.
                //
                // If flywheel speed drops outside tolerance,
                // pause transfer. Resume when speed recovers
                // while the driver's request remains active.
                boolean transferRunning =
                        transferOn && flywheelReady;

                transfer.setPower(
                        transferRunning ? TRANSFER_POWER : 0.0);

                // ==================================
                // LED HEADLIGHTS
                // ==================================

                // Intake LED follows the intake motor command.
                intakeLED.setPosition(
                        intakeOn ? LED_ON : LED_OFF);

                // Outtake LED is ON while the outtake is
                // commanded to run at a positive RPM.
                //
                // Turning outtake OFF turns its LED OFF,
                // even while the flywheel coasts to a stop.
                boolean outtakeRunning =
                        commandedRPM > 0.0;

                outtakeLED.setPosition(
                        outtakeRunning ? LED_ON : LED_OFF);

                // Transfer LED follows the transfer motor
                // command, not the driver's pending request.
                //
                // Keep it OFF while waiting for flywheel speed.
                // Turn it OFF whenever transfer is paused.
                transferLED.setPosition(
                        transferRunning ? LED_ON : LED_OFF);

                // ==================================
                // TELEMETRY
                // ==================================

                telemetry.addLine("=== BIOBUZZ TELEOP ===");

                telemetry.addData(
                        "Intake", intakeOn ? "ON" : "OFF");

                telemetry.addData(
                        "Left Intake Servo", intakeOn ? "ON" : "OFF");

                telemetry.addData(
                        "Right Intake Servo", intakeOn ? "ON" : "OFF");

                telemetry.addData(
                        "Transfer",
                        transferRunning
                                ? "RUNNING"
                                : transferOn
                                  ? "WAITING FOR SPEED"
                                  : "OFF"
                );

                telemetry.addData(
                        "Transfer requested",
                        transferOn ? "YES" : "NO"
                );

                telemetry.addData(
                        "Outtake",
                        outtakeRunning ? "ON" : "OFF"
                );

                telemetry.addLine("--- LED HEADLIGHTS ---");

                telemetry.addData(
                        "Intake LED command",
                        intakeOn ? "ON" : "OFF"
                );

                telemetry.addData(
                        "Transfer LED command",
                        transferRunning ? "ON" : "OFF"
                );

                telemetry.addData(
                        "Outtake LED command",
                        outtakeRunning ? "ON" : "OFF"
                );

                telemetry.addData("Selected robot profile", "Robot");
                telemetry.addData("Pedro constants", "Constants");
                telemetry.addData("Pedro Hold", holdActive ? "ACTIVE (ON)" : "MANUAL (OFF)");
                telemetry.addData("Pose", pedroLocalizer.pose());
                if (holdActive) telemetry.addData("Hold target", holdPose);

                telemetry.addLine("--- OUTTAKE ---");

                telemetry.addData(
                        "Flywheel ready",
                        flywheelReady ? "YES" : "NO"
                );

                telemetry.addData(
                        "Ready tolerance",
                        "+/- %.0f RPM",
                        FLYWHEEL_READY_TOLERANCE_RPM
                );

                telemetry.addData(
                        "Target RPM",
                        "%.0f",
                        targetRPM
                );

                telemetry.addData(
                        "Commanded RPM",
                        "%.0f",
                        commandedRPM
                );

                telemetry.addData(
                        "Actual RPM",
                        "%.0f",
                        actualRPM
                );

                telemetry.addData(
                        "Actual SIGNED RPM",
                        "%.0f",
                        signedActualRPM
                );

                telemetry.addData(
                        "Signed RPM error",
                        "%.0f",
                        signedRPMError
                );

                telemetry.addData(
                        "Requested ticks/sec",
                        "%.1f",
                        requestedTicksPerSecond
                );

                telemetry.addData(
                        "Measured SIGNED ticks/sec",
                        "%.1f",
                        actualTicksPerSecond
                );

                telemetry.addData(
                        "Encoder position",
                        outtake.getCurrentPosition()
                );

                telemetry.addLine("--- CONFIGURATION ---");

                telemetry.addData(
                        "Motor mode",
                        outtake.getMode()
                );

                telemetry.addData(
                        "Motor direction",
                        outtake.getDirection()
                );

                telemetry.addData(
                        "Configured ticks/rev",
                        "%.2f",
                        outtake.getMotorType().getTicksPerRev()
                );

                telemetry.addData(
                        "Configured gearing",
                        "%.2f",
                        outtake.getMotorType().getGearing()
                );

                telemetry.addData(
                        "Configured maximum RPM",
                        "%.0f",
                        outtake.getMotorType().getMaxRPM()
                );

                telemetry.addData(
                        "Velocity PIDF",
                        outtake.getPIDFCoefficients(
                                DcMotor.RunMode.RUN_USING_ENCODER
                        )
                );

                telemetry.update();
                idle();
            }

        } finally {
            stopEverything();
        }
    }

    // ==========================================
    // STOP EVERYTHING
    // ==========================================

    private void configureManualDrive() {
        for (DcMotor motor : new DcMotor[]{leftFront, rightFront, leftRear, rightRear}) {
            motor.setPower(0.0);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
    }

    private void stopEverything() {
        leftFront.setPower(0.0);
        rightFront.setPower(0.0);
        leftRear.setPower(0.0);
        rightRear.setPower(0.0);

        intake.setPower(0.0);
        leftIntakeServo.setPower(0.0);
        rightIntakeServo.setPower(0.0);
        transfer.setPower(0.0);
        outtake.setVelocity(0.0);

        // Turn OFF all three LED headlights at init and stop.
        intakeLED.setPosition(LED_OFF);
        outtakeLED.setPosition(LED_OFF);
        transferLED.setPosition(LED_OFF);

        // Clear toggle states when stopping.
        intakeOn = false;
        transferOn = false;
        outtakeOn = false;
        holdActive = false;
        lastY = false;
    }
}