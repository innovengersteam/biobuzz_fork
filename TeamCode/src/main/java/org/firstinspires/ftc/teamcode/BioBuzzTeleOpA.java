package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import org.firstinspires.ftc.teamcode.pedro.AConstants;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "BioBuzz TeleOp A", group = "BioBuzz")
public class BioBuzzTeleOpA extends LinearOpMode {

    // ==========================================
    // HARDWARE
    // ==========================================

    // CONTROL HUB
    // Motor Port 0 = leftRear
    // Motor Port 1 = leftFront
    // Motor Port 2 = rightRear
    private DcMotor leftFront;
    private DcMotor rightRear;
    private DcMotor leftRear;

    // EXPANSION HUB
    // Motor Port 0 = rightFront
    // Motor Port 1 = outtake (encoder connected)
    // Motor Port 2 = intake (312 RPM, encoder not connected)
    private DcMotor intake;
    private DcMotorEx outtake;
    private DcMotor rightFront;

    // CONTROL HUB SERVO (AXON MAX MK2, continuous rotation mode)
    // Servo Port 1 = transfer
    private CRServo transfer;

    // Intake servos: use the configured hardware names on RobotA.
    private CRServo leftIntakeServo;
    private CRServo rightIntakeServo;

    // CONTROL HUB LED
    // Servo Port 2 = intakeLED (goBILDA RGB indicator, blue)
    private Servo intakeLED;

    // EXPANSION HUB LEDS
    // Servo Port 1 = transferLED (goBILDA RGB indicator, green)
    // Servo Port 3 = outtakeLED (goBILDA RGB indicator, red)
    private Servo outtakeLED;
    private Servo transferLED;

    // Control Hub I2C port 1 = odometry (Pinpoint V2).
    // Used by Pedro Hold and manual-drive localization.

    // ==========================================
    // SETTINGS
    // ==========================================

    private static final double DRIVE_SPEED = 0.75;
    private static final double INTAKE_POWER = 1.0;
    private static final double INTAKE_SERVO_POWER = 1.0;
    private static final double TRANSFER_POWER = -0.10;
    // Reverse jog: calibrate duration on the actual robot for 90 degrees.
    private static final double TRANSFER_REVERSE_POWER = -TRANSFER_POWER;
    private static final double TRANSFER_REVERSE_SECONDS = 0.25;
    // AXON MAX MK2 PWM endpoints in microseconds.
    // Transfer servo must be programmed in CR mode with
    // a neutral (stop) pulse of 1500 us.
    private static final double AXON_MIN_PWM = 500.0;
    private static final double AXON_MAX_PWM = 2500.0;

    // Change this direction if the transfer runs backward.
    private static final DcMotorSimple.Direction TRANSFER_DIRECTION =
            DcMotorSimple.Direction.REVERSE;
    // goBILDA RGB indicator (3118-0808-0002) color positions.
    // Explicitly use the REV servo PWM range of 600-2400 us.
    private static final double LED_MIN_PWM = 600.0;
    private static final double LED_MAX_PWM = 2400.0;
    private static final double LED_RED = 0.280;
    private static final double LED_GREEN = 0.500;
    private static final double LED_BLUE = 0.611;
    private static final double LED_OFF = 0.0;

    private static final double START_RPM = 2700.0;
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
    private boolean lastX = false;
    private double reverseUntil = 0.0;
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
        leftIntakeServo = hardwareMap.get(CRServo.class, "leftIntakeServo");
        rightIntakeServo = hardwareMap.get(CRServo.class, "rightIntakeServo");
        // PWM-controlled goBILDA RGB indicators, configured as Servo.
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
        // Initialize the AXON transfer servo with its full PWM range.
        // Keep the original software directions.
        configureAxonServo(transfer, TRANSFER_DIRECTION);
        // Match the opposing intake servo directions from the original robot.
        configureAxonServo(leftIntakeServo, DcMotorSimple.Direction.FORWARD);
        configureAxonServo(rightIntakeServo, DcMotorSimple.Direction.REVERSE);

        outtake.setDirection(OUTTAKE_DIRECTION);

        // Set each RGB indicator's PWM range independently of the AXON servo.
        configureRgbIndicator(intakeLED);
        configureRgbIndicator(outtakeLED);
        configureRgbIndicator(transferLED);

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
                DcMotor.ZeroPowerBehavior.BRAKE);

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
        pedroLocalizer = new PinpointLocalizer(hardwareMap, AConstants.localizerConfig);
        follower = AConstants.create(hardwareMap, pedroLocalizer);
        follower.setPose(Pose.zero());
        // Preserve the manual drivetrain setup after Pedro initialization.
        configureManualDrive();

        // ------------------------------------------
        // INITIAL TELEMETRY
        // ------------------------------------------

        telemetry.addLine("=== BIOBUZZ TELEOP A READY ===");
        telemetry.addLine("AXON MAX MK2: CR mode, 500-2500 us PWM");
        telemetry.addLine("Left stick = Drive / Strafe");
        telemetry.addLine("Right stick X = Turn");
        telemetry.addLine("LT = Toggle intake motor and both intake servos");
        telemetry.addLine("LB = Request / cancel transfer");
        telemetry.addLine("X = Reverse transfer approximately 90 degrees");
        telemetry.addLine("RT = Toggle outtake");
        telemetry.addLine("D-pad Up/Down = +/- 50 RPM");
        telemetry.addLine("Transfer waits for flywheel target speed.");
        telemetry.addLine("Outtake OFF clears transfer request.");
        telemetry.addLine("Outtake ON locks intake OFF.");
        telemetry.addLine("RGB: intake BLUE, transfer GREEN, outtake RED.");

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

        telemetry.addData("Selected robot profile", "Robot-A");
        telemetry.addData("Pedro constants", "AConstants");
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

                boolean x = gamepad1.x;

                boolean dpadUp =
                        gamepad1.dpad_up;

                boolean dpadDown =
                        gamepad1.dpad_down;

                // ==================================
                // TOGGLE MECHANISMS
                // ==================================

                // Process outtake first so it always has priority.
                if (rightTrigger && !lastRightTrigger) {
                    outtakeOn = !outtakeOn;
                }

                // INTAKE-OUTTAKE INTERLOCK (Intake is OFF while Outtake is ON)
                // Interlocked Outtake and Intake motors:
                // 1. Outtake is OFF, Intake can be toggled normally
                // 2. Intake is ON and outtake is turned ON, Intake automatically turns OFF
                // 3. Outtake is ON and left trigger is pressed, Intake remains OFF
                // 4. Outtake is turned OFF, Intake remains OFF until manually triggered
                // 5. Both triggers are pressed simultaneously to start both motors, Outtake takes priority
                // 6. Outtake is accelerating to target RPM, Intake remains OFF
                // Clear the intake state to prevent automatic restart.
                if (outtakeOn) {
                    intakeOn = false;
                } else if (leftTrigger && !lastLeftTrigger) {
                    intakeOn = !intakeOn;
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

                // X cancels forward feed and starts one timed reverse jog.
                // Reverse is a manual clearing action, independent of flywheel speed.
                double now = getRuntime();
                if (x && !lastX && now >= reverseUntil) {
                    transferOn = false;
                    reverseUntil = now + TRANSFER_REVERSE_SECONDS;
                }
                boolean transferReversing = now < reverseUntil;
                if (transferReversing) {
                    transferOn = false;
                }
                lastX = x;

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

                // Both intake servos follow the interlocked intake state.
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

                if (commandedRPM > 0.0) {
                    outtake.setVelocity(requestedTicksPerSecond);
                } else {
                    outtake.setPower(0.0);
                }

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
                        transferOn && flywheelReady && !transferReversing;

                transfer.setPower(
                        transferReversing ? TRANSFER_REVERSE_POWER
                                : transferRunning ? TRANSFER_POWER : 0.0);

                // ==================================
                // RGB INDICATOR LIGHTS
                // ==================================

                // Intake LED follows the intake motor command.
                intakeLED.setPosition(
                        intakeOn ? LED_BLUE : LED_OFF);

                // Outtake LED is ON while the outtake is
                // commanded to run at a positive RPM.
                //
                // Turning outtake OFF turns its LED OFF,
                // even while the flywheel brakes to a stop.
                boolean outtakeRunning =
                        commandedRPM > 0.0;

                outtakeLED.setPosition(
                        outtakeRunning ? LED_RED : LED_OFF);

                // Transfer LED follows the transfer motor
                // command, not the driver's pending request.
                //
                // Keep it OFF while waiting for flywheel speed.
                // Turn it OFF whenever transfer is paused.
                transferLED.setPosition(
                        (transferRunning || transferReversing) ? LED_GREEN : LED_OFF);

                // ==================================
                // TELEMETRY
                // ==================================

                telemetry.addLine("=== BIOBUZZ TELEOP A ===");

                telemetry.addData(
                        "Intake", outtakeOn ? "LOCKED OFF" : intakeOn ? "ON" : "OFF");
                telemetry.addData("Left Intake Servo",
                        outtakeOn ? "LOCKED OFF" : intakeOn ? "ON" : "OFF");
                telemetry.addData("Right Intake Servo",
                        outtakeOn ? "LOCKED OFF" : intakeOn ? "ON" : "OFF");

                telemetry.addData(
                        "Transfer",
                        transferReversing ? "REVERSING"
                                : transferRunning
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

                telemetry.addLine("--- RGB INDICATOR LIGHTS ---");

                telemetry.addData(
                        "Intake LED command",
                        intakeOn ? "BLUE" : "OFF"
                );

                telemetry.addData(
                        "Transfer LED command",
                        (transferRunning || transferReversing) ? "GREEN" : "OFF"
                );

                telemetry.addData(
                        "Outtake LED command",
                        outtakeRunning ? "RED" : "OFF"
                );

                telemetry.addData("Selected robot profile", "Robot-A");
                telemetry.addData("Pedro constants", "AConstants");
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
    // AXON SERVO CONFIGURATION
    // ==========================================

    private void configureAxonServo(CRServo servo,
                                    DcMotorSimple.Direction direction) {
        // REV Hub continuous-rotation servos support PwmControl.
        // Fail initialization if the configured hardware cannot
        // provide the required custom PWM range.
        servo.setPower(0.0);
        if (!(servo instanceof PwmControl)) {
            throw new IllegalStateException(
                    "AXON servo requires a PWM-capable servo controller");
        }
        ((PwmControl) servo).setPwmRange(
                new PwmControl.PwmRange(AXON_MIN_PWM, AXON_MAX_PWM));
        servo.setDirection(direction);
        servo.setPower(0.0);
    }

    // ==========================================
    // RGB INDICATOR CONFIGURATION
    // ==========================================

    private void configureRgbIndicator(Servo led) {
        if (!(led instanceof PwmControl)) {
            throw new IllegalStateException(
                    "RGB indicator requires a PWM-capable servo controller");
        }
        ((PwmControl) led).setPwmRange(
                new PwmControl.PwmRange(LED_MIN_PWM, LED_MAX_PWM));
        led.setDirection(Servo.Direction.FORWARD);
        led.scaleRange(0.0, 1.0);
        led.setPosition(LED_OFF);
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
        outtake.setPower(0.0);

        // Turn OFF all three RGB indicators at init and stop.
        intakeLED.setPosition(LED_OFF);
        outtakeLED.setPosition(LED_OFF);
        transferLED.setPosition(LED_OFF);

        reverseUntil = 0.0;
        lastX = false;
        // Clear toggle states when stopping.
        intakeOn = false;
        transferOn = false;
        outtakeOn = false;
        holdActive = false;
        lastY = false;
    }
}
