package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import org.firstinspires.ftc.teamcode.pedro.AConstants;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;


@Autonomous(name = "Shoot Collect Shoot Park A", group = "BioBuzz")
public class ShootCollectShootPark extends LinearOpMode {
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

    private static final double INTAKE_POWER = 1.0;
    private static final double INTAKE_SERVO_POWER = 1.0;
    private static final double TRANSFER_POWER = -0.10;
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

    private PinpointLocalizer pedroLocalizer;
    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final Pose shoot = poseFactory.of(59.5906, 10.0204, 90);
    private final Pose collectStart = poseFactory.of(59.5906, 10.0204, 90);
    private final Pose collect = poseFactory.of(9.0567, 11.2699, 83);
    private final Pose collectControl1 = poseFactory.of(44.5173, 29.92, 0);
    private final Pose toHiveStart = collect;
    private final Pose toHive = poseFactory.of(33.5675, 45.3547, 90);
    private final Pose toShootStart = poseFactory.of(33.5675, 45.3547, 90);
    private final Pose toShoot = poseFactory.of(34.5667, 126.4414, 90);
    private final Pose shootDirectionStart = poseFactory.of(34.5667, 126.4414, 90);
    private final Pose shootDirection = poseFactory.of(33.2161, 127.6145, 298);
    private final Pose toParkStart = poseFactory.of(33.2161, 127.6145, 298);
    private final Pose toPark = poseFactory.of(14.2465, 120.3021, 0);


    public Path toHive() { return Paths.line(toHiveStart, toHive).linear(toHiveStart, toHive); }
    public Path toShoot() { return Paths.line(toShootStart, toShoot).linear(toShootStart, toShoot); }
    public Path shootDirection() { return Paths.line(shootDirectionStart, shootDirection).linear(shootDirectionStart, shootDirection); }
    public Path toPark() { return Paths.line(toParkStart, toPark).linear(toParkStart, toPark); }

    private static final double SHOOT_SECONDS = 9.0;
    private static final double SECOND_SHOOT_SECONDS = 8.0;
    private static final double PARK_RESERVE_SECONDS = 3.0;
    private static final double COLLECT_SECONDS = 4.0;
    private static final double COLLECT_TIMEOUT = 9.0;
    private static final double AUTO_LIMIT = 29.5;
    private static final double PARK_HOLD_END = 28.0;
    private final ElapsedTime autoTimer = new ElapsedTime();

    @Override public void runOpMode() {
        try {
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
        follower.setPose(shoot);



        Path collectPath = Paths.curve(collectStart, collectControl1, collect).linear(collectStart, collect);
        Path hivePath = toHive();
        Path secondShootPath = toShoot();
        Path directionPath = shootDirection();
        Path parkPath = toPark();
        telemetry.addLine("Robot A: Shoot Collect Shoot Park ready");
        telemetry.addData("Start pose", shoot);
        telemetry.update();
        waitForStart();
        if (!opModeIsActive()) return;
        autoTimer.reset();
        follower.setPose(shoot);
        follower.update();
        // Shoot immediately at the starting pose; nine seconds includes spin-up.
        ElapsedTime shotTimer = new ElapsedTime();
        outtake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        outtake.setVelocity(START_RPM * OUTTAKE_TICKS_PER_REV / 60.0);
        outtakeLED.setPosition(LED_RED);
        shotTimer.reset();
        follower.hold(shoot);
        while (active() && shotTimer.seconds() < SHOOT_SECONDS) {
            follower.update();
            double rpm = outtake.getVelocity() * 60.0 / OUTTAKE_TICKS_PER_REV;
            boolean ready = Math.abs(rpm - START_RPM) <= FLYWHEEL_READY_TOLERANCE_RPM;
            boolean feed = ready && aligned(shoot);
            transfer.setPower(feed ? TRANSFER_POWER : 0.0);
            transferLED.setPosition(feed ? LED_GREEN : LED_OFF);
            telemetry.addData("RPM", rpm);
            telemetry.addData("Transfer", feed ? "ON" : "WAITING");
            report("Shooting");
        }
        stopMechanisms();
        if (!active()) return;
        setIntake(true);
        boolean collected = followPath(collectPath, collect, COLLECT_TIMEOUT, "Collect");
        if (!active()) return;
        if (collected) {
            // Hold the collection pose and keep all intake mechanisms running.
            follower.hold(collect);
            ElapsedTime collectTimer = new ElapsedTime();
            while (active() && collectTimer.seconds() < COLLECT_SECONDS) {
                follower.update();
                telemetry.addData("Collection seconds", collectTimer.seconds());
                Pose actual = pedroLocalizer.pose();
                telemetry.addData("Collection target", collect);
                telemetry.addData("Collection error (in)", Math.hypot(actual.x() - collect.x(), actual.y() - collect.y()));
                telemetry.addData("Collection heading error (deg)", Math.toDegrees(Math.atan2(Math.sin(actual.heading() - collect.heading()), Math.cos(actual.heading() - collect.heading()))));
                report("Collect pollen at target");
            }
        } else {
            report("Collection timeout: skip wait and proceed to hive");
        }
        setIntake(false);
        if (!active()) return;

        // If collection timed out, skip stationary collection and start
        // the next segment from the measured pose, as in the earlier strategy.
        Pose current = pedroLocalizer.pose();
        if (!collected) hivePath = Paths.line(current, toHive).linear(current, toHive);
        if (!followPath(hivePath, toHive, 9.0, "ToHive")) return;
        if (!followPath(secondShootPath, toShoot, 9.0, "ToShoot")) return;
        if (!followPath(directionPath, shootDirection, 5.0, "ShootDirection")) return;

        // Second shot: up to eight seconds, including spin-up.
        // Reserve time for parking rather than waiting past the deadline.
        shootAt(shootDirection, SECOND_SHOOT_SECONDS,
                AUTO_LIMIT - PARK_RESERVE_SECONDS, "Second shot");
        if (!active()) return;
        if (!followPath(parkPath, toPark, 12.0, "ToPark")) return;
        if (active() && autoTimer.seconds() < PARK_HOLD_END && aligned(toPark)) {
            follower.hold(toPark);
            while (active() && autoTimer.seconds() < PARK_HOLD_END) {
                follower.update();
                report("Final parking hold");
            }
        }
        report("Complete");
        } finally { stopEverything(); }
    }

    private void shootAt(Pose target, double seconds, double deadline, String stage) {
        stopMechanisms();
        if (!active() || autoTimer.seconds() >= deadline) return;
        try {
            outtake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            outtake.setVelocity(START_RPM * OUTTAKE_TICKS_PER_REV / 60.0);
            outtakeLED.setPosition(LED_RED);
            ElapsedTime timer = new ElapsedTime();
            follower.hold(target);
            while (active() && timer.seconds() < seconds && autoTimer.seconds() < deadline) {
                follower.update();
                double rpm = outtake.getVelocity() * 60.0 / OUTTAKE_TICKS_PER_REV;
                boolean ready = Math.abs(rpm - START_RPM) <= FLYWHEEL_READY_TOLERANCE_RPM;
                boolean feed = ready && aligned(target);
                transfer.setPower(feed ? TRANSFER_POWER : 0.0);
                transferLED.setPosition(feed ? LED_GREEN : LED_OFF);
                telemetry.addData("RPM", rpm);
                telemetry.addData("Transfer", feed ? "ON" : "WAITING");
                report(stage);
            }
        } finally { stopMechanisms(); }
    }

    private boolean active() { return opModeIsActive() && autoTimer.seconds() < AUTO_LIMIT; }

    private boolean aligned(Pose target) {
        Pose actual = pedroLocalizer.pose();
        double angle = actual.heading() - target.heading();
        return Math.hypot(actual.x()-target.x(), actual.y()-target.y()) <= 1.0
                && Math.abs(Math.atan2(Math.sin(angle), Math.cos(angle))) <= Math.toRadians(3);
    }

    private boolean followPath(Path path, Pose end, double timeout, String state) {
        if (!active()) return false;
        follower.follow(path);
        ElapsedTime timer = new ElapsedTime();
        while (active() && timer.seconds() < timeout) {
            follower.update();
            report(state);
            if (follower.atParametricEnd() && aligned(end)) return true;
        }
        report(state + " timeout or stop");
        return false;
    }

    private void report(String state) {
        telemetry.addData("State", state);
        telemetry.addData("Pose", pedroLocalizer.pose());
        telemetry.addData("Auto seconds", autoTimer.seconds());
        telemetry.update();
        idle();
    }

    private void setIntake(boolean on) {
        intake.setPower(on ? INTAKE_POWER : 0.0);
        leftIntakeServo.setPower(on ? INTAKE_SERVO_POWER : 0.0);
        rightIntakeServo.setPower(on ? INTAKE_SERVO_POWER : 0.0);
        intakeLED.setPosition(on ? LED_BLUE : LED_OFF);
    }

    private void stopMechanisms() {
        if (transfer != null) transfer.setPower(0);
        if (outtake != null) {
            outtake.setVelocity(0);
            outtake.setPower(0);
            outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            outtake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            outtake.setPower(0);
        }
        if (intake != null) intake.setPower(0);
        if (leftIntakeServo != null) leftIntakeServo.setPower(0);
        if (rightIntakeServo != null) rightIntakeServo.setPower(0);
        for (Servo led : new Servo[]{intakeLED, transferLED, outtakeLED})
            if (led != null) led.setPosition(LED_OFF);
    }

    private void stopEverything() {
        stopMechanisms();
        if (follower != null) follower.stop();
        for (DcMotor motor : new DcMotor[]{leftFront, rightFront, leftRear, rightRear})
            if (motor != null) motor.setPower(0);
    }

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

}
