package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.*;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.pedro.AConstants;

@Autonomous(name = "WaitShootPark - Robot A", group = "BioBuzz")
public class WaitShootPark extends LinearOpMode {
    // 1. Robot A settings from BioBuzzTeleOpA.
    private static final double WAIT_SECONDS = 12.0;
    private static final double SHOOT_SECONDS = 8.0; // Includes spin-up.
    private static final double END_SECONDS = 28.0;
    private static final double TARGET_RPM = 2700.0;
    private static final double RPM_TOLERANCE = 50.0;
    private static final double TICKS_PER_REV = 28.0;
    private static final double TRANSFER_POWER = -0.10;
    private static final double LED_OFF = 0.0, LED_RED = 0.280,
            LED_GREEN = 0.500, LED_BLUE = 0.611;
    private final ElapsedTime autoTimer = new ElapsedTime();
    private Follower follower;
    private DcMotor intake;
    private DcMotorEx outtake;
    private CRServo transfer, leftIntakeServo, rightIntakeServo;
    private Servo intakeLED, outtakeLED, transferLED;

    // 2. Exact Pedro Visualizer coordinates.
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final Pose start = poseFactory.of(118.3065, 10.2696, 90);
    private final Pose forward = poseFactory.of(118.2409, 14.5239, 90);
    private final Pose toShootStart = poseFactory.of(118.2409, 14.5239, 90);
    private final Pose toShoot = poseFactory.of(106.9746, 14.8421, 118);
    private final Pose toParkStart = poseFactory.of(106.9746, 14.8421, 118);
    private final Pose toPark = poseFactory.of(128.7678, 23.2732, 90);

    public Path forward() { return Paths.line(start, forward).linear(start, forward); }
    public Path toShoot() { return Paths.line(toShootStart, toShoot).linear(toShootStart, toShoot); }
    public Path toPark() { return Paths.line(toParkStart, toPark).linear(toParkStart, toPark); }

    // 3. Autonomous sequence. No gamepad controls are needed.
    @Override public void runOpMode() {
        follower = AConstants.create(hardwareMap);
        intake = hardwareMap.get(DcMotor.class, "intake");
        outtake = hardwareMap.get(DcMotorEx.class, "outtake");
        transfer = hardwareMap.get(CRServo.class, "transfer");
        leftIntakeServo = hardwareMap.get(CRServo.class, "leftIntakeServo");
        rightIntakeServo = hardwareMap.get(CRServo.class, "rightIntakeServo");
        intakeLED = hardwareMap.get(Servo.class, "intakeLED");
        outtakeLED = hardwareMap.get(Servo.class, "outtakeLED");
        transferLED = hardwareMap.get(Servo.class, "transferLED");
        try {
            configureHardware();
            stopMechanisms();
            follower.setPose(start);
            follower.update();
            telemetry.addLine("Robot A - WaitShootPark ready");
            telemetry.update();
            waitForStart();
            if (isStopRequested()) return;
            autoTimer.reset();

            // Step 1: Wait stationary for the alliance partner.
            while (active() && autoTimer.seconds() < WAIT_SECONDS) {
                follower.update();
                report("Waiting for alliance partner");
                idle();
            }
            // Step 2: Follow both approach segments in order.
            boolean atShootPose = runPath(forward(), forward, "Move forward")
                    && runPath(toShoot(), toShoot, "Move to shooting pose");

            // Step 3: Shoot stationary for eight seconds, including spin-up.
            // If the approach failed, skip the shot but still go park.
            if (atShootPose) {
                shoot();
            } else {
                report("Approach failed - skipping shot, going to park");
            }
            if (!active()) return;

            // Step 4: Park, with all mechanisms off. If the planned path
            // fails, retry once in a straight line from where we are.
            boolean parked = atShootPose
                    ? parkWithFallback(toPark(), toPark)
                    : parkWithFallback(null, toPark);

            // Step 5: Hold at the parking pose until the end of auto.
            // Even if parking was not confirmed, Hold keeps pulling
            // the robot toward the parking pose.
            if (active()) {
                follower.hold(toPark);
                while (active()) {
                    follower.update();
                    report(parked ? "Final parking hold"
                            : "Holding toward park (not confirmed)");
                    idle();
                }
            }
        } finally {
            try { stopMechanisms(); } finally { follower.stop(); }
        }
    }

    // 4. Robot A motor and servo configuration.
    private void configureHardware() {
        intake.setPower(0);
        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        outtake.setPower(0);
        MotorConfigurationType type = outtake.getMotorType().clone();
        type.setTicksPerRev(TICKS_PER_REV);
        type.setGearing(1.0);
        type.setMaxRPM(6000.0);
        outtake.setMotorType(type);
        outtake.setDirection(DcMotorSimple.Direction.FORWARD);
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        outtake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        configureAxon(transfer, DcMotorSimple.Direction.REVERSE);
        configureAxon(leftIntakeServo, DcMotorSimple.Direction.FORWARD);
        configureAxon(rightIntakeServo, DcMotorSimple.Direction.REVERSE);
        configureLED(intakeLED);
        configureLED(outtakeLED);
        configureLED(transferLED);
    }

    private void configureAxon(CRServo servo, DcMotorSimple.Direction direction) {
        servo.setPower(0);
        if (!(servo instanceof PwmControl)) throw new IllegalStateException("AXON requires PWM control");
        ((PwmControl) servo).setPwmRange(new PwmControl.PwmRange(500, 2500));
        servo.setDirection(direction);
        servo.setPower(0);
    }

    private void configureLED(Servo led) {
        if (!(led instanceof PwmControl)) throw new IllegalStateException("RGB LED requires PWM control");
        ((PwmControl) led).setPwmRange(new PwmControl.PwmRange(600, 2400));
        led.setDirection(Servo.Direction.FORWARD);
        led.scaleRange(0, 1);
        led.setPosition(LED_OFF);
    }

    // 5. Shooting interlocks and LED commands.
    private void shoot() {
        if (!active()) return;
        stopMechanisms(); // Intake and both intake servos remain OFF.
        ElapsedTime shotTimer = new ElapsedTime();
        try {
            // Restore velocity control after braking mode.
            outtake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            outtake.setVelocity(TARGET_RPM * TICKS_PER_REV / 60.0);
            outtakeLED.setPosition(LED_RED);
            // Hold the shooting pose with Pedro while shooting, like the
            // other Robot A strategies, so bumps cannot move the robot.
            follower.hold(toShoot);
            while (active() && shotTimer.seconds() < SHOOT_SECONDS) {
                boolean ready = Math.abs(actualRPM() - TARGET_RPM) <= RPM_TOLERANCE;
                transfer.setPower(ready ? TRANSFER_POWER : 0.0);
                transferLED.setPosition(ready ? LED_GREEN : LED_OFF);
                follower.update();
                report(ready ? "Shooting - transfer ON" : "Flywheel not ready - transfer OFF");
                idle();
            }
        } finally { stopMechanisms(); }
    }

    private double actualRPM() { return outtake.getVelocity() * 60.0 / TICKS_PER_REV; }
    private boolean active() { return opModeIsActive() && autoTimer.seconds() < END_SECONDS; }

    // 6. Path execution. Abort if a path ends away from its target.
    private boolean runPath(Path path, Pose target, String stage) {
        if (!active()) return false;
        follower.follow(path);
        while (active() && follower.following()) {
            follower.update();
            report(stage);
            idle();
        }
        boolean reached = active() && atPose(target);
        if (!reached) report(stage + " - endpoint not confirmed; stopping");
        return reached;
    }

    // Park using the planned path (if given). If it fails or there is no
    // planned path, retry once with a straight line from the measured pose.
    private boolean parkWithFallback(Path planned, Pose target) {
        if (planned != null && runPath(planned, target, "Move to parking pose")) return true;
        if (!active()) return false;
        follower.stop();
        follower.update();
        Pose current = follower.pose();
        Path direct = Paths.line(current, target).linear(current, target);
        return runPath(direct, target, "Fallback park (straight line)");
    }

    private boolean atPose(Pose target) {
        Pose current = follower.pose();
        double distance = Math.hypot(current.x() - target.x(), current.y() - target.y());
        double angle = current.heading() - target.heading();
        double degrees = Math.abs(Math.toDegrees(Math.atan2(Math.sin(angle), Math.cos(angle))));
        return distance <= 1.0 && degrees <= 5.0;
    }

    // 7. Stop all mechanisms and turn off all LEDs.
    private void stopMechanisms() {
        transfer.setPower(0);
        // Stop feeding first, then electrically brake without reverse power.
        outtake.setPower(0);
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        outtake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        outtake.setPower(0);
        intake.setPower(0);
        leftIntakeServo.setPower(0);
        rightIntakeServo.setPower(0);
        intakeLED.setPosition(LED_OFF);
        outtakeLED.setPosition(LED_OFF);
        transferLED.setPosition(LED_OFF);
    }

    private void report(String stage) {
        telemetry.addData("Robot", "Robot A");
        telemetry.addData("Stage", stage);
        telemetry.addData("Auto seconds", "%.2f", autoTimer.seconds());
        telemetry.addData("Seconds to cutoff", "%.2f", Math.max(0, END_SECONDS - autoTimer.seconds()));
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading degrees", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Target RPM", TARGET_RPM);
        telemetry.addData("Actual RPM", actualRPM());
        telemetry.addData("Transfer power", transfer.getPower());
        telemetry.update();
    }
}
