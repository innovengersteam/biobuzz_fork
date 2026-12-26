package org.firstinspires.ftc.teamcode;

import android.content.Context;
import android.content.SharedPreferences;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import org.firstinspires.ftc.teamcode.pedro.AConstants;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;
import com.qualcomm.robotcore.util.Range;

import java.util.List;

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
    private CRServo pusher;
    private final PusherPower pusherPower = new PusherPower();
    private GateControl gate;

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
    // Only forward power is adjustable. Keep the X clearing jog at its original speed.
    private static final double TRANSFER_REVERSE_POWER = 0.10;
    private static final double TRANSFER_REVERSE_SECONDS = 0.25;
    // AXON MAX MK2 PWM endpoints in microseconds.
    // Transfer servo must be programmed in CR mode with
    // a neutral (stop) pulse of 1500 us.
    private static final double AXON_MIN_PWM = 500.0;
    private static final double AXON_MAX_PWM = 2500.0;

    // Pedro Hold is cancelled as soon as any drive stick moves past
    // this amount, so the driver can never be "stuck" in Hold.
    private static final double HOLD_CANCEL_DEADBAND = 0.10;

    // Change this direction if the transfer runs backward.
    private static final DcMotorSimple.Direction TRANSFER_DIRECTION =
            DcMotorSimple.Direction.REVERSE;
    // Flip only this direction if the tubes move pollen away from the windmill.
    private static final DcMotorSimple.Direction PUSHER_DIRECTION =
            DcMotorSimple.Direction.REVERSE;

    // goBILDA RGB indicator (3118-0808-0002) color positions.
    // Explicitly use the REV servo PWM range of 600-2400 us.
    private static final double LED_MIN_PWM = 600.0;
    private static final double LED_MAX_PWM = 2400.0;
    private static final double LED_RED = 0.280;
    private static final double LED_GREEN = 0.500;
    private static final double LED_BLUE = 0.611;
    private static final double LED_OFF = 0.0;

    // 2400 and 2450 both scored 4/4 from the test spot (Dec 18). D-pad steps of 25 reach both.
    private static final double START_RPM = 2400.0;
    private static final double RPM_STEP = 25.0;
    private static final double MAX_RPM = 6000.0;

    // Require the tight band for every start and restart. Use the wider
    // band only while continuously feeding at the same target RPM.
    private static final double FEED_START_TOLERANCE_RPM = 100.0;
    private static final double FEED_RUN_TOLERANCE_RPM = 150.0;

    // Converted goBILDA 1:1 outtake motor
    private static final double OUTTAKE_TICKS_PER_REV = 28.0;
    private static final double OUTTAKE_GEAR_RATIO = 1.0;
    private static final double OUTTAKE_RATED_RPM = 6000.0;

    // Profile D only. Values are captured once on PLAY and reset on each new INIT.
    static final class Tuning {
        private int kpUnits = 100; // 0.0100 V/RPM: paddle test setting
        private int cutoff = 75;
        private boolean neutral;

        double kp() { return kpUnits / 10000.0; }
        int cutoff() { return cutoff; }

        void update(boolean up, boolean down, boolean horizontal, boolean lb) {
            if (!up && !down && !horizontal) {
                neutral = true;
                return;
            }
            if (neutral && !horizontal && up != down) {
                int delta = up ? 1 : -1;
                if (lb) cutoff = Math.max(75, Math.min(150, cutoff + delta * 25));
                else kpUnits = Math.max(30, Math.min(100, kpUnits + delta * 5));
            }
            neutral = false;
        }
    }

    // Profile D uses volts per RPM from Robot A's two-plate flywheel.
    // Read previously saved 40/46/52% measurements without running calibration.
    static final class Fit {
        private static final String PREFS = "BioBuzzTeleOpA_flywheel";
        private static final String KEY = "robotA_28t_1to1_2x82mm_40_46_52_v1";
        private static final double[] DUTY = {0.40, 0.46, 0.52};
        private static final double MAX_CAL_RPM = 3250;
        final double voltsPerRpm, referenceVolts;
        final String source;

        private Fit(double voltsPerRpm, double referenceVolts, String source) {
            this.voltsPerRpm = voltsPerRpm;
            this.referenceVolts = referenceVolts;
            this.source = source;
        }

        static Fit load(Context context) {
            try {
                SharedPreferences prefs = context.getSharedPreferences(PREFS, Context.MODE_PRIVATE);
                return fromSaved(prefs.getString(KEY, null));
            } catch (RuntimeException error) {
                return baseline("storage unavailable");
            }
        }

        private static Fit baseline(String reason) {
            return new Fit(0.002289, 11.99, "Built-in D (" + reason + ")");
        }

        static Fit fromSaved(String raw) {
            if (raw == null) return baseline("paddle test");
            Fit fit = decode(raw);
            return fit != null ? fit : baseline("invalid saved CAL");
        }

        // Validate the original duty/speed relationship, then fit applied volts vs RPM.
        private static Fit decode(String raw) {
            if (raw.length() > 256) return null;
            String[] fields = raw.split(",", -1);
            if (fields.length != 2 * DUTY.length) return null;
            double[] rpm = new double[DUTY.length];
            double xx = 0, xy = 0, xv = 0, totalV = 0;
            try {
                for (int j = 0; j < DUTY.length; j++) {
                    double r = Double.parseDouble(fields[2 * j]);
                    double v = Double.parseDouble(fields[2 * j + 1]);
                    if (!(r > 500 && r < MAX_CAL_RPM) || !Battery.valid(v)
                            || (j > 0 && r <= rpm[j - 1] + 50)) return null;
                    rpm[j] = r;
                    xx += r * r;
                    xy += r * DUTY[j];
                    xv += r * DUTY[j] * v;
                    totalV += v;
                }
            } catch (NumberFormatException error) {
                return null;
            }
            double slope = xy / xx;
            if (slope < 0.70 / OUTTAKE_RATED_RPM || slope > 1.40 / OUTTAKE_RATED_RPM) return null;
            for (int j = 0; j < DUTY.length; j++) {
                if (Math.abs(slope * rpm[j] - DUTY[j]) > 0.035) return null;
            }
            return new Fit(xv / xx, totalV / DUTY.length, "Saved CAL");
        }
    }

    static final class Battery {
        private final List<VoltageSensor> sensors;
        private double next;
        double volts = Double.NaN;

        Battery(List<VoltageSensor> sensors) { this.sensors = sensors; }
        static boolean valid(double value) { return value >= 8.0 && value <= 16.0; }

        void sample(double now) {
            if (now < next) return;
            next = now + 0.10;
            double lowest = Double.POSITIVE_INFINITY;
            for (VoltageSensor sensor : sensors) {
                double value = sensor.getVoltage();
                if (valid(value)) lowest = Math.min(lowest, value);
            }
            volts = valid(lowest) ? lowest : Double.NaN;
        }
    }

    // Profile D measures encoder speed and commands motor power in the Java loop.
    static final class VoltageLoop {
        static final double KI = 0.0010;    // volts / (RPM second)
        static final double I_ZONE = 125, I_LIMIT = 0.30, OVERSPEED_S = 0.30;
        final double kp;
        final int boostCutoff;
        private double coastStart = -1, coastRpm;

        VoltageLoop(Tuning tuning) {
            kp = tuning.kp();
            boostCutoff = tuning.cutoff();
        }

        private double previousTarget, previousTime, slowSince = -1, overSince = -1;
        double ff, proportional, integral, boost, power;
        String fault;

        private double trip(String why) {
            fault = why;
            ff = proportional = boost = integral = power = 0;
            return 0;
        }

        double update(double now, double target, double rpm, double volts, Fit fit) {
            double dt = now - previousTime;
            boolean changed = previousTarget != target;
            boolean stepDown = target < previousTarget &&
                    rpm <= Math.max(previousTarget + 500, previousTarget * 1.20);
            previousTime = now;
            previousTarget = target;
            if (target <= 0) {
                fault = null;
                slowSince = overSince = coastStart = -1;
                ff = proportional = integral = boost = power = 0;
                return 0;
            }
            if (fault != null) return 0;
            if (fit == null || !Battery.valid(volts)) return trip("Check calibration / battery");
            if (!(rpm >= -50 && rpm <= MAX_RPM * 1.20)) return trip("Check encoder");
            // Cut power immediately. Never gate the overspeed timer on previous power.
            // For an intentional reduction only, allow coast-down while speed is falling.
            // Repeated D-pad changes cannot extend an existing overspeed episode.
            if (rpm > Math.max(target + 500, target * 1.20)) {
                if (coastStart >= 0 && now - coastStart >= 1.5) return trip("Overspeed");
                if (overSince < 0) {
                    overSince = now;
                    coastStart = stepDown ? now : -1;
                    coastRpm = rpm;
                }
                ff = proportional = integral = boost = power = 0;
                if (now - overSince >= OVERSPEED_S) {
                    if (coastStart < 0 || coastRpm - rpm < 40) {
                        return trip("Overspeed");
                    }
                    coastRpm = rpm;
                    overSince = now;
                }
                return 0;
            }
            overSince = coastStart = -1;
            if (target >= 500 && rpm < 100) {
                if (slowSince < 0) slowSince = now;
                if (now - slowSince >= 0.55) return trip("Check encoder / stall");
            } else slowSince = -1;
            if (changed || dt <= 0 || dt > 0.10) {
                integral = 0;
                dt = 0;
            }
            double error = target - rpm;
            ff = target * fit.voltsPerRpm;
            proportional = kp * error;
            // Taper the additional spin-up voltage smoothly to zero at the selected deficit below target.
            boost = Math.max(0, Math.min(1, (error - boostCutoff) / 450)) * Math.max(0, volts - ff);
            double base = ff + proportional + boost;
            // Outside the zone, hold the integral so a shot dip does not erase the trim.
            if (Math.abs(error) <= I_ZONE) {
                double next = Math.max(-I_LIMIT, Math.min(I_LIMIT, integral + KI * error * dt));
                if ((base + next <= volts || error < 0) && (base + next >= 0 || error > 0)) {
                    integral = next;
                }
            }
            power = Math.max(0, Math.min(1, (base + integral) / volts));
            return power;
        }
    }

    // Monitor motion independently of the motor command. Require 150 ms near rest
    // for the stop timer and LED. This does not certify a complete physical stop.
    static final class CoastMonitor {
        private double quietSince = -1, lastSample = -1;
        private boolean moving;

        boolean update(double now, double rpm) {
            if (now - lastSample > 0.15 || now < lastSample) quietSince = -1;
            lastSample = now;
            if (!(Math.abs(rpm) <= 50)) {
                moving = true;
                quietSince = -1;
            } else if (moving) {
                if (quietSince < 0) quietSince = now;
                if (now - quietSince >= 0.15) moving = false;
            }
            return moving;
        }
    }

    // PLAY only. LT and RT latch independently, even during spin-up and braking.
    static final class TriggerControls {
        boolean intakeOn, outtakeOn;
        private boolean lastLeft, lastRight;
        private double stopStarted = -1;
        double stopSeconds = -1;

        TriggerControls(boolean left, boolean right) {
            lastLeft = left;
            lastRight = right;
        }

        void update(boolean left, boolean right, DcMotor motor, double now, boolean moving) {
            if (left && !lastLeft) intakeOn = !intakeOn;
            if (right && !lastRight) {
                outtakeOn = !outtakeOn;
                if (outtakeOn) {
                    // Preserve zero-duty behavior during normal flywheel regulation.
                    motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
                    stopStarted = -1;
                } else {
                    motor.setPower(0.0);
                    motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
                    stopStarted = moving ? now : -1;
                    stopSeconds = -1;
                }
            }
            lastLeft = left;
            lastRight = right;
            if (stopStarted >= 0 && !moving) {
                stopSeconds = now - stopStarted;
                stopStarted = -1;
            }
        }

        boolean braking() { return stopStarted >= 0; }
    }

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

    static final class TransferPower {
        static final int MIN_PERCENT = 10;
        static final int MAX_PERCENT = 100;
        private int percent = 70;
        private boolean armed;

        int percent() { return percent; }

        // Require a neutral D-pad in PLAY before the first tap and between adjustments.
        void update(boolean left, boolean right, boolean vertical) {
            if (!left && !right && !vertical) {
                armed = true;
                return;
            }
            if (armed && !vertical && left != right) {
                percent = Math.max(MIN_PERCENT, Math.min(MAX_PERCENT, percent + (right ? 1 : -1)));
            }
            armed = false;
        }

        double command(boolean running, boolean reversing) {
            if (reversing) return TRANSFER_REVERSE_POWER;
            // Preserve the forward sign used with the configured CR servo direction.
            return running ? -percent / 100.0 : 0.0;
        }
    }

    static final class PusherPower {
        static final int MIN_PERCENT = 10;
        static final int MAX_PERCENT = 100;
        static final int STEP = 5;
        private int percent = MAX_PERCENT;
        private boolean armed;

        int percent() { return percent; }

        // A/B select telemetry in INIT. Require both released in PLAY before each tap.
        void update(boolean decrease, boolean increase) {
            if (!decrease && !increase) {
                armed = true;
                return;
            }
            if (armed && decrease != increase) {
                int next = percent + (increase ? STEP : -STEP);
                percent = Math.max(MIN_PERCENT, Math.min(MAX_PERCENT, next));
            }
            armed = false;
        }

        // Negative is normal feed on this robot. FORWARD flips the pusher relative
        // to its previous REVERSE setup. Keep the shared stop and gentle X jog.
        double apply(CRServo transfer, CRServo pusher, double transferCommand) {
            double pusherCommand = transferCommand < 0 ? -percent / 100.0 : transferCommand;
            transfer.setPower(transferCommand);
            pusher.setPower(pusherCommand);
            return pusherCommand;
        }
    }

    // goBILDA positional servo. Angles are measured in the reversed direction.
    static final class GateControl {
        static final int TRAVEL_DEG = 300;
        static final int STEP_DEG = 10;
        static final int CLOSED_DEG = 90;
        static final int OPEN_DEG = 170;
        private final Servo servo;
        private int degrees = -1;
        private boolean feeding;
        private boolean armed;

        GateControl(Servo servo) {
            this.servo = servo;
            if (!(servo instanceof PwmControl)) {
                throw new IllegalStateException("Gate requires a PWM-capable servo controller");
            }
            ((PwmControl) servo).setPwmRange(new PwmControl.PwmRange(500, 2500));
            servo.setDirection(Servo.Direction.REVERSE);
            close();
        }

        private void moveTo(int target) {
            if (target == degrees) return;
            servo.setPosition((double) target / TRAVEL_DEG);
            degrees = target;
        }

        void close() {
            feeding = false;
            moveTo(CLOSED_DEG);
        }

        // A test adjustment lasts until the next feed transition. Reverse and faults override it.
        void update(boolean running, boolean forceClosed, boolean right, boolean left) {
            if (forceClosed) {
                close();
            } else if (running != feeding) {
                feeding = running;
                moveTo(running ? OPEN_DEG : CLOSED_DEG);
            } else if (armed && right != left) {
                // REVERSE makes a smaller angle turn the shaft to the right.
                int next = degrees + (right ? -STEP_DEG : STEP_DEG);
                moveTo(Math.max(0, Math.min(TRAVEL_DEG, next)));
            }
            armed = !right && !left;
        }

        String state() {
            if (degrees == CLOSED_DEG) return "CLOSED";
            if (degrees == OPEN_DEG) return "OPEN";
            return "MANUAL";
        }
    }

    static final class FeedInterlock {
        private double lastCommandedRPM;
        private boolean running;
        private boolean ready;
        private double toleranceRPM = FEED_START_TOLERANCE_RPM;

        boolean update(boolean requested, boolean reversing,
                       double commandedRPM, double measuredRPM) {
            boolean continuing = running && requested && !reversing
                    && commandedRPM == lastCommandedRPM;
            toleranceRPM = continuing ? FEED_RUN_TOLERANCE_RPM
                    : FEED_START_TOLERANCE_RPM;

            // Reject stopped and reverse rotation even at very low setpoints.
            ready = commandedRPM > 0.0 && measuredRPM > 0.0
                    && Math.abs(commandedRPM - measuredRPM) <= toleranceRPM;
            running = requested && !reversing && ready;
            lastCommandedRPM = commandedRPM;
            return running;
        }
    }

    // Passive timing only. The previous command owns the interval up to this sample.
    // Start a new trial on the next forward request. Cancel with LB to freeze results.
    static final class TransferTiming {
        private boolean requested, started, feeding;
        private double lastTime, lastError, waitStart;
        double initial, run, low, high, worst, minimum, maximum;
        int pauses;

        void update(double now, boolean request, boolean running,
                    double rpm, double error) {
            if (requested) {
                double dt = Math.max(0, now - lastTime);
                if (feeding) run += dt;
                else if (!started) initial += dt;
                else {
                    if (lastError > 0) low += dt;
                    else high += dt;
                    worst = Math.max(worst, now - waitStart);
                }
            }
            if (request && !requested) {
                started = false;
                initial = run = low = high = worst = 0;
                pauses = 0;
                minimum = Double.POSITIVE_INFINITY;
                maximum = Double.NEGATIVE_INFINITY;
            }
            if (request && feeding && !running) {
                ++pauses;
                waitStart = now;
            }
            if (request && running) started = true;
            if (request && started) {
                minimum = Math.min(minimum, rpm);
                maximum = Math.max(maximum, rpm);
            }
            requested = request;
            feeding = request && running;
            lastTime = now;
            lastError = error;
        }

        double minRpm() { return started ? minimum : 0; }
        double maxRpm() { return started ? maximum : 0; }
        double elapsed() { return initial + run + low + high; }
    }

    // Time the no-feed part of each spin-up or RPM change. Freeze results at first feed
    // or shutdown. A short pass through the window is not a settled flywheel.
    static final class SpinStats {
        static final double DWELL = 0.50;
        private double previousCommand, previousRpm, since, inBandSince;
        double goal, crossing, peak, stable, lastSample;
        boolean frozen;

        void update(double now, double target, double rpm, double band, boolean feeding) {
            boolean changed = target != previousCommand;
            boolean starting = previousCommand <= 0;
            previousCommand = target;
            if (target <= 0) {
                frozen = true;
                previousRpm = rpm;
                return;
            }
            if (changed) {
                goal = target;
                since = now;
                inBandSince = crossing = stable = -1;
                peak = 0;
                frozen = false;
                if (starting) previousRpm = 0;
            }
            if (frozen) {
                previousRpm = rpm;
                return;
            }
            peak = Math.max(peak, rpm);
            if (crossing < 0 && (rpm == goal || (previousRpm - goal) * (rpm - goal) < 0)) crossing = now - since;
            previousRpm = rpm;
            if (rpm > 0 && Math.abs(rpm - goal) <= band) {
                if (inBandSince < 0 || now - lastSample > 0.15) {
                    inBandSince = now;
                    stable = -1;
                }
                if (now - inBandSince >= DWELL) stable = inBandSince - since;
            } else {
                inBandSince = stable = -1;
            }
            lastSample = now;
            frozen = feeding;
        }

        double overshoot() { return goal > 0 ? Math.max(0, peak - goal) * 100.0 / goal : 0; }
    }

    // A recovery is an RPM event, not proof of a POLLEN exit. Learn a recent
    // near-target reference before feeding. Ignore low speed at initial pickup.
    static final class DipStats {
        static final double RECOVERED_BAND_RPM = 50;
        private static final double DROP_RPM = 75, BELOW_TARGET_RPM = 60;
        private static final double CONFIRM_S = 0.025, RECOVERY_S = 0.060;
        private double target, since, back = -1, previousSample = -1;
        private double reference, lastNear = -1, nearSince = -1, candidate = -1, minimum;
        private boolean requested, wasFeeding, armed;
        boolean pending, interrupted;
        int completed;
        final double[] seconds = new double[4];
        // Time of each detected shot dip, measured from the LB request.
        final double[] shotAt = new double[4];
        private double requestStart, firstFeed = -1, lastShot;
        private int confirmed;
        private final boolean[] recovered = new boolean[4];
        double latest, deepest;

        private void disarm() {
            armed = false;
            candidate = nearSince = back = -1;
        }

        void update(double now, double command, double rpm, double band,
                    boolean request, boolean feeding, boolean reversing) {
            boolean gap = previousSample >= 0 && now - previousSample > 0.15;
            boolean changed = command != target;
            boolean newRequest = request && !requested;
            previousSample = now;
            target = command;
            requested = request;
            if (command > 0 && (changed || newRequest)) {
                requestStart = now;
                firstFeed = -1;
                confirmed = 0;
                java.util.Arrays.fill(recovered, false);
                completed = 0;
                latest = deepest = 0;
                interrupted = pending = wasFeeding = false;
                candidate = back = -1;
            }
            if (gap && request && !newRequest && firstFeed >= 0) interrupted = true;
            if (feeding && firstFeed < 0) firstFeed = now;
            if (changed || gap || command <= 0 || reversing) {
                if (pending) interrupted = true;
                pending = wasFeeding = false;
                disarm();
                if (command <= 0 || reversing) return;
            }
            boolean near = rpm > 0 && Math.abs(command - rpm) <= band;
            if (pending) {
                minimum = Math.min(minimum, rpm);
                if (!near) back = -1;
                else {
                    if (back < 0) back = now;
                    if (now - back >= RECOVERY_S) {
                        latest = back - since;
                        deepest = reference - minimum;
                        if (confirmed > 0 && confirmed <= seconds.length) {
                            seconds[confirmed - 1] = latest;
                            recovered[confirmed - 1] = true;
                        }
                        completed++;
                        pending = false;
                        nearSince = back;
                        lastNear = now;
                        reference = rpm;
                        armed = true;
                        back = -1;
                    }
                }
            } else if (armed && ((wasFeeding && now - lastNear <= 0.15) || candidate >= 0)
                    && rpm < command - BELOW_TARGET_RPM && reference - rpm >= DROP_RPM) {
                // The interlock may already have paused transfer by the second sample.
                if (candidate < 0) {
                    candidate = now;
                    minimum = rpm;
                }
                minimum = Math.min(minimum, rpm);
                if (now - candidate >= CONFIRM_S) {
                    since = candidate;
                    lastShot = candidate - requestStart;
                    if (confirmed < shotAt.length) shotAt[confirmed] = lastShot;
                    confirmed++;
                    pending = true;
                    disarm();
                }
            } else {
                candidate = -1;
                if (near) {
                    lastNear = now;
                    if (nearSince < 0) {
                        nearSince = now;
                        reference = rpm;
                    } else reference += 0.25 * (rpm - reference);
                    armed = now - nearSince >= RECOVERY_S;
                } else if (!feeding || !armed || now - lastNear > 0.15) disarm();
            }
            wasFeeding = feeding;
        }

        // Shots seen so far, including one still recovering.
        int shots() { return confirmed; }

        double feedToFourth() {
            if (firstFeed < 0 || confirmed < 4) return -1;
            return shotAt[3] - (firstFeed - requestStart);
        }

        String shotTime(int i) {
            return i < Math.min(shots(), shotAt.length) ? formatSeconds(shotAt[i]) : "--";
        }

        // First to last detected shot, or -1 with fewer than two.
        double volley() {
            return shots() >= 2 ? lastShot - shotAt[0] : -1;
        }

        String reading(int i) {
            return i >= 0 && i < recovered.length && recovered[i] ? formatSeconds(seconds[i]) : "--";
        }
    }

    static final class LoopStats {
        private double previous = -1;
        double current, average, worst;
        void tick(double now) {
            if (previous >= 0) {
                current = 1000 * (now - previous);
                average = average == 0 ? current : average + 0.1 * (current - average);
                worst = Math.max(worst, current);
            }
            previous = now;
        }
    }

    private static String formatSeconds(double duration) {
        return duration < 0 ? "--" : String.format(java.util.Locale.US, "%.3f", duration);
    }

    private void showMeasurements(SpinStats spin, DipStats dips, LoopStats loop) {
        telemetry.addData("Loop ms now / avg / max", "%.1f / %.1f / %.1f",
                loop.current, loop.average, loop.worst);
        if (spin.goal > 0) {
            telemetry.addData("Startup RPM / peak / overshoot", "%.0f / %.0f / %.1f%%",
                    spin.goal, spin.peak, spin.overshoot());
            telemetry.addData("Target crossing / stable READY (s)", "%s / %s  %s",
                    formatSeconds(spin.crossing), formatSeconds(spin.stable),
                    spin.frozen ? "frozen" : "live");
        }
        telemetry.addData("Dip onsets 1-4 from LB (s)", "%s / %s / %s / %s",
                dips.shotTime(0), dips.shotTime(1), dips.shotTime(2), dips.shotTime(3));
        telemetry.addData("Dips / first-to-last (s)", "%d / %s", dips.shots(), formatSeconds(dips.volley()));
        telemetry.addData("First feed to dip 4 (s)", "%s%s", formatSeconds(dips.feedToFourth()),
                dips.interrupted ? " | INTERRUPTED - verify video" : "");
        telemetry.addData("Dip recovery 1-4 (s)", "%s / %s / %s / %s",
                dips.reading(0), dips.reading(1), dips.reading(2), dips.reading(3));
        telemetry.addData("Recoveries / last recovery / drop", "%d / %s s / %.0f RPM  %s",
                dips.completed, dips.completed == 0 ? "--" : formatSeconds(dips.latest),
                dips.deepest, dips.pending ? "recovering" : dips.interrupted ? "interrupted" : "");
    }

    private void showFit(Fit fit) {
        telemetry.addData("Calibration source", fit.source);
        telemetry.addData("Cal mV per RPM / reference battery", "%.3f / %.2f V",
                fit.voltsPerRpm * 1000, fit.referenceVolts);
    }

    private final TransferTiming timing = new TransferTiming();

    // This records the driver's transfer request.
    // Forward transfer also requires the flywheel interlock to be ready.
    private boolean transferOn = false;

    // Previous inputs for one action per press
    private boolean lastX = false;
    private double reverseUntil = 0.0;
    private boolean lastLeftBumper = false;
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
        pusher = hardwareMap.get(CRServo.class, "pusher");
        gate = new GateControl(hardwareMap.get(Servo.class, "gate"));
        leftIntakeServo = hardwareMap.get(CRServo.class, "leftIntakeServo");
        rightIntakeServo = hardwareMap.get(CRServo.class, "rightIntakeServo");
        // PWM-controlled goBILDA RGB indicators, configured as Servo.
        intakeLED = hardwareMap.get(Servo.class, "intakeLED");
        outtakeLED = hardwareMap.get(Servo.class, "outtakeLED");
        transferLED = hardwareMap.get(Servo.class, "transferLED");

        // ------------------------------------------
        // BULK READS
        // ------------------------------------------

        // Read all motor encoders/velocities from each hub in one
        // command per loop instead of one command per call.
        // MANUAL mode: the cache is cleared at the top of every loop.
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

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
        // Use the pusher's configured PWM range.
        pusher.setDirection(PUSHER_DIRECTION);
        pusher.setPower(0.0);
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

        // Keep FLOAT for INIT and normal control. RT OFF selects BRAKE.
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

        // Keep the hub in its standard mode until PLAY.
        outtake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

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

        final Fit fit = Fit.load(hardwareMap.appContext);
        boolean diagnostics = true;
        Tuning tuning = new Tuning();
        CoastMonitor coast = new CoastMonitor();
        TransferPower transferPower = new TransferPower();
        Battery battery = new Battery(hardwareMap.getAll(VoltageSensor.class));
        while (opModeInInit()) {
            if (gamepad1.a) diagnostics = true;
            else if (gamepad1.b) diagnostics = false;
            tuning.update(gamepad1.dpad_up, gamepad1.dpad_down,
                    gamepad1.dpad_left || gamepad1.dpad_right, gamepad1.left_bumper);
            for (LynxModule hub : hubs) hub.clearBulkCache();
            double initRpm = outtake.getVelocity() * 60.0 / OUTTAKE_TICKS_PER_REV;
            boolean moving = coast.update(getRuntime(), initRpm);
            outtakeLED.setPosition(moving ? LED_RED : LED_OFF);
            if (moving) telemetry.addData("COASTING", "%.0f RPM", initRpm);
            showInitTelemetry(diagnostics, fit, tuning);
            sleep(50);
        }
        if (isStopRequested()) return;
        // No INIT tuning input can change the RPM, feed request or jog at PLAY.
        final TriggerControls triggers = new TriggerControls(
                gamepad1.left_trigger > 0.5, gamepad1.right_trigger > 0.5);
        lastDpadUp = gamepad1.dpad_up;
        lastDpadDown = gamepad1.dpad_down;
        lastLeftBumper = gamepad1.left_bumper;
        lastX = gamepad1.x;

        try {
            if (isStopRequested()) return;
            try {
                outtake.setPower(0.0);
                outtake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            } catch (RuntimeException error) {
                stopEverything();
                while (opModeIsActive()) {
                    telemetry.addLine("BLOCKED - Profile D");
                    telemetry.addLine("Outtake setup failed. Motors disabled. Press STOP.");
                    telemetry.addData("Details", error.toString());
                    telemetry.update();
                    sleep(100);
                }
                return;
            }
            final VoltageLoop controller = new VoltageLoop(tuning);
            final FeedInterlock feedInterlock = new FeedInterlock();
            final SpinStats spin = new SpinStats();
            final DipStats dips = new DipStats();
            final LoopStats loop = new LoopStats();
            double nextTelemetry = 0;
            boolean faultLatched = false;
            while (opModeIsActive()) {

                double loopStart = getRuntime();
                loop.tick(loopStart);
                // Fresh bulk-read data for this loop.
                for (LynxModule hub : hubs) {
                    hub.clearBulkCache();
                }

                // ==================================
                // DRIVE
                // ==================================

                battery.sample(loopStart);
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

                transferPower.update(gamepad1.dpad_left, gamepad1.dpad_right, dpadUp || dpadDown);
                pusherPower.update(gamepad1.a, gamepad1.b);

                // ==================================
                // TOGGLE MECHANISMS
                // ==================================

                // One encoder read per loop, shared by the controller and all interlocks.
                double actualTicksPerSecond = outtake.getVelocity();
                double signedActualRPM = actualTicksPerSecond * 60.0 / OUTTAKE_TICKS_PER_REV;
                double sampleTime = getRuntime();
                boolean moving = coast.update(sampleTime, signedActualRPM);

                triggers.update(leftTrigger, rightTrigger, outtake, sampleTime, moving);
                boolean intakeOn = triggers.intakeOn;
                boolean outtakeOn = triggers.outtakeOn;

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
                lastLeftBumper = leftBumper;
                lastDpadUp = dpadUp;
                lastDpadDown = dpadDown;

                // ==================================
                // COMMAND MECHANISMS
                // ==================================

                intake.setPower(
                        intakeOn ? INTAKE_POWER : 0.0);

                // Both intake servos follow the LT toggle.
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

                // A fault requires RT OFF. Changing the setpoint to zero cannot clear it.
                double power = controller.fault != null && outtakeOn ? 0.0
                        : controller.update(sampleTime, commandedRPM,
                        signedActualRPM, battery.volts, fit);
                if (isStopRequested()) break;
                outtake.setPower(power);
                faultLatched = controller.fault != null;
                if (faultLatched) {
                    reverseUntil = 0;
                    transferReversing = false;
                    transferOn = false;
                    commandedRPM = 0;
                    requestedTicksPerSecond = 0;
                }

                double actualRPM =
                        Math.abs(signedActualRPM);

                double signedRPMError =
                        commandedRPM - signedActualRPM;

                // ==================================
                // TRANSFER SPEED INTERLOCK
                // ==================================

                boolean transferRunning = feedInterlock.update(
                        transferOn, transferReversing, commandedRPM, signedActualRPM);
                spin.update(sampleTime, commandedRPM, signedActualRPM, FEED_START_TOLERANCE_RPM, transferRunning);
                // Dips are diagnostic only. LB remains latched across any number of shots.
                dips.update(sampleTime, commandedRPM, signedActualRPM, DipStats.RECOVERED_BAND_RPM,
                        transferOn, transferRunning, transferReversing);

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

                // Any drive stick movement cancels Pedro Hold right away
                // and gives the drivetrain back to the driver this loop.
                boolean sticksMoved =
                        Math.abs(forward) > HOLD_CANCEL_DEADBAND
                                || Math.abs(strafe) > HOLD_CANCEL_DEADBAND
                                || Math.abs(turn) > HOLD_CANCEL_DEADBAND;
                if (holdActive && sticksMoved) {
                    holdActive = false;
                    configureManualDrive();
                }

                if (holdActive) {
                    follower.update();
                } else {
                    leftFront.setPower(lf / max * DRIVE_SPEED);
                    rightFront.setPower(rf / max * DRIVE_SPEED);
                    leftRear.setPower(lr / max * DRIVE_SPEED);
                    rightRear.setPower(rr / max * DRIVE_SPEED);
                }

                // Manual reverse still takes priority over forward feed.
                double transferCommand = transferPower.command(transferRunning, transferReversing);
                gate.update(transferRunning, transferReversing || faultLatched, gamepad2.x, gamepad2.y);
                double pusherCommand = pusherPower.apply(transfer, pusher, transferCommand);

                timing.update(getRuntime(), transferOn, transferRunning,
                        signedActualRPM, signedRPMError);

                // ==================================
                // RGB INDICATOR LIGHTS
                // ==================================

                // Intake LED follows the intake motor command.
                intakeLED.setPosition(
                        intakeOn ? LED_BLUE : LED_OFF);

                boolean outtakeRunning = commandedRPM > 0.0;
                boolean slowing = !outtakeRunning && moving;
                boolean red = outtakeRunning || slowing || faultLatched;
                outtakeLED.setPosition(red ? LED_RED : LED_OFF);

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

                // Control, timing and interlocks run every loop, even between display refreshes.
                if (sampleTime < nextTelemetry) {
                    idle();
                    continue;
                }
                nextTelemetry = sampleTime + 0.10;
                if (faultLatched) telemetry.addData("Outtake fault (RT off to reset)", controller.fault);
                telemetry.addData("Profile / battery", "D  Java voltage control | %.2f V", battery.volts);
                telemetry.addData("D Kp / boost cutoff", "%.4f / %d RPM below target",
                        controller.kp, controller.boostCutoff);
                String wheelState = faultLatched ? "FAULT" : triggers.braking() ? "BRAKING"
                        : slowing ? "COASTING" : outtakeRunning ? "ON" : "OFF";
                // Short match telemetry: only what the driver needs.
                telemetry.addData("Pedro Hold", holdActive ? "ACTIVE (ON)" : "MANUAL (OFF)");
                telemetry.addData("Flywheel", "%.0f / %.0f RPM  %s",
                        actualRPM, targetRPM,
                        outtakeRunning ? (feedInterlock.ready ? "READY" : "SPINNING UP") : wheelState);
                telemetry.addData("Transfer + pusher",
                        transferReversing ? "REVERSING" : transferRunning ? "RUNNING"
                                : transferOn ? "WAITING FOR SPEED" : "OFF");
                telemetry.addData("Intake", intakeOn ? "ON" : "OFF");
                telemetry.addData("Gate target", "%s | %d deg | GP2 X right / Y left",
                        gate.state(), gate.degrees);

                telemetry.addData("Transfer power", "Set %d%% | command %+.2f | D-pad L/R",
                        transferPower.percent(), transferCommand);
                telemetry.addData("Pusher power", "Set %d%% | command %+.2f | A -%d / B +%d",
                        pusherPower.percent(), pusherCommand, PusherPower.STEP, PusherPower.STEP);

                // FULL by default for paddle tests. Press B during INIT for short telemetry.
                if (diagnostics) {
                    telemetry.addData("Java FF / P / I / boost (V)", "%.2f / %.2f / %.2f / %.2f",
                            controller.ff, controller.proportional, controller.integral, controller.boost);
                    telemetry.addData("Outtake duty", "%.1f%%", 100 * controller.power);
                    telemetry.addData("RT OFF to <=50 RPM for 150 ms (s)",
                            triggers.braking() ? "BRAKING" : formatSeconds(triggers.stopSeconds));
                    showMeasurements(spin, dips, loop);
                    telemetry.addData("Feed command / initial wait", "%.3f s / %.3f s",
                            timing.run, timing.initial);
                    telemetry.addData("Paused low / high RPM", "%.3f s / %.3f s",
                            timing.low, timing.high);
                    telemetry.addData("Pauses / longest / min RPM", "%d / %.3f s / %.0f",
                            timing.pauses, timing.worst, timing.minRpm());
                    telemetry.addData("Peak RPM / request time", "%.0f / %.3f s",
                            timing.maxRpm(), timing.elapsed());

                    telemetry.addData(
                            "Intake", intakeOn ? "ON" : "OFF");
                    telemetry.addData("Left Intake Servo",
                            intakeOn ? "ON" : "OFF");
                    telemetry.addData("Right Intake Servo",
                            intakeOn ? "ON" : "OFF");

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

                    telemetry.addData("Outtake", wheelState);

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
                            red ? "RED" : "OFF"
                    );

                    telemetry.addData("Selected robot profile", "Robot-A");
                    telemetry.addData("Pedro constants", "AConstants");
                    telemetry.addData("Pedro Hold", holdActive ? "ACTIVE (ON)" : "MANUAL (OFF)");
                    telemetry.addData("Pose", pedroLocalizer.pose());
                    if (holdActive) telemetry.addData("Hold target", holdPose);

                    telemetry.addLine("--- OUTTAKE ---");

                    telemetry.addData(
                            "Flywheel ready",
                            feedInterlock.ready ? "YES" : "NO"
                    );

                    telemetry.addData(
                            "Tolerance used this loop",
                            "+/- %.0f RPM",
                            feedInterlock.toleranceRPM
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

                    showFit(fit);
                }

                telemetry.update();
                idle();
            }

        } finally {
            stopEverything();
            outtake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
    }

    private void showInitTelemetry(boolean diagnostics, Fit fit, Tuning tuning) {
        telemetry.addLine("=== BIOBUZZ TELEOP A / INIT ===");
        telemetry.addLine("Profile D - Java voltage control");
        telemetry.addData("INIT telemetry (A full / B short)", diagnostics ? "FULL" : "SHORT");
        telemetry.addData("D Kp / boost cutoff", "%.4f / %d RPM below target",
                tuning.kp(), tuning.cutoff());
        telemetry.addLine("D INIT: Up/Down = Kp +/-0.0005. Hold LB + Up/Down = cutoff +/-25 RPM.");
        showFit(fit);
        telemetry.addData("Java P / I / I limit", "%.4f / %.4f / %.2f V",
                tuning.kp(), VoltageLoop.KI, VoltageLoop.I_LIMIT);
        telemetry.addData("PLAY transfer", "D-pad LEFT -1%% / RIGHT +1%% (%d-%d%%, starts at %d%%)",
                TransferPower.MIN_PERCENT, TransferPower.MAX_PERCENT, TransferPower.MIN_PERCENT);
        telemetry.addData("PLAY pusher", "A -%d%% / B +%d%% (%d-%d%%, starts at %d%%)",
                PusherPower.STEP, PusherPower.STEP, PusherPower.MIN_PERCENT,
                PusherPower.MAX_PERCENT, PusherPower.MAX_PERCENT);
        telemetry.addLine("AXON MAX MK2: CR mode, 500-2500 us PWM");
        telemetry.addData("Gate", "CLOSED %d deg | OPEN %d deg during forward feed",
                GateControl.CLOSED_DEG, GateControl.OPEN_DEG);
        telemetry.addData("GP2 gate test", "X right / Y left by %d deg until feed starts or stops",
                GateControl.STEP_DEG);
        telemetry.addLine("Left stick = Drive / Strafe");
        telemetry.addLine("Right stick X = Turn");
        telemetry.addLine("LT = Toggle intake motor and both intake servos");
        telemetry.addLine("LB = Toggle transfer + pusher (no shot limit)");
        telemetry.addLine("X = Reverse transfer and pusher briefly");
        telemetry.addLine("RT = Toggle outtake (brakes when switched off)");
        telemetry.addLine("PLAY D-pad Up/Down = +/- 25 RPM");
        telemetry.addLine("Transfer and pusher wait for flywheel target speed.");
        telemetry.addLine("Outtake OFF clears transfer request.");
        telemetry.addLine("LT works independently during shooting and braking.");
        telemetry.addLine("RGB: intake BLUE, transfer GREEN, outtake/motion/fault RED.");

        telemetry.addData(
                "Starting target RPM", "%.0f", targetRPM);

        telemetry.addData(
                "Start or resume / keep feeding",
                "+/- %.0f / +/- %.0f RPM",
                FEED_START_TOLERANCE_RPM, FEED_RUN_TOLERANCE_RPM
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
        pusherPower.apply(transfer, pusher, 0.0);
        outtake.setPower(0.0);
        gate.close();

        // Turn OFF all three RGB indicators at init and stop.
        intakeLED.setPosition(LED_OFF);
        outtakeLED.setPosition(LED_OFF);
        transferLED.setPosition(LED_OFF);

        reverseUntil = 0.0;
        lastX = false;
        // Clear toggle states when stopping.
        transferOn = false;
        holdActive = false;
        lastY = false;
    }
}
