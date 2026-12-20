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
import com.qualcomm.robotcore.hardware.MotorControlAlgorithm;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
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
    // goBILDA RGB indicator (3118-0808-0002) color positions.
    // Explicitly use the REV servo PWM range of 600-2400 us.
    private static final double LED_MIN_PWM = 600.0;
    private static final double LED_MAX_PWM = 2400.0;
    private static final double LED_RED = 0.280;
    private static final double LED_GREEN = 0.500;
    private static final double LED_BLUE = 0.611;
    private static final double LED_OFF = 0.0;

    // 2400 and 2450 both scored 4/4 from the test spot (Dec 18). D-pad steps of 50 reach both.
    private static final double START_RPM = 2400.0;
    private static final double RPM_STEP = 50.0;
    private static final double MAX_RPM = 6000.0;

    // Require the tight band for every start and restart. Use the wider
    // band only while continuously feeding at the same target RPM.
    private static final double FEED_START_TOLERANCE_RPM = 50.0;
    private static final double FEED_RUN_TOLERANCE_RPM = 150.0;

    // End the transfer request automatically once this many shot dips are detected,
    // Confirmation lags dip onset. An RPM dip does not prove a launch. Set to 0 to disable.
    private static final int AUTO_STOP_SHOTS = 4;

    // Converted goBILDA 1:1 outtake motor
    private static final double OUTTAKE_TICKS_PER_REV = 28.0;
    private static final double OUTTAKE_GEAR_RATIO = 1.0;
    private static final double OUTTAKE_RATED_RPM = 6000.0;

    // Hub PIDF profiles. Choose a profile during INIT. Gains are fixed during PLAY.
    // Estimate F from 6000 RPM and 28 ticks/rev (2800 ticks/s). This is a starting
    // estimate only. The loaded speed and battery voltage will affect the result.
    private static final double TRIAL_P = 14.0;
    private static final double TRIAL_I = 1.0;
    private static final double TRIAL_D = 0.0;
    private static final double TRIAL_F =
            32767.0 / (OUTTAKE_RATED_RPM * OUTTAKE_TICKS_PER_REV / 60.0);

    // All selections are latched at PLAY. Never change the velocity loop while spinning.
    enum Profile {
        A("A  Hub PIDF (original)", 50),
        B("B  Hub PIDF (I = 0)", 50),
        C("C  Hub calibrated F", 100),
        D("D  Java voltage control", 100),
        LEGACY("Legacy PID", 50),
        CAL("CAL  Empty outtake only", 0);

        final String label;
        final double startBand;

        Profile(String label, double startBand) {
            this.label = label;
            this.startBand = startBand;
        }

        boolean needsFit() { return this == C || this == D; }
        boolean usesHub() { return this != D && this != CAL; }
    }

    // Profile D only. Values are captured once on PLAY and reset on each new INIT.
    static final class Tuning {
        private int kpUnits = 100; // 0.0100 V/RPM: paddle test setting
        private int cutoff = 75;
        private boolean neutral;

        double kp() { return kpUnits / 10000.0; }
        int cutoff() { return cutoff; }

        void update(Profile profile, boolean up, boolean down, boolean horizontal, boolean lb) {
            if (!up && !down && !horizontal) {
                neutral = true;
                return;
            }
            if (neutral && profile == Profile.D && !horizontal && up != down) {
                int delta = up ? 1 : -1;
                if (lb) cutoff = Math.max(75, Math.min(150, cutoff + delta * 25));
                else kpUnits = Math.max(30, Math.min(100, kpUnits + delta * 5));
            }
            neutral = false;
        }
    }

    static final class InitMenu {
        Profile choice = Profile.D;
        boolean full = true;
        private boolean lastRB;

        void update(boolean left, boolean right, boolean rb, boolean x, boolean a, boolean b) {
            if (left) choice = Profile.LEGACY;
            else if (right) choice = Profile.A;
            else if (x) choice = Profile.CAL;
            else if (rb && !lastRB) {
                switch (choice) {
                    case A: choice = Profile.B; break;
                    case B: choice = Profile.C; break;
                    case C: choice = Profile.D; break;
                    default: choice = Profile.A;
                }
            }
            lastRB = rb;
            if (a) full = true;
            else if (b) full = false;
        }
    }

    // Robot A, 28 ticks/rev, 1:1, two 82 mm steel plates. IMG_0040 showed
    // 13.412 / 2.289 mV per RPM / 11.99 V (rounded Driver Station values).
    // D uses only voltsPerRpm here. VoltageLoop still reads live battery voltage.
    // Run empty-wheel CAL if the flywheel, motor, gearing or encoder changes.
    static final class CalibrationStore {
        static final Fit BASELINE_D = new Fit(13.412, 0.002289, 11.99);
        private static final String PREFS = "BioBuzzTeleOpA_flywheel";
        // Change this key when the mechanical setup or calibration method changes.
        private static final String KEY = "robotA_28t_1to1_2x82mm_40_46_52_v1";
        private final SharedPreferences prefs;
        final Fit saved;
        final String source;

        static CalibrationStore open(Context context) {
            SharedPreferences prefs;
            try {
                prefs = context.getSharedPreferences(PREFS, Context.MODE_PRIVATE);
            } catch (RuntimeException error) {
                prefs = null;
            }
            return new CalibrationStore(prefs);
        }

        CalibrationStore(SharedPreferences prefs) {
            this.prefs = prefs;
            String raw = null;
            boolean readFailed = prefs == null;
            if (prefs != null) {
                try {
                    raw = prefs.getString(KEY, null);
                } catch (RuntimeException error) {
                    readFailed = true;
                }
            }
            saved = decode(raw);
            source = saved != null ? "Saved CAL"
                    : readFailed ? "Built-in D (storage unavailable)"
                    : raw != null ? "Built-in D (invalid saved CAL)"
                    : "Built-in D (paddle test)";
        }

        Fit forProfile(Profile profile) {
            // C continues to require a real hub calibration.
            return profile == Profile.D && saved == null ? BASELINE_D : saved;
        }

        // Recompute the fit using the same validation as a live CAL.
        static Fit decode(String raw) {
            if (raw == null || raw.length() > 256) return null;
            String[] fields = raw.split(",", -1);
            int n = Calibration.DUTY.length;
            if (fields.length != 2 * n) return null;
            double[] rpm = new double[n], volts = new double[n];
            try {
                for (int i = 0; i < n; i++) {
                    rpm[i] = Double.parseDouble(fields[2 * i]);
                    volts[i] = Double.parseDouble(fields[2 * i + 1]);
                }
            } catch (NumberFormatException error) {
                return null;
            }
            return Fit.estimate(rpm, volts);
        }

        // Called once, with motor power already zero. An incomplete or failed
        // calibration must never overwrite the previous good measurements.
        boolean save(Calibration cal) {
            if (prefs == null || cal.active || cal.result == null
                    || cal.stage != Calibration.DUTY.length) return false;
            StringBuilder data = new StringBuilder();
            for (int i = 0; i < cal.stage; i++) {
                if (i > 0) data.append(',');
                data.append(cal.rpm[i]).append(',').append(cal.volts[i]);
            }
            String raw = data.toString();
            if (decode(raw) == null) return false;
            try {
                return prefs.edit().putString(KEY, raw).commit();
            } catch (RuntimeException error) {
                return false;
            }
        }
    }

    static final class Fit {
        final double hubF, voltsPerRpm, referenceVolts;
        Fit(double hubF, double voltsPerRpm, double referenceVolts) {
            this.hubF = hubF;
            this.voltsPerRpm = voltsPerRpm;
            this.referenceVolts = referenceVolts;
        }

        // Least-squares slope through the origin over the three measured speeds.
        // C models duty vs ticks/s. D models applied volts vs RPM, independent of battery.
        static Fit estimate(double[] rpm, double[] voltage) {
            double xx = 0, xy = 0, xv = 0, totalV = 0;
            for (int j = 0; j < Calibration.DUTY.length; j++) {
                double r = rpm[j];
                double v = voltage[j];
                if (!(r > 500 && r < Calibration.MAX_CAL_RPM) || !Battery.valid(v)
                        || (j > 0 && r <= rpm[j - 1] + 50)) return null;
                xx += r * r;
                xy += r * Calibration.DUTY[j];
                xv += r * Calibration.DUTY[j] * v;
                totalV += v;
            }
            double slope = xy / xx;
            double f = slope * 32767.0 * 60.0 / OUTTAKE_TICKS_PER_REV;
            if (f < TRIAL_F * 0.70 || f > TRIAL_F * 1.40) return null;
            for (int j = 0; j < Calibration.DUTY.length; j++) {
                if (Math.abs(slope * rpm[j] - Calibration.DUTY[j]) > 0.035) return null;
            }
            return new Fit(f, xv / xx, totalV / Calibration.DUTY.length);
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

    // No-load characterization. Only explicit RT starts the sequence, never INIT.
    // The weighted flywheel takes several seconds to settle at each duty, so a point is
    // accepted only after two consecutive 0.5 s averages agree within MAX_DRIFT_RPM.
    static final class Calibration {
        static final double[] DUTY = {0.40, 0.46, 0.52};
        static final double MAX_CAL_RPM = 3250, MAX_SPREAD_RPM = 130;
        static final double SETTLE_S = 3.0, HALF_S = 0.5, MAX_DRIFT_RPM = 15, TIMEOUT_S = 12.0;
        final double[] rpm = new double[DUTY.length], volts = new double[DUTY.length];
        int stage;
        double since, halfStart, sumA, voltsA, sumB, voltsB;
        int countA, countB;
        double lowA, highA, lowB, highB, previousSample;
        boolean haveA, active;
        String status = "Release RT, then tap RT to start";
        Fit result;

        void begin(double now) {
            stage = 0;
            result = null;
            active = true;
            status = "Running. RT cancels";
            since = now;
            resetWindow();
        }

        private void resetWindow() {
            halfStart = -1;
            lowA = lowB = Double.POSITIVE_INFINITY;
            highA = highB = Double.NEGATIVE_INFINITY;
            sumA = voltsA = sumB = voltsB = 0;
            countA = countB = 0;
            haveA = false;
        }

        double stop(String message) {
            status = message;
            active = false;
            return 0;
        }

        double step(double now, double speed, double voltage) {
            if (!active) return 0;
            if (!Battery.valid(voltage)) return stop("Check battery voltage sensor");
            if (!(speed >= 0 && speed < MAX_CAL_RPM)) return stop("Check speed / encoder direction");
            if (now - since > 0.65 && speed < 300) return stop("Check motor / encoder");
            if (now - since > TIMEOUT_S) return stop("Speed did not settle");
            if (now - since < SETTLE_S) return DUTY[stage];
            if (now - previousSample > 0.15) resetWindow();
            previousSample = now;
            if (halfStart < 0) halfStart = now;
            lowB = Math.min(lowB, speed);
            highB = Math.max(highB, speed);
            sumB += speed;
            voltsB += voltage;
            countB++;
            if (now - halfStart < HALF_S || countB < 5) return DUTY[stage];
            // Check both mean drift and the full range over the combined second.
            if (haveA && Math.abs(sumB / countB - sumA / countA) <= MAX_DRIFT_RPM
                    && Math.max(highA, highB) - Math.min(lowA, lowB) <= MAX_SPREAD_RPM) {
                rpm[stage] = (sumA + sumB) / (countA + countB);
                volts[stage] = (voltsA + voltsB) / (countA + countB);
                stage++;
                if (stage == DUTY.length) {
                    result = Fit.estimate(rpm, volts);
                    return stop(result == null ? "Invalid fit. Check readings" : "CAL complete");
                }
                since = now;
                resetWindow();
                return DUTY[stage];
            }
            // Still drifting: slide the window forward by one half.
            sumA = sumB;
            voltsA = voltsB;
            countA = countB;
            lowA = lowB;
            highA = highB;
            lowB = Double.POSITIVE_INFINITY;
            highB = Double.NEGATIVE_INFINITY;
            haveA = true;
            sumB = voltsB = 0;
            countB = 0;
            halfStart = now;
            return DUTY[stage];
        }
    }

    // D runs one controller in volts. It never sends setVelocity to the hub.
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
    // before unlocking the intake. The LED does not certify a complete physical stop.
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

    static final class WheelProfile {
        private PIDFCoefficients original;
        private boolean rawMode;

        // One instance per PLAY. CAL and D measure velocity but command raw power.
        PIDFCoefficients start(DcMotorEx motor, Profile profile, Fit fit) {
            motor.setPower(0.0);
            if (!profile.usesHub()) {
                rawMode = true;
                motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                return null;
            }
            // Save the pre-PLAY state for STOP. A PIDF snapshot of (0,0,0,0)
            // can be restored at zero power. It is never used to run the wheel.
            PIDFCoefficients saved = motor.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
            if (saved == null || saved.algorithm == null
                    || saved.algorithm == MotorControlAlgorithm.Unknown
                    || !finite(saved.p) || !finite(saved.i) || !finite(saved.d) || !finite(saved.f)) {
                throw new IllegalStateException("Invalid original velocity gains: " + saved);
            }
            original = saved;
            // PLAY remains blocked unless the selected gains read back correctly.
            return apply(motor, profile, fit);
        }

        private static boolean finite(double value) {
            return !Double.isNaN(value) && !Double.isInfinite(value);
        }

        // Called after stopEverything(), including when gain verification failed.
        void restore(DcMotorEx motor) {
            if (rawMode) motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            if (original != null) {
                motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, original);
            }
        }

        @SuppressWarnings("deprecation")
        static PIDFCoefficients gains(Profile profile, Fit fit) {
            if (profile == Profile.LEGACY) {
                return new PIDFCoefficients(10.0, 3.0, 0.0, 0.0, MotorControlAlgorithm.LegacyPID);
            }
            if (!profile.usesHub() || (profile.needsFit() && fit == null)) {
                throw new IllegalArgumentException("Select a calibrated hub profile");
            }
            return new PIDFCoefficients(TRIAL_P, profile == Profile.A ? TRIAL_I : 0.0,
                    TRIAL_D, profile == Profile.C ? fit.hubF : TRIAL_F, MotorControlAlgorithm.PIDF);
        }

        static boolean matches(PIDFCoefficients expected, PIDFCoefficients actual) {
            // Allow for the hub's fixed-point coefficient rounding.
            return actual != null && expected.algorithm == actual.algorithm
                    && Math.abs(expected.p - actual.p) < 0.001
                    && Math.abs(expected.i - actual.i) < 0.001
                    && Math.abs(expected.d - actual.d) < 0.001
                    && Math.abs(expected.f - actual.f) < 0.001;
        }

        static PIDFCoefficients apply(DcMotorEx motor, Profile profile, Fit fit) {
            PIDFCoefficients wanted = gains(profile, fit);
            motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, wanted);
            PIDFCoefficients readback =
                    motor.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
            if (!matches(wanted, readback)) {
                throw new IllegalStateException("Flywheel gains did not verify. Requested "
                        + wanted + ", received " + readback);
            }
            return readback;
        }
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
        static final int MAX_PERCENT = 18;
        private int percent = MIN_PERCENT;
        private boolean armed;

        int percent() { return percent; }

        // LEFT/RIGHT select the flywheel profile during INIT. Require a neutral
        // D-pad in PLAY before the first adjustment and between subsequent taps.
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

    static final class FeedInterlock {
        private double lastCommandedRPM;
        private boolean running;
        private boolean ready;
        private final double startBand;
        private double toleranceRPM;

        FeedInterlock() { this(FEED_START_TOLERANCE_RPM); }

        FeedInterlock(double startBand) {
            this.startBand = startBand;
            toleranceRPM = startBand;
        }

        boolean update(boolean requested, boolean reversing,
                       double commandedRPM, double measuredRPM) {
            boolean continuing = running && requested && !reversing
                    && commandedRPM == lastCommandedRPM;
            toleranceRPM = continuing ? FEED_RUN_TOLERANCE_RPM
                    : startBand;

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
        private double requestStart, firstFeed = -1;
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
                    if (confirmed < shotAt.length) shotAt[confirmed] = candidate - requestStart;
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

        boolean stopDue() { return AUTO_STOP_SHOTS > 0 && confirmed >= AUTO_STOP_SHOTS; }

        double feedToFourth() {
            if (firstFeed < 0 || confirmed < 4) return -1;
            return shotAt[3] - (firstFeed - requestStart);
        }

        String shotTime(int i) {
            return i < Math.min(shots(), shotAt.length) ? formatSeconds(shotAt[i]) : "--";
        }

        // First to last detected shot, or -1 with fewer than two.
        double volley() {
            int n = Math.min(shots(), shotAt.length);
            return n >= 2 ? shotAt[n - 1] - shotAt[0] : -1;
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
        telemetry.addData("Dip onsets from LB (s)", "%s / %s / %s / %s",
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

    private void runCalibration(Battery battery, List<LynxModule> hubs, CoastMonitor coast,
                                CalibrationStore store) {
        boolean saveAttempted = false;
        Calibration cal = new Calibration();
        boolean armed = false;
        String note = "";
        while (opModeIsActive()) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
            double now = getRuntime();
            battery.sample(now);
            double rpm = outtake.getVelocity() * 60.0 / OUTTAKE_TICKS_PER_REV;
            boolean moving = coast.update(now, rpm);
            boolean rt = gamepad1.right_trigger > 0.5;
            if (!rt) armed = true;
            if (rt && armed && cal.result == null) {
                armed = false;
                note = "";
                if (cal.active) cal.stop("Cancelled. Wait for stop before retry");
                else if (moving) note = "Wait for the wheel to stop";
                else if (!Battery.valid(battery.volts)) note = "Check voltage sensor";
                else cal.begin(now);
            }
            double power = cal.step(now, rpm, battery.volts);
            if (isStopRequested()) break;
            outtake.setPower(power);
            outtakeLED.setPosition(power > 0 || moving ? LED_RED : LED_OFF);
            if (power == 0 && moving) telemetry.addLine("COASTING - wait for stop");
            if (cal.result != null && !saveAttempted) {
                saveAttempted = true;
                note = store.save(cal)
                        ? "Saved across restarts. STOP, then INIT for C or D"
                        : "CAL valid but storage failed. Check source at next INIT.";
            }
            telemetry.addLine("CAL ONLY - keep empty. Drive, intake and transfer disabled.");
            telemetry.addData("Calibration", note.isEmpty() ? cal.status : note);
            telemetry.addData("Duty / RPM / voltage", "%.0f%% / %.0f / %.2f V",
                    power * 100, rpm, battery.volts);
            for (int j = 0; j < cal.stage; j++) {
                telemetry.addData("Point " + (j + 1), "%.0f%%   %.0f RPM at %.2f V",
                        Calibration.DUTY[j] * 100, cal.rpm[j], cal.volts[j]);
            }
            if (cal.result != null) showFit(cal.result);
            telemetry.update();
            idle();
        }
    }

    private void showFit(Fit fit) {
        telemetry.addData("Cal F / mV per RPM / battery", "%.3f / %.3f / %.2f V",
                fit.hubF, fit.voltsPerRpm * 1000, fit.referenceVolts);
    }

    private final TransferTiming timing = new TransferTiming();

    private boolean intakeOn = false;

    // This records the driver's transfer request.
    // Forward transfer also requires the flywheel interlock to be ready.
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

        // FLOAT: let the steel-plate flywheel coast down instead of braking its stored
        // energy through the 1:1 motor, shaft and hub on every outtake OFF.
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

        final CalibrationStore store = CalibrationStore.open(hardwareMap.appContext);
        InitMenu menu = new InitMenu();
        Tuning tuning = new Tuning();
        CoastMonitor coast = new CoastMonitor();
        TransferPower transferPower = new TransferPower();
        Battery battery = new Battery(hardwareMap.getAll(VoltageSensor.class));
        while (opModeInInit()) {
            menu.update(gamepad1.dpad_left, gamepad1.dpad_right, gamepad1.right_bumper,
                    gamepad1.x, gamepad1.a, gamepad1.b);
            tuning.update(menu.choice, gamepad1.dpad_up, gamepad1.dpad_down,
                    gamepad1.dpad_left || gamepad1.dpad_right, gamepad1.left_bumper);
            for (LynxModule hub : hubs) hub.clearBulkCache();
            double initRpm = outtake.getVelocity() * 60.0 / OUTTAKE_TICKS_PER_REV;
            boolean moving = coast.update(getRuntime(), initRpm);
            outtakeLED.setPosition(moving ? LED_RED : LED_OFF);
            if (moving) telemetry.addData("COASTING", "%.0f RPM", initRpm);
            showInitTelemetry(menu.choice, menu.full, store, tuning);
            sleep(50);
        }
        if (isStopRequested()) return;
        final Profile profile = menu.choice;
        final boolean diagnostics = menu.full;
        final Fit fit = store.forProfile(profile);
        if (profile.needsFit() && fit == null) {
            // Never silently substitute a different control profile at PLAY.
            while (opModeIsActive()) {
                for (LynxModule hub : hubs) hub.clearBulkCache();
                double measured = outtake.getVelocity() * 60.0 / OUTTAKE_TICKS_PER_REV;
                boolean rotating = coast.update(getRuntime(), measured);
                outtakeLED.setPosition(rotating ? LED_RED : LED_OFF);
                if (rotating) telemetry.addData("COASTING", "%.0f RPM", measured);
                telemetry.addLine("No calibration. Motors disabled. STOP and INIT, then X for CAL.");
                telemetry.addLine("For a normal run without calibration select A or B with RB.");
                telemetry.update();
                sleep(50);
            }
            return;
        }
        // No INIT tuning input can change the RPM, feed request or jog at PLAY.
        lastRightTrigger = gamepad1.right_trigger > 0.5;
        lastLeftTrigger = gamepad1.left_trigger > 0.5;
        lastDpadUp = gamepad1.dpad_up;
        lastDpadDown = gamepad1.dpad_down;
        lastLeftBumper = gamepad1.left_bumper;
        lastX = gamepad1.x;

        WheelProfile wheel = new WheelProfile();
        try {
            if (isStopRequested()) return;
            final PIDFCoefficients active;
            try {
                active = wheel.start(outtake, profile, fit);
            } catch (RuntimeException error) {
                stopEverything();
                while (opModeIsActive()) {
                    telemetry.addData("BLOCKED", profile.label);
                    telemetry.addLine("Outtake setup failed. Motors disabled. Press STOP.");
                    telemetry.addData("Details", error.toString());
                    telemetry.update();
                    sleep(100);
                }
                return;
            }
            if (profile == Profile.CAL) {
                runCalibration(battery, hubs, coast, store);
                return;
            }
            final VoltageLoop controller = new VoltageLoop(tuning);
            final FeedInterlock feedInterlock = new FeedInterlock(profile.startBand);
            final SpinStats spin = new SpinStats();
            final DipStats dips = new DipStats();
            final LoopStats loop = new LoopStats();
            double nextTelemetry = 0;
            boolean faultLatched = false;
            boolean autoStopped = false;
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

                // ==================================
                // TOGGLE MECHANISMS
                // ==================================

                // One encoder read per loop, shared by the controller and all interlocks.
                double actualTicksPerSecond = outtake.getVelocity();
                double signedActualRPM = actualTicksPerSecond * 60.0 / OUTTAKE_TICKS_PER_REV;
                double sampleTime = getRuntime();
                boolean moving = coast.update(sampleTime, signedActualRPM);

                // Process outtake first so it always has priority.
                if (rightTrigger && !lastRightTrigger) {
                    outtakeOn = !outtakeOn;
                }

                // A press during coast-down is ignored. Require a fresh LT press at rest.
                boolean intakeLocked = outtakeOn || moving;
                if (intakeLocked) {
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

                if (profile.usesHub()) {
                    if (commandedRPM > 0.0) outtake.setVelocity(requestedTicksPerSecond);
                    else outtake.setPower(0.0);
                }

                if (profile == Profile.D) {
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
                spin.update(sampleTime, commandedRPM, signedActualRPM, profile.startBand, transferRunning);
                dips.update(sampleTime, commandedRPM, signedActualRPM, DipStats.RECOVERED_BAND_RPM,
                        transferOn, transferRunning, transferReversing);
                // Stop only the transfer. An RPM dip is an estimate of a shot.
                if (transferOn || transferReversing || commandedRPM <= 0 || !dips.stopDue()) {
                    autoStopped = false;
                }
                if (transferOn && dips.stopDue()) {
                    transferOn = false;
                    transferRunning = false;
                    autoStopped = true;
                }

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
                transfer.setPower(transferCommand);

                timing.update(getRuntime(), transferOn, transferRunning,
                        signedActualRPM, signedRPMError);

                // ==================================
                // RGB INDICATOR LIGHTS
                // ==================================

                // Intake LED follows the intake motor command.
                intakeLED.setPosition(
                        intakeOn ? LED_BLUE : LED_OFF);

                boolean outtakeRunning = commandedRPM > 0.0;
                boolean coasting = !outtakeRunning && moving;
                boolean red = outtakeRunning || coasting || faultLatched;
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
                telemetry.addData("Profile / battery", "%s | %.2f V", profile.label, battery.volts);
                if (profile == Profile.D) {
                    telemetry.addData("D Kp / boost cutoff", "%.4f / %d RPM below target",
                            controller.kp, controller.boostCutoff);
                }
                // Short match telemetry: only what the driver needs.
                telemetry.addData("Pedro Hold", holdActive ? "ACTIVE (ON)" : "MANUAL (OFF)");
                telemetry.addData("Flywheel", "%.0f / %.0f RPM  %s",
                        actualRPM, targetRPM,
                        coasting ? "COASTING" : faultLatched ? "FAULT" :
                                                feedInterlock.ready ? "READY" : outtakeRunning ? "SPINNING UP" : "OFF");
                telemetry.addData("Transfer",
                        transferReversing ? "REVERSING" : autoStopped
                                ? "AUTO STOP (" + dips.shots() + " RPM dips)"
                                : transferRunning ? "RUNNING"
                                  : transferOn ? "WAITING FOR SPEED" : "OFF");
                telemetry.addData("Intake", intakeLocked ? "LOCKED OFF" : intakeOn ? "ON" : "OFF");

                telemetry.addData("Transfer power", "Set %d%% | command %+.2f | D-pad L/R",
                        transferPower.percent(), transferCommand);

                // FULL by default for paddle tests. Press B during INIT for short telemetry.
                if (diagnostics) {
                    if (profile.usesHub()) {
                        telemetry.addData("Hub P / I / D / F", "%.2f / %.2f / %.2f / %.3f",
                                active.p, active.i, active.d, active.f);
                    } else {
                        telemetry.addData("Java FF / P / I / boost (V)", "%.2f / %.2f / %.2f / %.2f",
                                controller.ff, controller.proportional, controller.integral, controller.boost);
                        telemetry.addData("Outtake duty", "%.1f%%", 100 * controller.power);
                    }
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
                            "Intake", intakeLocked ? "LOCKED OFF" : intakeOn ? "ON" : "OFF");
                    telemetry.addData("Left Intake Servo",
                            intakeLocked ? "LOCKED OFF" : intakeOn ? "ON" : "OFF");
                    telemetry.addData("Right Intake Servo",
                            intakeLocked ? "LOCKED OFF" : intakeOn ? "ON" : "OFF");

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
                            coasting ? "COASTING" : faultLatched ? "FAULT" : outtakeRunning ? "ON" : "OFF"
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

                    if (profile.usesHub()) telemetry.addData("Verified velocity PIDF", active);
                    if (profile.needsFit()) {
                        telemetry.addData("Calibration source", store.source);
                        showFit(fit);
                    }
                }

                telemetry.update();
                idle();
            }

        } finally {
            stopEverything();
            wheel.restore(outtake);
        }
    }

    private void showInitTelemetry(Profile profile, boolean diagnostics, CalibrationStore store, Tuning tuning) {
        Fit fit = store.forProfile(profile);
        telemetry.addLine("=== BIOBUZZ TELEOP A / INIT ===");
        telemetry.addData("Selected for PLAY", profile.label);
        telemetry.addLine("RB cycles A original / B no I / C fitted F / D Java");
        telemetry.addLine("D-pad LEFT = Legacy, RIGHT = A. X = empty-wheel CAL");
        telemetry.addData("INIT telemetry (A full / B short)", diagnostics ? "FULL" : "SHORT");
        if (profile == Profile.D) {
            telemetry.addData("D Kp / boost cutoff", "%.4f / %d RPM below target",
                    tuning.kp(), tuning.cutoff());
            telemetry.addLine("D INIT: Up/Down = Kp +/-0.0005. Hold LB + Up/Down = cutoff +/-25 RPM.");
        }
        if (fit != null) {
            telemetry.addData("Calibration source", store.source);
            showFit(fit);
        }
        if (profile == Profile.CAL) {
            telemetry.addLine("NO POLLEN. Drive, intake and transfer disabled.");
            telemetry.addLine(String.format(java.util.Locale.US,
                    "PLAY, release RT, then tap RT for %.0f%% / %.0f%% / %.0f%%.",
                    Calibration.DUTY[0] * 100, Calibration.DUTY[1] * 100, Calibration.DUTY[2] * 100));
            telemetry.addLine("RT cancels. Valid CAL persists across restarts. STOP then INIT after saving.");
            telemetry.update();
            return;
        }
        if (profile.needsFit() && fit == null) {
            telemetry.addLine("BLOCKED - use X to calibrate first, or select A/B with RB.");
        } else if (profile.usesHub()) {
            PIDFCoefficients selected = WheelProfile.gains(profile, fit);
            telemetry.addData("P / I / D / F", "%.2f / %.2f / %.2f / %.3f",
                    selected.p, selected.i, selected.d, selected.f);
        } else {
            telemetry.addData("Java P / I / I limit", "%.4f / %.4f / %.2f V",
                    tuning.kp(), VoltageLoop.KI, VoltageLoop.I_LIMIT);
        }
        telemetry.addData("PLAY transfer", "D-pad LEFT -1%% / RIGHT +1%% (%d-%d%%, starts at %d%%)",
                TransferPower.MIN_PERCENT, TransferPower.MAX_PERCENT, TransferPower.MIN_PERCENT);
        telemetry.addLine("AXON MAX MK2: CR mode, 500-2500 us PWM");
        telemetry.addLine("Left stick = Drive / Strafe");
        telemetry.addLine("Right stick X = Turn");
        telemetry.addLine("LT = Toggle intake motor and both intake servos");
        telemetry.addLine("LB = Request / cancel transfer (auto-stops after " + AUTO_STOP_SHOTS + " RPM dips)");
        telemetry.addLine("X = Reverse transfer approximately 90 degrees");
        telemetry.addLine("RT = Toggle outtake");
        telemetry.addLine("PLAY D-pad Up/Down = +/- 50 RPM");
        telemetry.addLine("Transfer waits for flywheel target speed.");
        telemetry.addLine("Outtake OFF clears transfer request.");
        telemetry.addLine("Intake locked during outtake and coast-down.");
        telemetry.addLine("RGB: intake BLUE, transfer GREEN, outtake/coasting/fault RED.");

        telemetry.addData(
                "Starting target RPM", "%.0f", targetRPM);

        telemetry.addData(
                "Start or resume / keep feeding",
                "+/- %.0f / +/- %.0f RPM",
                profile.startBand, FEED_RUN_TOLERANCE_RPM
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
