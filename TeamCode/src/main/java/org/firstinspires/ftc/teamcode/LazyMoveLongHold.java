package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.pedro.AConstants;

@Autonomous(name = "LazyMoveLongHold", group = "BioBuzz")
public class LazyMoveLongHold extends LinearOpMode {

    // 1. Pedro Pathing follower
    private static final double HOLD_END_SECONDS = 28.0;
    private final ElapsedTime autoTimer = new ElapsedTime();
    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    // 2. Starting and ending poses (inches and degrees)
    // Start Y inferred from the visualizer's 37.96-inch measurement.
    private final Pose lazyMove = poseFactory.of(10.0, 131.96, 270);
    private final Pose path1 = poseFactory.of(10.0, 94.0, 270);

    // 3. Straight path with constant heading
    public Path path1() {
        return Paths.line(lazyMove, path1).constant(path1);
    }

    // 4. Autonomous execution without Ivy
    @Override
    public void runOpMode() {
        follower = AConstants.create(hardwareMap);
        follower.setPose(lazyMove);
        follower.update();
        Path drivePath = path1();

        telemetry.addData("Robot", "Robot A");
        telemetry.addData("Constants", "AConstants");
        telemetry.addData("Target Distance (in)", 37.96);
        telemetry.addLine("LazyMoveLongHold Ready");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        autoTimer.reset(); // Start timing immediately after PLAY.
        try {
            follower.follow(drivePath);
            while (opModeIsActive() && follower.following()) {
                follower.update();
                telemetry.addData("Robot", "Robot A");
                telemetry.addData("X", follower.pose().x());
                telemetry.addData("Y", follower.pose().y());
                telemetry.addData("Heading (degrees)",
                        Math.toDegrees(follower.pose().heading()));
                if (follower.currentPath() != null) {
                    telemetry.addData("Distance Remaining", follower.distanceToEndpoint());
                    telemetry.addData("Path Number", follower.pathIndex());
                }
                telemetry.update();
                idle();
            }
            // All autonomous tasks are complete. Hold only the final parking pose.
            if (opModeIsActive() && autoTimer.seconds() < HOLD_END_SECONDS) {
                follower.hold(path1);
                while (opModeIsActive() && autoTimer.seconds() < HOLD_END_SECONDS) {
                    follower.update();
                    telemetry.addData("Status", "Parking Hold");
                    telemetry.addData("Auto Time (s)", autoTimer.seconds());
                    telemetry.addData("Hold Remaining (s)",
                            Math.max(0, HOLD_END_SECONDS - autoTimer.seconds()));
                    telemetry.addData("X", follower.pose().x());
                    telemetry.addData("Y", follower.pose().y());
                    telemetry.update();
                    idle();
                }
            }
        } finally {
            // Release hold at 28 seconds, or immediately on STOP.
            follower.stop();
        }
        if (opModeIsActive()) {
            telemetry.addLine("Autonomous complete - drivetrain stopped");
            telemetry.update();
        }
    }
}
