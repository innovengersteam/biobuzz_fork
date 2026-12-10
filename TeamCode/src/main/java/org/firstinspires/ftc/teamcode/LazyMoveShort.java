package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

// Use Robot A's Pedro Pathing constants
import org.firstinspires.ftc.teamcode.pedro.AConstants;

@Autonomous(name = "LazyMoveShort", group = "BioBuzz")
public class LazyMoveShort extends LinearOpMode {

    // ==========================================
    // 1. PEDRO PATHING FOLLOWER
    // ==========================================

    private Follower follower;

    private final PoseFactory poseFactory =
            PoseFactory.degrees();

    // ==========================================
    // 2. STARTING AND ENDING POSITIONS
    // ==========================================

    // Starting position: outtake facing forward
    private final Pose lazyMove =
            poseFactory.of(10, 131.8593, 270);

    // Ending position: approximately 11.17 inches forward
    private final Pose path1 =
            poseFactory.of(10.1039, 120.6888, 270);

    // ==========================================
    // 3. CREATE AUTONOMOUS PATH
    // ==========================================

    public Path path1() {

        // Straight-line movement with constant heading
        return Paths.line(lazyMove, path1)
                .constant(path1);
    }

    // ==========================================
    // 4. AUTONOMOUS EXECUTION
    // ==========================================

    @Override
    public void runOpMode() {

        // Initialize Pedro using Robot A constants
        follower = AConstants.create(hardwareMap);

        // Set the starting position and heading
        follower.setPose(lazyMove);
        follower.update();

        // Create the path
        Path drivePath = path1();

        // Display initialization information
        telemetry.addData("Robot", "Robot A");
        telemetry.addData("Constants", "AConstants");
        telemetry.addData("Starting Heading", 270);
        telemetry.addLine("LazyMoveShort Ready");
        telemetry.update();

        // Wait for the PLAY button
        waitForStart();

        if (isStopRequested()) {
            return;
        }

        try {

            // Start following the path without Ivy
            follower.follow(drivePath);

            // Continue until the path is complete
            while (opModeIsActive() && follower.following()) {

                // Update Pedro localization and drivetrain
                follower.update();

                // Display robot position
                telemetry.addData("Robot", "Robot A");
                telemetry.addData("X", follower.pose().x());
                telemetry.addData("Y", follower.pose().y());

                // Convert heading from radians to degrees
                telemetry.addData(
                        "Heading (degrees)",
                        Math.toDegrees(follower.pose().heading())
                );

                // Display path progress
                if (follower.currentPath() != null) {

                    telemetry.addData(
                            "Distance Remaining",
                            follower.distanceToEndpoint()
                    );

                    telemetry.addData(
                            "Path Number",
                            follower.pathIndex()
                    );
                }

                telemetry.update();
                idle();
            }

            if (opModeIsActive()) {
                telemetry.addLine("Path Complete");
                telemetry.update();
            }

        } finally {

            // Stop the follower when autonomous ends
            follower.stop();
        }
    }
}