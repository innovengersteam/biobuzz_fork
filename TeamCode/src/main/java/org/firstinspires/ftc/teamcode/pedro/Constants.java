package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("leftFront");
        c.frontRightName.set("rightFront");
        c.backLeftName.set("leftRear");
        c.backRightName.set("rightRear");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("odometry");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(6.48962065929503);
        c.yPodOffset.set(4.8703234214482345);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.21391910287799126);
                Controller secondaryTranslationalForward = Controller.proportional(0.07903739248971536);
                Controller primaryTranslationalLateral = Controller.proportional(0.2671822591697875);
                Controller secondaryTranslationalLateral = Controller.proportional(0.09871670552178619);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.017867804930657857));
                c.brake.set(Controller.proportionalFeedforward(0.015187634191059179));

                c.headingFeedback.set(Controller.proportional(3.8660746385462263));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.04436835064439358, 0.003914593378629778));

                c.linearBrakeCoefficients.set(Matrix.diag(0.06656052502325917, 0.07481741747598747));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0013498824122348148, 7.332672161069199E-4));

                c.maxAchievableForwardVelocity.set(58.36215800908925);
                c.maxAchievableStrafeVelocity.set(48.03263059598302);
                c.naturalForwardDeceleration.set(34.25639528508444);
                c.naturalStrafeDeceleration.set(58.03601927817706);
            }
    );

    public static Follower create(HardwareMap h) {
        return create(h, new PinpointLocalizer(h, localizerConfig));
    }

    // Share the same localizer between manual driving and Pedro Hold.
    public static Follower create(HardwareMap h, PinpointLocalizer localizer) {
        return new Follower(
                localizer,
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}


