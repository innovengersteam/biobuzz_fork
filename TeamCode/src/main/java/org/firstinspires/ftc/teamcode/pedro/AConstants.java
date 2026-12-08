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

public class AConstants {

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
        c.xPodOffset.set(5.443848737581509);
        c.yPodOffset.set(6.2147942490465065);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.25448052824979916);
                Controller secondaryTranslationalForward = Controller.proportional(0.09402375534335142);
                Controller primaryTranslationalLateral = Controller.proportional(0.4491333684033847);
                Controller secondaryTranslationalLateral = Controller.proportional(0.16594277856042014);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.013311640135682866));
                c.brake.set(Controller.proportionalFeedforward(0.011314894115330435));

                c.headingFeedback.set(Controller.proportional(4.121558679225326));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.060206535687763386, 0.0025102185103963357));

                c.linearBrakeCoefficients.set(Matrix.diag(0.09913462875226463, 0.0936290444237593));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0011162231439031086, 8.549314763410497E-4));

                c.maxAchievableForwardVelocity.set(71.21456800711962);
                c.maxAchievableStrafeVelocity.set(59.78642077036685);
                c.naturalForwardDeceleration.set(26.045386112421856);
                c.naturalStrafeDeceleration.set(65.95941426467978);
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
