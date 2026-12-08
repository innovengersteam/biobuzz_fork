package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;

import org.firstinspires.ftc.teamcode.pedro.procedures.ForesightTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.MecanumTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.PinpointTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.Tests;

public class ATuning {
    @Tuner
    public static Procedure robotAMecanumTuner() {
        return new MecanumTuner("Robot-A");
    }

    @Tuner
    public static Procedure robotAPinpointTuner() {
        return new PinpointTuner("Robot-A");
    }

    @Tuner
    public static Procedure robotAForesightTuner() {
        return new ForesightTuner("Robot-A", (hardwareMap) -> new PinpointLocalizer(hardwareMap, AConstants.localizerConfig), (hardwareMap) -> new Mecanum(hardwareMap, AConstants.drivetrainConfig));
    }

    @Tuner
    public static Procedure robotATests() {
        return new Tests("Robot-A", hardwareMap -> new Mecanum(hardwareMap, AConstants.drivetrainConfig), (hardwareMap -> new PinpointLocalizer(hardwareMap, AConstants.localizerConfig)), () -> new Foresight(AConstants.foresightConfig));
    }
}
