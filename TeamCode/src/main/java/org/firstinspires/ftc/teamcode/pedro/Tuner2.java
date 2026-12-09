
package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;

import org.firstinspires.ftc.teamcode.pedro.procedures.ForesightTuner;

public class Tuner2{

    @Tuner
    public static Procedure foresightTuner() {
        return new ForesightTuner(
                hardwareMap ->
                        new PinpointLocalizer(
                                hardwareMap,
                                Constants.localizerConfig
                        ),
                hardwareMap ->
                        new Mecanum(
                                hardwareMap,
                                Constants.drivetrainConfig
                        )
        );
    }
}
