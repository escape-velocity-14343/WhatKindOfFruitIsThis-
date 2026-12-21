package org.firstinspires.ftc.teamcode.subsystems.flowerRamp;

import android.icu.text.CaseMap;

import com.arcrobotics.ftclib.command.ConditionalCommand;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;

public class RampToggleCommandGroup extends SequentialCommandGroup {
    public RampToggleCommandGroup(FlowerRampSubsystem ramp){
        addCommands(
                new ConditionalCommand(
                        new LowerRampCommand(ramp),
                        new RaiseRampCommand(ramp),
                        ()->ramp.state == FlowerRampSubsystem.RampState.RAISED
                )
        );
    }
}
