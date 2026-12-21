package org.firstinspires.ftc.teamcode.subsystems.shooter.turret;

import com.arcrobotics.ftclib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.commandGroups.ShootCommandGroup;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterSubsystem;

public class TurretLock extends CommandBase {
    ShooterSubsystem shooter;
    public TurretLock(ShooterSubsystem shooter){
        this.shooter = shooter;
        addRequirements(shooter);
    }

    @Override
    public void initialize(){
        shooter.turret.man_lock = true;
    }

    @Override
    public boolean isFinished(){
        return true;
    }
}
