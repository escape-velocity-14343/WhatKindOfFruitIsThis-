package org.firstinspires.ftc.teamcode.subsystems.shooter.turret;

import com.arcrobotics.ftclib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterSubsystem;

public class TurretUnlock extends CommandBase {
    ShooterSubsystem shooter;
    public TurretUnlock(ShooterSubsystem shooter){
        this.shooter = shooter;
        addRequirements(shooter);
    }

    @Override
    public void initialize(){
        shooter.turret.man_lock = false;
    }

    @Override
    public boolean isFinished(){
        return true;
    }
}