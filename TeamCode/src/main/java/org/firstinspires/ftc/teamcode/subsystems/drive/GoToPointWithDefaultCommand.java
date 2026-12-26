package org.firstinspires.ftc.teamcode.subsystems.drive;

import android.util.Log;

import com.arcrobotics.ftclib.command.CommandBase;
import com.arcrobotics.ftclib.geometry.Pose2d;

import java.util.List;
import java.util.function.IntSupplier;
import java.util.function.Supplier;

public class GoToPointWithDefaultCommand extends CommandBase {
    private Pose2d target;
    private Supplier<Pose2d> targetSupplier;
    private boolean useTargetSupplier = false;
    private DefaultGoToPointCommand gtpc;
    double tol;
    double hTol;

    /**
     * Sets the target point of the default go to point command
     * @param target The target to go to
     * @param gtpc
     */
    public GoToPointWithDefaultCommand(Pose2d target, DefaultGoToPointCommand gtpc){
        this.target = target;
        this.gtpc = gtpc;
    }
    public GoToPointWithDefaultCommand(Pose2d target, DefaultGoToPointCommand gtpc, double tol, double hTol) {
        this.target = target;
        this.gtpc = gtpc;
        this.tol = tol;
        this.hTol = hTol;
    }

    public GoToPointWithDefaultCommand(List<Pose2d> options, IntSupplier indexSupplier, DefaultGoToPointCommand gtpc){
        useTargetSupplier = true;
        targetSupplier = () -> options.get(indexSupplier.getAsInt());
        this.gtpc = gtpc;
    }

    public GoToPointWithDefaultCommand(Supplier<Pose2d> targetSupplier, DefaultGoToPointCommand gtpc) {
        useTargetSupplier = true;
        this.targetSupplier = targetSupplier;
        this.gtpc = gtpc;
    }

    public GoToPointWithDefaultCommand(Supplier<Pose2d> targetSupplier, DefaultGoToPointCommand gtpc, double tol, double hTol) {
        useTargetSupplier = true;
        this.targetSupplier = targetSupplier;
        this.gtpc = gtpc;
        if (gtpc instanceof PedroGoToPointCommand) {
            this.tol = tol;
            this.hTol = hTol;
        } else {
            gtpc.setTolerances(tol, hTol);
        }
    }

    public void initialize(){
        if (useTargetSupplier) {
            target = targetSupplier.get();
        }
        if (gtpc instanceof PedroGoToPointCommand) {
            gtpc.setTolerances(tol > 0 ? tol : 6.7, hTol > 0 ? hTol : 6.7);
        } else {
            gtpc.setTolerances(tol, hTol);
        }

        gtpc.setTarget(target);
    }

    @Override
    public void execute() {

    }

    @Override
    public void end(boolean wasInterrupted) {
        Log.i("%1", "gtp finished " + target.getX() + " " + target.getY() + " " + target.getRotation().getDegrees());
    }

    @Override
    public boolean isFinished() {
        if (!(gtpc instanceof PedroGoToPointCommand)) gtpc.setTolerances(6.7, 6.7);
        return gtpc.isDone();
    }
}