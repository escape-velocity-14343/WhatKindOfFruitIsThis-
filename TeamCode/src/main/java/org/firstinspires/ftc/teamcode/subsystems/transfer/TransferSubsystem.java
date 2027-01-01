package org.firstinspires.ftc.teamcode.subsystems.transfer;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterSubsystem;

import java.util.function.BooleanSupplier;

import gay.zharel.fateweaver.telemetry.Fate;


@Config
public class TransferSubsystem extends SubsystemBase {
    public static double transferPollenPos = 0.75;
    public static double transferNectarPos = 0.9;

    public static double transferIntakeSpeed = 1;
    public static double transferPollenTransferSpeed = 0.6;
    public static double transferNectarTransferSpeed = 1;
    public static double transferRejectSpeed = -0.3;
    public static double autoteansferSpeed = 0.5;
    public static double transferOffSpeed = 0.2;
    public Telemetry telemetry;

    private BooleanSupplier isPollen;
    DcMotor transferMotor;
    private Servo transferPivot;
    private ShooterSubsystem.ShooterElement element = ShooterSubsystem.ShooterElement.POLLEN;
    public TransferSubsystem(HardwareMap hardwareMap, BooleanSupplier isPollen, Telemetry telemetry) {
        transferMotor = hardwareMap.get(DcMotor.class, "transferMotor");
        transferPivot = hardwareMap.servo.get("transferRollers");
        this.isPollen = isPollen;
        this.telemetry = telemetry;
    }

    public void setPower(double power) {
        transferMotor.setPower(power);
        Fate.log("Transfer/Power", power);
    }

    public double getPower() {
        return transferMotor.getPower();
    }

    public void setElement(ShooterSubsystem.ShooterElement element) {
        switch (element) {
            case POLLEN -> pollen();
            case NECTAR -> nectar();
        }
    }

    public void pollen() {
        this.element = ShooterSubsystem.ShooterElement.POLLEN;
        setPivotPos(transferPollenPos);
        Fate.log("Transfer/Element", element);
    }

    public void nectar() {
        this.element = ShooterSubsystem.ShooterElement.NECTAR;
        setPivotPos(transferNectarPos);
        Fate.log("Transfer/Element", element);
    }

    public void setPivotPos(double pos) {
        this.transferPivot.setPosition(pos);
    }

    public void transfer() {
        if (isPollen.getAsBoolean()) {
            setPower(transferPollenTransferSpeed);
        } else {
            setPower(transferNectarTransferSpeed);
        }
        telemetry.addData("Transfer:", "on");
    }

    public void intake() {
        setPower(transferIntakeSpeed);
    }

    public void reject() {
        setPower(transferRejectSpeed);
    }

    public void off() {
        setPower(transferOffSpeed);
        telemetry.addData("Transfer:", "off");
    }
}
