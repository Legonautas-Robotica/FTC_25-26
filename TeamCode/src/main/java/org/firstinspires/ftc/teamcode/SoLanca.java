package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp
public class SoLanca extends OpMode {
    DcMotor lancador;
    double posicaoAnterior, forcaLancador = 0.8;
    long tempAnterior, tempForca;

    @Override
    public void init() {
        lancador = hardwareMap.dcMotor.get("Lc");
        lancador.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); //ERA BRAKE
        tempAnterior = System.currentTimeMillis();
        posicaoAnterior = lancador.getCurrentPosition();
        tempForca = System.currentTimeMillis();
    }

    @Override
    public void loop() {
        if (gamepad1.dpad_right && (System.currentTimeMillis() - tempForca > 200)) {
            forcaLancador += 0.05;
            tempForca = System.currentTimeMillis();
        } else if (gamepad1.dpad_left && (System.currentTimeMillis() - tempForca > 200)) {
            forcaLancador -= 0.05;
            tempForca = System.currentTimeMillis();
        }

        if (gamepad1.a) {
            lancador.setPower(forcaLancador);
        } else {
            lancador.setPower(0);
        }

        telemetry.addData("Velocidade_lanca", (((lancador.getCurrentPosition() - posicaoAnterior) / 28)*1000)/(System.currentTimeMillis() - tempAnterior));
        telemetry.addData("ForcaMotor", forcaLancador);
        telemetry.update();

        tempAnterior = System.currentTimeMillis();
        posicaoAnterior = lancador.getCurrentPosition();
    }
}
