package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

@TeleOp
public class TeleopBlue extends OpMode {
    DcMotor motorDID, motorDIE, motorTD, motorTE, intake, outtake, outtake2, lancador;
    IMU imu;
    double posicaoAnterior, forcaLancador = 0.8, multiplicadorVelocidade = 1, kp, error_yaw;
    long tempAnterior, tempForca, tempIniciar;
    boolean Apertou = true;

    ApriltagCam roboCam = new ApriltagCam();

    @Override
    public void init() {
        motorDID = hardwareMap.get(DcMotor.class, "DiD");
        motorDIE = hardwareMap.get(DcMotor.class, "DiE");
        motorTD = hardwareMap.get(DcMotor.class, "TD");
        motorTE = hardwareMap.get(DcMotor.class, "TE");
        imu = hardwareMap.get(IMU.class, "imu");

        motorDID.setDirection(DcMotorSimple.Direction.REVERSE);
        motorTD.setDirection(DcMotorSimple.Direction.REVERSE);

        motorDID.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motorDIE.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motorTD.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motorTE.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        IMU.Parameters parameters = new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.LEFT));
        // Without this, the REV Hub's orientation is assumed to be logo up / USB forward
        imu.initialize(parameters);

        lancador = hardwareMap.get(DcMotor.class, "Lc");
        lancador.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); //ERA BRAKE
        lancador.setDirection(DcMotorSimple.Direction.REVERSE);
        tempAnterior = System.currentTimeMillis();
        posicaoAnterior = lancador.getCurrentPosition();
        tempForca = System.currentTimeMillis();
        tempIniciar = System.currentTimeMillis();

        intake = hardwareMap.dcMotor.get("In");
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        outtake = hardwareMap.dcMotor.get("Out");
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        outtake.setDirection(DcMotorSimple.Direction.REVERSE);
        outtake2 = hardwareMap.dcMotor.get("Out2");
        outtake2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        roboCam.init(hardwareMap, telemetry);

    }

    @Override
    public void loop() {
        double y = gamepad1.left_stick_y; // Remember, Y stick value is reversed
        double x = -gamepad1.left_stick_x;
        double rx = -(gamepad1.right_trigger - gamepad1.left_trigger);

        // This button choice was made so that it is hard to hit on accident,
        // it can be freely changed based on preference.
        // The equivalent button is start on Xbox-style controllers.
        if (gamepad1.y) {
            imu.resetYaw();
        }

        double botHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

        double rotX = x * Math.cos(-botHeading) - y * Math.sin(-botHeading);
        double rotY = x * Math.sin(-botHeading) + y * Math.cos(-botHeading);

        rotX = rotX * 1.0;  // Counteract imperfect strafing

        double denominator = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1);
        double frontLeftPower = (rotY + rotX + rx) / denominator;
        double backLeftPower = (rotY - rotX + rx) / denominator;
        double frontRightPower = (rotY - rotX - rx) / denominator;
        double backRightPower = (rotY + rotX - rx) / denominator;

        if (gamepad1.a) {
            multiplicadorVelocidade = 0.5;
        } else if (gamepad1.b) {
            multiplicadorVelocidade = 1;
        }

        motorTE.setPower(backLeftPower * multiplicadorVelocidade);
        motorDIE.setPower(frontLeftPower * multiplicadorVelocidade);
        motorTD.setPower(backRightPower * multiplicadorVelocidade);
        motorDID.setPower(frontRightPower * multiplicadorVelocidade);


        if (gamepad2.dpad_right && (System.currentTimeMillis() - tempForca > 200)) {
            forcaLancador += 0.05;
            tempForca = System.currentTimeMillis();
            lancador.setPower(forcaLancador);
        } else if (gamepad2.dpad_left && (System.currentTimeMillis() - tempForca > 200)) {
            forcaLancador -= 0.05;
            tempForca = System.currentTimeMillis();
            lancador.setPower(forcaLancador);
        }

        if (gamepad2.a && (System.currentTimeMillis() - tempIniciar) > 1000 && lancador.getPower() == 0) {
            lancador.setPower(forcaLancador);
            tempIniciar = System.currentTimeMillis();
        } else if (gamepad2.a && (System.currentTimeMillis() - tempIniciar) > 1000) {
            lancador.setPower(0);
            tempIniciar = System.currentTimeMillis();
        }

        if (gamepad1.right_bumper) {
            intake.setPower(1);
        } else if (gamepad1.left_bumper) {
            intake.setPower(-1);
        } else {
            intake.setPower(0);
        }

        if (gamepad2.right_trigger > 0) {
            outtake.setPower(1);
        } else if (gamepad2.left_trigger > 0) {
            outtake.setPower(-1);
        } else {
            outtake.setPower(0);
        }

        if (gamepad2.right_bumper) {
            outtake2.setPower(1);
        } else if (gamepad2.left_bumper) {
            outtake2.setPower(-1);
        } else {
            outtake2.setPower(0);
        }

        tempAnterior = System.currentTimeMillis();
        posicaoAnterior = lancador.getCurrentPosition();

        roboCam.update();
        AprilTagDetection id20 = roboCam.getTagBySpecificId(20);
        roboCam.displayDetectionTelemetry(id20);
        if (id20 != null) {
            telemetry.addData("angulo da at", id20.ftcPose.yaw);
        }
        if (gamepad1.x && id20 != null) {
            error_yaw = id20.ftcPose.yaw;
            while (Math.abs(error_yaw) > 3 && id20 != null) {
                roboCam.update();
                id20 = roboCam.getTagBySpecificId(24);
                if (id20 != null) {
                    error_yaw = id20.ftcPose.yaw;
                    motorDID.setPower(kp * error_yaw);
                    motorTD.setPower(kp * error_yaw);
                    motorTE.setPower(-kp * error_yaw);
                    motorDIE.setPower(-kp * error_yaw);
                }


                telemetry.addData("Velocidade_lanca", (((lancador.getCurrentPosition() - posicaoAnterior) / 28) * 1000) / (System.currentTimeMillis() - tempAnterior));
                telemetry.addData("ForcaMotor", forcaLancador);
                //telemetry.addData("Velocidade lançador", lancador.getVelocity());
                telemetry.update();
            }
        }
    }
}