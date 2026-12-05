package org.firstinspires.ftc.teamcode.teleops;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.AutoInfoStorage;
import org.firstinspires.ftc.teamcode.PinpointLocalizer;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter;
import org.firstinspires.ftc.teamcode.TankDrive;

@TeleOp(name = "RedTeleopV1.5", group = "TeleOp")
public class RedTeleopV1_5 extends LinearOpMode {
    public AutoInfoStorage info;
    public static double nectarTransferPower = 0.6;
    public static double pollenTransferPower = 0.8;
    public boolean nectarGateOpen = false;
    //resets====================================
    public Pose2d pose1 = new Pose2d(-60,-9,Math.toRadians(180));
    //public Pose2d pose2 = new Pose2d(-8.5,-60, Math.toRadians(-90));
    public Pose2d currentPose = new Pose2d(0,0,0);
    //========================================
    public boolean gateOpen = false;
    public boolean flowerDown = false;
    private Pose2d initialPose = new Pose2d(0,0,0);
    @Override
    public void runOpMode() {
        Pose2d pose;
        double forward;
        double turn;
        double intakePower;
        info = new AutoInfoStorage();
        initialPose = AutoInfoStorage.autoEndPose;
        TankDrive drive = new TankDrive(hardwareMap, initialPose);
        Intake intake = new Intake(hardwareMap, telemetry);
        Shooter shooter = new Shooter(hardwareMap, telemetry, drive);

        telemetry.addLine("Hive Auto Align TeleOp Initialized.");
        telemetry.update();

        waitForStart();

        // Reset starting position to (0, 0, 0)
        //drive.localizer.setPose(new Pose2d(0, 0, 0));
        if (drive.localizer instanceof PinpointLocalizer) {
            ((PinpointLocalizer) drive.localizer).driver.resetPosAndIMU();
        }
        boolean hiveAlignActive= false;

        while (opModeIsActive()) {

            // Central update loop: updates pose estimate, distance, and heading offset continuously
            //shooter.update(gamepad1.dpad_up, gamepad1.dpad_down);

            // B Button toggles auto-align ON/OFF (pressing B again exits immediately)
            //boolean hiveAlignActive = shooter.updateHiveAutoAlign(gamepad1.bWasPressed());
            if (gamepad1.bWasPressed() || gamepad2.bWasPressed()){
                shooter.hiveAutoAlign();
            }
            // Single press X cycles through target Hives
            if (gamepad1.xWasPressed()) {
                shooter.cycleHiveTarget();
            }

            // Single press A sets shooter RPM automatically based on distance to selected Hive
            if (gamepad2.aWasPressed() || gamepad1.aWasPressed()) {
                shooter.autoSetRPMFromDistance();
            }
            //intake.moveGate();
            //intake.moveGate(gamepad2.xWasPressed());
            if (gamepad1.rightBumperWasPressed() || gamepad2.xWasPressed()) {
                if (!gateOpen) {
                    intake.gate.setPosition(0.22);
                    gateOpen = true;
                } else {
                    intake.gate.setPosition(0.4);

                    gateOpen = false;
                }
            }

            //intake.moveFlower(gamepad1.leftBumperWasPressed());
            if (gamepad1.leftBumperWasPressed()) {
                if (flowerDown) {
                    intake.flower.setPosition(0.85);
                    flowerDown = false;
                } else {
                    intake.flower.setPosition(0.3);
                    flowerDown = true;
                }
            }
            //intake.moveNectar(gamepad2.yWasPressed());
            if (gamepad2.yWasPressed()) {
                //nectarGateOpen = !nectarGateOpen;
                if (nectarGateOpen) {
                    //open
                    intake.nectarGate.setPosition(1);
                    nectarGateOpen = false;

                } else {
                    //close
                    intake.nectarGate.setPosition(0.83);
                    nectarGateOpen = true;
                }
            }

            // Manual Drive when Auto Align is NOT active
            if (!hiveAlignActive) {
                forward = -gamepad1.left_stick_y;
                turn = -gamepad1.right_stick_x;

                drive.setDrivePowers(
                        new PoseVelocity2d(
                                new Vector2d(forward, 0),
                                turn
                        )
                );
            }

            if (nectarGateOpen) {
                intake.rgb.setPosition(0.5);
            } else {
                intake.rgb.setPosition(0.288);
            }

            if (drive.localizer.getPose().position.x > 0) {
                shooter.setHiveTarget(Shooter.HiveTarget.RED_HIVE_BOTTOM);

            } else {
                shooter.setHiveTarget(Shooter.HiveTarget.RED_HIVE_BOTTOM);

            }

//            if (gamepad1.backWasPressed()) {
//                drive.localizer.setPose(new Pose2d(-62.25, -59.14, Math.toRadians(180)));
//            }
            if (gamepad1.backWasPressed()) {

                currentPose = drive.localizer.getPose();

                double distance1 = Math.hypot(
                        currentPose.position.x - pose1.position.x,
                        currentPose.position.y - pose1.position.y
                );
                /*
                double distance2 = Math.hypot(
                        currentPose.position.x - pose2.position.x,
                        currentPose.position.y - pose2.position.y
                );
                */
                drive.localizer.setPose( pose1);
            }




            if (gamepad1.left_stick_y + gamepad1.left_stick_x + gamepad1.right_stick_x > 0.1) {
                intake.gate.setPosition(0.4);
                shooter.leftShooterHood.setPosition(0);
                shooter.rightShooterHood.setPosition(1);

            }
            // Intake Controls



            // Shooter Spin Controls
            if (gamepad2.right_trigger > 0.1) {
                shooter.spin();
                if (gamepad2.left_trigger>0.1) {
                    if (nectarGateOpen) {

                        intakePower = nectarTransferPower;
                        intake.intakeMotor.setPower(intakePower);
                        intake.left.setPower(-intakePower);
                        intake.right.setPower(intakePower);
                    } else {
                        intakePower = pollenTransferPower;
                        intake.intakeMotor.setPower(intakePower);
                        intake.left.setPower(-intakePower);
                        intake.right.setPower(intakePower);
                    }
                    intake.gate.setPosition(0.22);
                    gateOpen = true;
                } else {
                    intakePower = gamepad1.right_trigger - gamepad1.left_trigger;
                    intake.intakeMotor.setPower(intakePower);
                    intake.left.setPower(-intakePower);
                    intake.right.setPower(intakePower);
                }




            } else {
                shooter.stop();
                intakePower = gamepad1.right_trigger - gamepad1.left_trigger;
                intake.intakeMotor.setPower(intakePower);
                intake.left.setPower(-intakePower);
                intake.right.setPower(intakePower);
            }
            drive.updatePoseEstimate();
            // Telemetry Display
            pose = drive.localizer.getPose();

            if (gamepad2.dpadUpWasPressed()){
                if (pose.position.x>0) shooter.RPMOffsetPositiveHF+=50;
                else shooter.RPMOffsetNegativeHF+=50;
            }

            if (gamepad2.dpadDownWasPressed()){
                if (pose.position.x>0) shooter.RPMOffsetPositiveHF-=50;
                else shooter.RPMOffsetNegativeHF-=50;
            }

            if (gamepad2.dpadLeftWasPressed()){
                if (pose.position.x>0) shooter.AngleOffsetPositiveHF+=2;
                else shooter.AngleOffsetNegativeHF+=2;
            }

            if (gamepad2.dpadRightWasPressed()){
                if (pose.position.x>0) shooter.AngleOffsetPositiveHF-=2;
                else shooter.AngleOffsetNegativeHF-=2;
            }

            telemetry.addLine("========== ROBOT ODOM POSE ==========");
            telemetry.addData("Pose X (in)", "%.2f", pose.position.x);
            telemetry.addData("Pose Y (in)", "%.2f", pose.position.y);
            telemetry.addData("Heading (deg)", "%.2f",
                    Math.toDegrees(pose.heading.toDouble()));

            telemetry.addLine("\n========== HIVE AUTO ALIGN ==========");
            telemetry.addData("Selected Target",
                    shooter.getSelectedHiveTarget().name);
            telemetry.addData("Target X", "%.2f", shooter.getSelectedHiveTarget().x);
            telemetry.addData("Target Y", "%.2f", shooter.getSelectedHiveTarget().y);
            if (pose.position.x>0) {
                telemetry.addLine("Positive Half Field!");
                telemetry.addData("RPM offset ", shooter.RPMOffsetPositiveHF);
                telemetry.addData("Angle offset ", shooter.AngleOffsetPositiveHF);
            } else {
                telemetry.addLine("Negative Half Field!");
                telemetry.addData("RPM offset ", shooter.RPMOffsetNegativeHF);
                telemetry.addData("Angle offset ", shooter.AngleOffsetNegativeHF);
            }
            // Distance to selected Hive
            telemetry.addData("Distance to Hive", "%.2f",
                    shooter.getHiveDistance());

            // Continuously updated heading offset
            telemetry.addData("Heading Offset", "%.2f deg",
                    shooter.getLastHeadingOffsetDeg());
            telemetry.addData("Aligned (±2.0°)",
                    shooter.isHiveAligned() ? "YES" : "NO");

            telemetry.addLine("\n========== CONTROLS ==========");
            telemetry.addLine("Gamepad 1 B : Turn to align to Hive");
            telemetry.addLine("Gamepad 1 X : Cycle Target Hive");
            telemetry.addLine("Gamepad 1 A : Auto Set Shooter RPM from Distance");
            telemetry.addLine("Left Stick Y / Right Stick X : Manual Drive");
            telemetry.addLine("Right Trigger : Shooter");

            telemetry.update();
        }

        shooter.stop();
    }
}
