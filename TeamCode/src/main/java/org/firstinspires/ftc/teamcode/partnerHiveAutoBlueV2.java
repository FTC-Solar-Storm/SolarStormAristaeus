package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.TranslationalVelConstraint;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Subsystems.CameraLL;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter;


@Autonomous(name = "PartnerHiveAutoBlueV2-instacrash", group = "Autonomous")
public class partnerHiveAutoBlueV2 extends LinearOpMode {

    private boolean firstTilt = false;
//    private ElapsedTime generalTimer = new ElapsedTime();

    private TankDrive drive;
    private AutoInfoStorage info;
    private SSMyRobot myRobot;
    private Shooter shooter;
    private Intake intake;
    private CameraLL camera;
    private Pose2d startPose = new Pose2d(61.2,9.8,0);
    private Pose2d backup = new Pose2d(38, 7.5, Math.toRadians(19));//new Pose2d(-53, 16, Math.toRadians(180));



    private Pose2d secondFlowerIntake = new Pose2d(57.5, 16, Math.toRadians(5));
    private Pose2d secondFlowerOut = new Pose2d(54, 15.7, Math.toRadians(5));

    private Pose2d secondFlowerReverse = new Pose2d(40, 12, Math.toRadians(90));

    private Pose2d park = new Pose2d(40, 45, Math.toRadians(90));




    @Override
    public void runOpMode() {


        drive = new TankDrive(hardwareMap, startPose);

        info = new AutoInfoStorage();
        intake = new Intake(hardwareMap, telemetry);
        shooter = new Shooter(hardwareMap, telemetry, drive);
        camera = new CameraLL(hardwareMap);

        myRobot = new SSMyRobot(hardwareMap, drive, intake, shooter, startPose, camera);

        intake.nectarGate.setPosition(1.0);
        intake.gate.setPosition(0.4);
        camera.Alliance = "Blue";
        //shooter.setHiveTarget(Shooter.HiveTarget.BLUE_HIVE_BOTTOM);
        waitForStart();
//        generalTimer.reset();
//
        intake.resetTimer();
        info.autoEndPose = startPose;
        //myRobot.updateRobot();
        drive.updatePoseEstimate();
        telemetry.addData("X: ", drive.localizer.getPose().position.x);
        telemetry.addData("Y: ", drive.localizer.getPose().position.y);
        telemetry.addData("Heading: ", Math.toDegrees(drive.localizer.getPose().heading.toDouble()));
        telemetry.update();
        drive.updatePoseEstimate();
        camera.audienceSide = true;
        shooter.setHiveTarget(Shooter.HiveTarget.BLUE_HIVE_TOP);

        Actions.runBlocking(
                new SequentialAction(

                        myRobot.autoSetShooterFromDistance(),
                        myRobot.seeHiveV2()
                )
        );


        if (!intake.passingTime(17)) {

            Actions.runBlocking(
                    new SequentialAction(


                            // new SleepAction(0.1),
//                            myRobot.autoSetShooterFromDistance(),
//
//                            myRobot.waitTip(),
                            myRobot.spinFlywheels(),
                            //myRobot.lowerRamp(),
                            myRobot.openGate(),
                            new SleepAction(0.9),
                            myRobot.setIntakePower(0.7),
                            new SleepAction(1),
                            myRobot.setIntakePower(0.5),

                            new SleepAction(0.8),
                            myRobot.setIntakePower(0.8),
                            new SleepAction(1.2),
                            myRobot.closeGate(),
                            myRobot.setIntakePower(0.5)
                            //myRobot.stopFlywheels()

                    )


            );
            drive.updatePoseEstimate();
            AutoInfoStorage.autoEndPose = drive.localizer.getPose();


            Actions.runBlocking(
                    new SequentialAction(
                            drive.actionBuilder(drive.localizer.getPose())
                                    .setReversed(true)
                                    .splineTo(backup.position, backup.heading.toDouble() + Math.PI)
                                    .build(),
                            myRobot.lowerRamp()


                    )

            );
            drive.updatePoseEstimate();
            AutoInfoStorage.autoEndPose = drive.localizer.getPose();


            Actions.runBlocking(
                    new SequentialAction(
                            drive.actionBuilder(drive.localizer.getPose())

                                    .splineTo(secondFlowerIntake.position, secondFlowerIntake.heading, new TranslationalVelConstraint(20))
                                    .build(),
                            new SleepAction(1.2)


                    )

            );
            drive.updatePoseEstimate();
            AutoInfoStorage.autoEndPose = drive.localizer.getPose();
            telemetry.addData("X: ", drive.localizer.getPose().position.x);
            telemetry.addData("Y: ", drive.localizer.getPose().position.y);
            telemetry.addData("Heading: ", Math.toDegrees(drive.localizer.getPose().heading.toDouble()));
            telemetry.update();

            Actions.runBlocking(
                    new SequentialAction(

                            drive.actionBuilder(drive.localizer.getPose())
                                    .setReversed(true)
                                    .splineTo(secondFlowerOut.position, Math.toRadians(-175), new TranslationalVelConstraint(15))
                                    .build(),
                            //new SleepAction(1)
                            myRobot.alignToHiveV2(),
                            new SleepAction(0.1),
                            myRobot.alignToHiveV2(),
                            //new SleepAction(0.1),

                            myRobot.autoSetShooterFromDistance(),


                            myRobot.spinFlywheels(),
                            myRobot.openGate(),
                            new SleepAction(0.7),

                            myRobot.setIntakePower(0.7),
                            new SleepAction(1),
                            myRobot.setIntakePower(0.2),

                            new SleepAction(0.8),
                            myRobot.setIntakePower(0.8),
                            new SleepAction(1.5),
                            myRobot.closeGate(),
                            myRobot.stopFlywheels(),
                            myRobot.lowerRamp()


                    )

            );
            drive.updatePoseEstimate();
            AutoInfoStorage.autoEndPose = drive.localizer.getPose();

        }

        Actions.runBlocking(
                new SequentialAction(

                        drive.actionBuilder(drive.localizer.getPose())
                                .setReversed(true)
                                .splineTo(secondFlowerReverse.position, Math.toRadians(180) + secondFlowerReverse.heading.toDouble(), new TranslationalVelConstraint(30))
                                .build(),
                        myRobot.raiseRamp()


                )

        );


        drive.updatePoseEstimate();
        AutoInfoStorage.autoEndPose = drive.localizer.getPose();
        telemetry.addData("X: ", drive.localizer.getPose().position.x);
        telemetry.addData("Y: ", drive.localizer.getPose().position.y);
        telemetry.addData("Heading: ", Math.toDegrees(drive.localizer.getPose().heading.toDouble()));
        telemetry.update();
        Actions.runBlocking(
                new SequentialAction(
                        new SleepAction(0.5),
                        drive.actionBuilder(drive.localizer.getPose())
                                .splineTo(park.position, park.heading)
                                .build()


                )

        );
        drive.updatePoseEstimate();
        AutoInfoStorage.autoEndPose = drive.localizer.getPose();

        drive.updatePoseEstimate();
        AutoInfoStorage.autoEndPose = drive.localizer.getPose();

        while (opModeIsActive()) {
            drive.updatePoseEstimate();
            AutoInfoStorage.autoEndPose = drive.localizer.getPose();

            telemetry.addData("X: ", drive.localizer.getPose().position.x);
            telemetry.addData("Y: ", drive.localizer.getPose().position.y);
            telemetry.addData("Heading: ", Math.toDegrees(drive.localizer.getPose().heading.toDouble()));
         telemetry.update();
        }

    }

}