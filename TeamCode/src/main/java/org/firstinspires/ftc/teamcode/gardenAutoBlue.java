package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.SleepAction;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.TranslationalVelConstraint;
import com.acmerobotics.roadrunner.ftc.Actions;

import org.firstinspires.ftc.teamcode.Subsystems.CameraLL;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter;

/*
reversed
-33.5 16 0
forward
-59.4 40.3 97
turn on intake
-59.5 61 90
reverse
-52.5 27.4 -81
forward
-25.6 50 0
*/
@Autonomous(name = "GardenAutoBlue", group = "Autonomous")
public class gardenAutoBlue extends LinearOpMode {

    private boolean firstTilt = false;
    private TankDrive drive;
    private AutoInfoStorage info;
    private SSMyRobot myRobot;
    private Shooter shooter;
    private Intake intake;
    private CameraLL camera;
    private Pose2d startPose = new Pose2d(-59.7,16.26 , Math.toRadians(180));
    private Pose2d backup = new Pose2d(-46.5, 13, Math.toRadians(0));//new Pose2d(-53, 16, Math.toRadians(180));

    private Pose2d halfwaytoGarden = new Pose2d(-50, 20, Math.toRadians(100)); //heading 103 for corner

    private Pose2d gardenStart = new Pose2d(-59.4, 50.3, Math.toRadians(127)); //heading 103 for corner

    private Pose2d gardenIntake = new Pose2d(-59.5, 61, Math.toRadians(90));

    private Pose2d gardenBackup = new Pose2d(-52.5, 27.4, Math.toRadians(-81));
    private Pose2d gardenOut = new Pose2d(-25.6, 50, Math.toRadians(0));

    private Pose2d aprilCheck = new Pose2d(-11, 47.7, Math.toRadians(51));

    private Pose2d checkPoint = new Pose2d(31, 30, Math.toRadians(-24));

    private Pose2d secondShotPos = new Pose2d(61, 10, 0);

    private Pose2d secondFlowerReady = new Pose2d(35, 21, Math.toRadians(1));
    private Pose2d secondFlowerIntake = new Pose2d(59, 22.3, Math.toRadians(5));
    private Pose2d secondFlowerOut = new Pose2d(54, 21.3, Math.toRadians(5));

    private Pose2d secondFlowerReverse = new Pose2d(40, 12, Math.toRadians(90));

    private Pose2d park = new Pose2d(45, 45, Math.toRadians(90));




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
        shooter.setHiveTarget(Shooter.HiveTarget.BLUE_HIVE_BOTTOM);
        waitForStart();

        info.autoEndPose = startPose;
        //myRobot.updateRobot();
        drive.updatePoseEstimate();
        telemetry.addData("X: ", drive.localizer.getPose().position.x);
        telemetry.addData("Y: ", drive.localizer.getPose().position.y);
        telemetry.addData("Heading: ", Math.toDegrees(drive.localizer.getPose().heading.toDouble()));
        telemetry.update();
        drive.updatePoseEstimate();
        Actions.runBlocking(
                //new ParallelAction(
                //myRobot.updateRobot(),
                new SequentialAction(

                        myRobot.autoSetShooterFromDistance(),
                        myRobot.spinFlywheels(),
                        myRobot.openGate(),
                        new SleepAction(0.8),
                        myRobot.setIntakePower(0.65),
                        new SleepAction(2.8),
                        myRobot.setIntakePower(0.8),
                        myRobot.closeGate(),
                        drive.actionBuilder(drive.localizer.getPose())
                                .setReversed(true)
                                .splineTo(backup.position, backup.heading)
                                //.turn(-77-5)
                                //.setReversed(false)
                                // .splineTo(backupTurn.position, backupTurn.heading)



                                //.turn(77+5)
                                .build(),

                        myRobot.setIntakePower(0.8),
                        myRobot.stopFlywheels()

                )

                //)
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
                                .splineTo(halfwaytoGarden.position, halfwaytoGarden.heading, new TranslationalVelConstraint(30))
                                .build()
                )


        );

        drive.updatePoseEstimate();
        AutoInfoStorage.autoEndPose = drive.localizer.getPose();



        Actions.runBlocking(
                new SequentialAction(
                        drive.actionBuilder(drive.localizer.getPose())
                                .splineTo(gardenStart.position, gardenStart.heading, new TranslationalVelConstraint(30))
                                .build()
                )


        );

        drive.updatePoseEstimate();
        AutoInfoStorage.autoEndPose = drive.localizer.getPose();



        Actions.runBlocking(


                        drive.actionBuilder(drive.localizer.getPose())
                                .splineTo(gardenIntake.position, gardenIntake.heading, new TranslationalVelConstraint(10))
                                //.setReversed(true)
                                //.splineTo(flowerReady.position, flowerReady.heading)
                                .build()
        );

        drive.updatePoseEstimate();
        AutoInfoStorage.autoEndPose = drive.localizer.getPose();


        Actions.runBlocking(
                // new SequentialAction(
                drive.actionBuilder(drive.localizer.getPose())
                        .setReversed(true)
                        .splineTo(gardenBackup.position, gardenBackup.heading, new TranslationalVelConstraint(25))
                        //.setReversed(false)
                        //.splineTo(flowerIntake.position, flowerIntake.heading, new TranslationalVelConstraint(10))
                        .build()
//                )



        );

        drive.updatePoseEstimate();
        AutoInfoStorage.autoEndPose = drive.localizer.getPose();

        Actions.runBlocking(
                new SequentialAction(
                drive.actionBuilder(drive.localizer.getPose())
                        .setReversed(false)
                        .splineTo(gardenOut.position, gardenOut.heading, new TranslationalVelConstraint(30))
                        //.setReversed(false)
                        //.splineTo(flowerIntake.position, flowerIntake.heading, new TranslationalVelConstraint(10))
                        .build(),
                myRobot.lowerRamp()
                )
//




        );

        drive.updatePoseEstimate();
        AutoInfoStorage.autoEndPose = drive.localizer.getPose();


        Actions.runBlocking(
                new SequentialAction(
                        drive.actionBuilder(drive.localizer.getPose())

                                .splineTo(aprilCheck.position, aprilCheck.heading, new TranslationalVelConstraint(30))

                                .build(),
                        //new SleepAction(0.5),
                        //myRobot.raiseRamp(),
                        myRobot.setIntakePower(0)
                )



        );


        drive.updatePoseEstimate();
        AutoInfoStorage.autoEndPose = drive.localizer.getPose();
        camera.audienceSide = false;



        //==================================================================================================
        //==================================================================================================
        //==========================================IF STATEMENT========================================================
        if (!camera.detectTip()) {
            Actions.runBlocking(

                    drive.actionBuilder(drive.localizer.getPose())
                            .setReversed(true)
                            .splineTo(gardenBackup.position, gardenBackup.heading, new TranslationalVelConstraint(20))
                            .splineTo(backup.position, Math.toRadians(180), new TranslationalVelConstraint(15))
                            .setReversed(false)
                            .splineTo(startPose.position, startPose.heading, new TranslationalVelConstraint(15))
                            .build()


            );

            drive.updatePoseEstimate();
            AutoInfoStorage.autoEndPose = drive.localizer.getPose();
            //==========================================================================================================================================
        } else  { //===============================================================================================================================
            //============================================================================================================================================
            shooter.setHiveTarget(Shooter.HiveTarget.BLUE_HIVE_TOP);

            Actions.runBlocking(
                    new SequentialAction(
                            drive.actionBuilder(drive.localizer.getPose())

                                    .splineTo(checkPoint.position, checkPoint.heading, new TranslationalVelConstraint(40))
                                    .splineTo(secondFlowerReady.position, secondFlowerReady.heading, new TranslationalVelConstraint(20))
                                    .build(),
                            myRobot.alignToHiveV2(),
                            new SleepAction(0.1),
                            myRobot.alignToHiveV2(),
                            // new SleepAction(0.1),
                            myRobot.autoSetShooterFromDistance(),


                            myRobot.spinFlywheels(),
                            //myRobot.lowerRamp(),
                            myRobot.openGate(),
                            new SleepAction(0.9),
                            myRobot.setIntakePower(0.7),
                            new SleepAction(1),
                            myRobot.setIntakePower(0.2),

                            new SleepAction(0.8),
                            myRobot.setIntakePower(0.8),
                            new SleepAction(1.2),
                            myRobot.closeGate()
                            //myRobot.stopFlywheels()

                    )



            );
            drive.updatePoseEstimate();
            AutoInfoStorage.autoEndPose = drive.localizer.getPose();


            Actions.runBlocking(
                    new SequentialAction(
                            drive.actionBuilder(drive.localizer.getPose())
                                    .splineTo(secondFlowerIntake.position, secondFlowerIntake.heading, new TranslationalVelConstraint(20))
                                    .build(),
                            new SleepAction(1)


                    )

            );
            drive.updatePoseEstimate();
            AutoInfoStorage.autoEndPose = drive.localizer.getPose();


            Actions.runBlocking(
                    //new SequentialAction(
                    drive.actionBuilder(drive.localizer.getPose())
                            .setReversed(true)
                            .splineTo(secondFlowerOut.position, secondFlowerOut.heading.toDouble() + Math.PI, new TranslationalVelConstraint(30))
                            .build()



                    //)

            );
            drive.updatePoseEstimate();
            AutoInfoStorage.autoEndPose = drive.localizer.getPose();
            telemetry.addData("X: ", drive.localizer.getPose().position.x);
            telemetry.addData("Y: ", drive.localizer.getPose().position.y);
            telemetry.addData("Heading: ", Math.toDegrees(drive.localizer.getPose().heading.toDouble()));
            telemetry.update();

            Actions.runBlocking(
                    new SequentialAction(

                            //drive.actionBuilder(drive.localizer.getPose())
                            //        .setReversed(true)
                            //        .splineTo(secondFlowerReady.position, Math.toRadians(-170), new TranslationalVelConstraint(15))
                            //        .build(),
                            //new SleepAction(1)
                            myRobot.alignToHiveV2(),
                            new SleepAction(0.1),
                            myRobot.alignToHiveV2(),
                            //new SleepAction(0.1),

                            myRobot.autoSetShooterFromDistance(),


                            myRobot.spinFlywheels(),
                            myRobot.openGate(),
                            new SleepAction(0.5),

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
            Actions.runBlocking(
                    new SequentialAction(

                            drive.actionBuilder(drive.localizer.getPose())
                                    .setReversed(true)
                                    .splineTo(secondFlowerReverse.position, Math.toRadians(180)+secondFlowerReverse.heading.toDouble(), new TranslationalVelConstraint(30))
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
        }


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