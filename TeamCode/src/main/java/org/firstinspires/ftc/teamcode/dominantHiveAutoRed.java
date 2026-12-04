package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.TranslationalVelConstraint;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Subsystems.CameraLL;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter;
import org.opencv.core.Mat;


@Autonomous(name = "DominantHiveAutoRed", group = "Autonomous")
public class dominantHiveAutoRed extends LinearOpMode {

    private boolean firstTilt = false;
    private TankDrive drive;
    private AutoInfoStorage info;
    private SSMyRobot myRobot;
    private Shooter shooter;
    private Intake intake;
    private CameraLL camera;
    private Pose2d startPose = new Pose2d(59.7,-16.26 , Math.toRadians(0));
    private Pose2d startPose2 = new Pose2d(56.7,-16.26 , Math.toRadians(0));

    private Pose2d backup = new Pose2d(50, -13, Math.toRadians(0));//new Pose2d(-53, 16, Math.toRadians(180));

    //private Pose2d backupTurn = new Pose2d(-53.7, 16.7, Math.toRadians(75)); //heading 103 for corner

    private double forwardMove = 2;

    //private Pose2d cornerReady = new Pose2d(-57,39.9,Math.toRadians(103));

    //private Pose2d cornerEnd = new Pose2d(-57.7, 61.6, Math.toRadians(94));

    private Pose2d backupFStart = new Pose2d(21, -38.9, Math.toRadians(-139));

    private Pose2d flowerReady = new Pose2d(29, -40.9, Math.toRadians(95) + Math.PI);
    private Pose2d flowerFinish = new Pose2d(36, -38.9, Math.toRadians(45)+ Math.PI);

    private Pose2d flowerIntake = new Pose2d(20.5, -59, Math.toRadians(90)+ Math.PI);
    private Pose2d flowerOut = new Pose2d(24.5, -49, Math.toRadians(90)+ Math.PI);


    private Pose2d aprilCheck = new Pose2d(11, -47.7, Math.toRadians(51)+ Math.PI);

    private Pose2d checkPoint = new Pose2d(-31, -30, Math.toRadians(-24)+ Math.PI);

    private Pose2d secondShotPos = new Pose2d(-61, -10, 0+ Math.PI);

    private Pose2d secondFlowerReady = new Pose2d(-36, -21, Math.toRadians(1)+ Math.PI);
    private Pose2d secondFlowerIntake = new Pose2d(-59, -22.3, Math.toRadians(5)+ Math.PI);
    private Pose2d secondFlowerOut = new Pose2d(-54, -21.3, Math.toRadians(5)+ Math.PI);

    private Pose2d secondFlowerReverse = new Pose2d(-40, -12, Math.toRadians(90)+ Math.PI);

    private Pose2d park = new Pose2d(-40, -45, Math.toRadians(90)+ Math.PI);

    private Pose2d flowerFinish2 = new Pose2d(34, -38.9, Math.toRadians(45)+ Math.PI);

    private Pose2d park2 = new Pose2d(-24,-59,Math.toRadians(15)+ Math.PI);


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
        camera.Alliance = "Red";
        shooter.setHiveTarget(Shooter.HiveTarget.RED_HIVE_TOP);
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
                                        .splineTo(backup.position, Math.toRadians(150))
                                        //.turn(-77-5)
                                        //.setReversed(false)
                                       // .splineTo(backupTurn.position, backupTurn.heading)



                                        //.turn(77+5)
                                        .build(),

                                myRobot.setIntakePower(0.4),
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
                                //.splineTo(new Vector2d(drive.localizer.getPose().position.x + forwardMove *Math.cos(drive.localizer.getPose().heading.toDouble() + Math.toRadians(-60))
                                //                ,drive.localizer.getPose().position.y + forwardMove *Math.sin(drive.localizer.getPose().heading.toDouble() + Math.toRadians(-60)))
                                //        ,drive.localizer.getPose().heading.toDouble() + Math.toRadians(-60))
                                .splineTo(flowerReady.position, flowerReady.heading, new TranslationalVelConstraint(20))
                                .build(),
                        myRobot.lowerRamp()
                )


        );

        drive.updatePoseEstimate();
        AutoInfoStorage.autoEndPose = drive.localizer.getPose();



        Actions.runBlocking(
                        new SequentialAction(


                                drive.actionBuilder(drive.localizer.getPose())
                                        .splineTo(flowerIntake.position, flowerIntake.heading, new TranslationalVelConstraint(35))
                                        //.setReversed(true)
                                        //.splineTo(flowerReady.position, flowerReady.heading)
                                        .build(),
                                new SleepAction(1)
                        )
        );

        drive.updatePoseEstimate();
        AutoInfoStorage.autoEndPose = drive.localizer.getPose();


        Actions.runBlocking(
               // new SequentialAction(
                        drive.actionBuilder(drive.localizer.getPose())
                                .setReversed(true)
                                .splineTo(flowerFinish.position, Math.toRadians(-135) + Math.PI, new TranslationalVelConstraint(25))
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

                                .splineTo(aprilCheck.position, aprilCheck.heading, new TranslationalVelConstraint(20))

                                .build(),
                        new SleepAction(0.5),
                        //myRobot.raiseRamp(),
                        myRobot.setIntakePower(0)
                )



        );


        drive.updatePoseEstimate();
        AutoInfoStorage.autoEndPose = drive.localizer.getPose();
        camera.audienceSide = true;



        //==================================================================================================
        //==================================================================================================
        //==========================================IF STATEMENT========================================================
        if (!camera.detectTip()) {
            telemetry.addData("Detect? ", "noTip");
            telemetry.addData("limelight? ", camera.detectTip());

            telemetry.update();
            Actions.runBlocking(
                new SequentialAction(
                        myRobot.raiseRamp(),
                        drive.actionBuilder(drive.localizer.getPose())
                                .setReversed(true)
                                .splineTo(flowerReady.position, Math.toRadians(-140) + Math.PI, new TranslationalVelConstraint(20))
                                .splineTo(backup.position, Math.toRadians(140) + Math.PI, new TranslationalVelConstraint(20))
                                .setReversed(false)
                                .splineTo(startPose.position, startPose.heading, new TranslationalVelConstraint(20))
                                .build()   ,
                        myRobot.alignToHiveV2(),
                        new SleepAction(0.1),
                        myRobot.alignToHiveV2(),
                        myRobot.autoSetShooterFromDistance(),
                        myRobot.spinFlywheels(),
                        myRobot.openGate(),
                        new SleepAction(0.8),
                        myRobot.setIntakePower(0.65),
                        new SleepAction(2.8),
                        myRobot.setIntakePower(0.8),
                        myRobot.closeGate(),
                        myRobot.stopFlywheels()
                )



            );

            drive.updatePoseEstimate();
            AutoInfoStorage.autoEndPose = drive.localizer.getPose();




            drive.updatePoseEstimate();
            AutoInfoStorage.autoEndPose = drive.localizer.getPose();

            Actions.runBlocking(
                    drive.actionBuilder(drive.localizer.getPose())
                            .setReversed(true)
                            .splineTo(backup.position, Math.toRadians(150))
                            .build()

            );
            drive.updatePoseEstimate();
            AutoInfoStorage.autoEndPose = drive.localizer.getPose();

            Actions.runBlocking(
                    drive.actionBuilder(drive.localizer.getPose())

                            .splineTo(flowerFinish2.position, Math.toRadians(-135) + Math.PI, new TranslationalVelConstraint(25))
                            .splineTo(park2.position, park2.heading, new TranslationalVelConstraint(25))
                            .build()

            );
            drive.updatePoseEstimate();
            AutoInfoStorage.autoEndPose = drive.localizer.getPose();

            //==========================================================================================================================================
        } else  { //===============================================================================================================================
            //============================================================================================================================================
            shooter.setHiveTarget(Shooter.HiveTarget.RED_HIVE_BOTTOM);
            telemetry.addData("Detect? ", "Tipped");
            telemetry.addData("limelight? ", camera.detectTip());

            telemetry.update();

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
                            myRobot.setIntakePower(0.5),
                            new SleepAction(1),
                            myRobot.setIntakePower(0.2),

                            new SleepAction(0.7),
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
                                    .splineTo(secondFlowerIntake.position, secondFlowerIntake.heading, new TranslationalVelConstraint(25))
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
                                    .splineTo(secondFlowerOut.position, secondFlowerOut.heading.toDouble() + Math.PI, new TranslationalVelConstraint(20))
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

                            myRobot.setIntakePower(0.5),
                            new SleepAction(1),
                            myRobot.setIntakePower(-0.2),

                            new SleepAction(0.4),
                            myRobot.setIntakePower(0.7),
                            new SleepAction(1.9),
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
                                    .splineTo(secondFlowerReverse.position, secondFlowerReverse.heading.toDouble(), new TranslationalVelConstraint(30))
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