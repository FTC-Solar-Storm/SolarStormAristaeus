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


@Autonomous(name = "dominantAutoBlueAtharva", group = "Autonomous")
public class dominantAutoBlueAtharva extends LinearOpMode {

    // Static shooter targets: plugged distance into Shooter.java formulas + 50 velocity
    // Location 1 (startPose -> BLUE_HIVE_BOTTOM, d = 33.78 in):
    private static final double SHOT1_LEFT_VEL = 1796.4;
    private static final double SHOT1_RIGHT_VEL = 1886.6;
    private static final double SHOT1_LEFT_HOOD = 0.956;
    private static final double SHOT1_RIGHT_HOOD = 0.281;

    // Location 2 (secondFlowerReady after align -> BLUE_HIVE_TOP, d = 12.95 in):
    private static final double SHOT2_LEFT_VEL = 1729.0;
    private static final double SHOT2_RIGHT_VEL = 1843.1;
    private static final double SHOT2_LEFT_HOOD = 1.0;
    private static final double SHOT2_RIGHT_HOOD = 0.0;

    // Location 3 (secondFlowerOut after align -> BLUE_HIVE_TOP, d = 30.93 in):
    private static final double SHOT3_LEFT_VEL = 1787.2;
    private static final double SHOT3_RIGHT_VEL = 1880.6;
    private static final double SHOT3_LEFT_HOOD = 0.978;
    private static final double SHOT3_RIGHT_HOOD = 0.237;

    private TankDrive drive;
    private AutoInfoStorage info;
    private SSMyRobot myRobot;
    private Shooter shooter;
    private Intake intake;
    private CameraLL camera;

    private Pose2d startPose = new Pose2d(-59.7, 16.26, Math.toRadians(180));
    private Pose2d backup = new Pose2d(-50, 13, Math.toRadians(180));

    private Pose2d flowerReady = new Pose2d(-29, 40.9, Math.toRadians(95));
    private Pose2d flowerIntake = new Pose2d(-20.5, 59, Math.toRadians(90));
    private Pose2d flowerOut = new Pose2d(-26, 42, Math.toRadians(-135));

    private Pose2d aprilCheck = new Pose2d(-11, 47.7, Math.toRadians(51));

    private Pose2d checkPoint = new Pose2d(31, 30, Math.toRadians(-24));

    private Pose2d secondFlowerReady = new Pose2d(35, 21, Math.toRadians(1));
    private Pose2d secondFlowerIntake = new Pose2d(59, 22.3, Math.toRadians(5));
    private Pose2d secondFlowerOut = new Pose2d(54, 21.3, Math.toRadians(5));

    private Pose2d secondFlowerReverse = new Pose2d(42, 18, Math.toRadians(90));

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
        drive.updatePoseEstimate();
        telemetry.addData("X: ", drive.localizer.getPose().position.x);
        telemetry.addData("Y: ", drive.localizer.getPose().position.y);
        telemetry.addData("Heading: ", Math.toDegrees(drive.localizer.getPose().heading.toDouble()));
        telemetry.update();

        // 1. Score preloads at startPose, back out, and immediately drop ramp
        Actions.runBlocking(
                new SequentialAction(
                        myRobot.setStaticShooter(SHOT1_LEFT_VEL, SHOT1_RIGHT_VEL, SHOT1_LEFT_HOOD, SHOT1_RIGHT_HOOD),
                        myRobot.spinFlywheels(),
                        myRobot.openGate(),
                        new SleepAction(0.8),
                        myRobot.setIntakePower(0.65),
                        new SleepAction(2.8),
                        myRobot.setIntakePower(0.8),
                        myRobot.closeGate(),
                        myRobot.stopFlywheels(),
                        myRobot.setIntakePower(0.4),
                        drive.actionBuilder(drive.localizer.getPose())
                                .setReversed(true)
                                .lineToX(-54.7)
                                .splineTo(backup.position, Math.toRadians(-45))
                                .build(),
                        myRobot.lowerRamp()
                )
        );
        drive.updatePoseEstimate();
        AutoInfoStorage.autoEndPose = drive.localizer.getPose();

        // 2. Continuous path through flowerReady -> flowerIntake (no stop at flowerReady)
        Actions.runBlocking(
                new SequentialAction(
                        drive.actionBuilder(drive.localizer.getPose())
                                .splineTo(flowerReady.position, flowerReady.heading, new TranslationalVelConstraint(35))
                                .splineTo(flowerIntake.position, flowerIntake.heading, new TranslationalVelConstraint(30))
                                .build(),
                        new SleepAction(1)
                )
        );
        drive.updatePoseEstimate();
        AutoInfoStorage.autoEndPose = drive.localizer.getPose();

        // 3. Direct pull-out to flowerOut -> aprilCheck (cuts flowerFinish detour & intermediate stop)
        Actions.runBlocking(
                new SequentialAction(
                        drive.actionBuilder(drive.localizer.getPose())
                                .setReversed(true)
                                .splineTo(flowerOut.position, Math.toRadians(-135), new TranslationalVelConstraint(35))
                                .setReversed(false)
                                .splineTo(aprilCheck.position, aprilCheck.heading, new TranslationalVelConstraint(35))
                                .build(),
                        myRobot.setIntakePower(0)
                )
        );
        drive.updatePoseEstimate();
        AutoInfoStorage.autoEndPose = drive.localizer.getPose();
        camera.audienceSide = false;

        if (!camera.detectTip()) {
            Actions.runBlocking(
                    drive.actionBuilder(drive.localizer.getPose())
                            .setReversed(true)
                            .splineTo(flowerReady.position, Math.toRadians(-140), new TranslationalVelConstraint(35))
                            .splineTo(backup.position, Math.toRadians(180), new TranslationalVelConstraint(30))
                            .setReversed(false)
                            .splineTo(startPose.position, startPose.heading, new TranslationalVelConstraint(30))
                            .build()
            );

            drive.updatePoseEstimate();
            AutoInfoStorage.autoEndPose = drive.localizer.getPose();
        } else {
            shooter.setHiveTarget(Shooter.HiveTarget.BLUE_HIVE_TOP);

            // 4. Cross field to secondFlowerReady, align, and shoot Flower 1 artifacts
            Actions.runBlocking(
                    new SequentialAction(
                            drive.actionBuilder(drive.localizer.getPose())
                                    .splineTo(checkPoint.position, checkPoint.heading, new TranslationalVelConstraint(45))
                                    .splineTo(secondFlowerReady.position, secondFlowerReady.heading, new TranslationalVelConstraint(30))
                                    .build(),
                            myRobot.alignToHiveV2(),
                            new SleepAction(0.1),
                            myRobot.alignToHiveV2(),
                            myRobot.setStaticShooter(SHOT2_LEFT_VEL, SHOT2_RIGHT_VEL, SHOT2_LEFT_HOOD, SHOT2_RIGHT_HOOD),
                            myRobot.spinFlywheels(),
                            myRobot.openGate(),
                            new SleepAction(0.9),
                            myRobot.setIntakePower(0.7),
                            new SleepAction(1),
                            myRobot.setIntakePower(0.2),
                            new SleepAction(0.8),
                            myRobot.setIntakePower(0.8),
                            new SleepAction(1.2),
                            myRobot.closeGate()
                    )
            );
            drive.updatePoseEstimate();
            AutoInfoStorage.autoEndPose = drive.localizer.getPose();

            // 5. Intake second flower, wait 1s, and back out to secondFlowerOut
            Actions.runBlocking(
                    new SequentialAction(
                            drive.actionBuilder(drive.localizer.getPose())
                                    .splineTo(secondFlowerIntake.position, secondFlowerIntake.heading, new TranslationalVelConstraint(20))
                                    .build(),
                            new SleepAction(1),
                            drive.actionBuilder(drive.localizer.getPose())
                                    .setReversed(true)
                                    .splineTo(secondFlowerOut.position, secondFlowerOut.heading.toDouble() + Math.PI, new TranslationalVelConstraint(25))
                                    .build()
                    )
            );
            drive.updatePoseEstimate();
            AutoInfoStorage.autoEndPose = drive.localizer.getPose();

            // 6. Align, shoot Flower 2 artifacts, raise ramp, and continuously reverse-to-park
            Actions.runBlocking(
                    new SequentialAction(
                            myRobot.alignToHiveV2(),
                            new SleepAction(0.1),
                            myRobot.alignToHiveV2(),
                            myRobot.setStaticShooter(SHOT3_LEFT_VEL, SHOT3_RIGHT_VEL, SHOT3_LEFT_HOOD, SHOT3_RIGHT_HOOD),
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
                            myRobot.raiseRamp(),
                            drive.actionBuilder(drive.localizer.getPose())
                                    .setReversed(true)
                                    .splineTo(secondFlowerReverse.position, Math.toRadians(-90), new TranslationalVelConstraint(40))
                                    .setReversed(false)
                                    .splineTo(park.position, park.heading, new TranslationalVelConstraint(40))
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
