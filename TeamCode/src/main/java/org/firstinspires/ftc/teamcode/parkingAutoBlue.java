package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.TranslationalVelConstraint;
import com.acmerobotics.roadrunner.ftc.Actions;

import org.firstinspires.ftc.teamcode.Subsystems.CameraLL;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter;


@Autonomous(name = "ParkingAutoBlue", group = "Autonomous")
public class parkingAutoBlue extends LinearOpMode {



    private TankDrive drive;
    private AutoInfoStorage info;
    private Shooter shooter;
    private Intake intake;
    private CameraLL camera;
    private SSMyRobot myRobot;
    private Pose2d startPose = new Pose2d(68.6,60 , Math.toRadians(180));
    private Pose2d zone = new Pose2d(56, 60, Math.toRadians(180));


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
                new SequentialAction(
                        drive.actionBuilder(drive.localizer.getPose())
                                .splineTo(zone.position, zone.heading, new TranslationalVelConstraint(20))
                                .build()
                )
        );
        drive.updatePoseEstimate();
        AutoInfoStorage.autoEndPose = drive.localizer.getPose();


    }
}
