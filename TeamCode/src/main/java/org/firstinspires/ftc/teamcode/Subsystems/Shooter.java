package org.firstinspires.ftc.teamcode.Subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;           // For Actions.runBlocking()

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.TankDrive;

@Config
public class Shooter {

    // TUNING VALUES
    public static double FLYWHEEL_P = 16;
    public static double FLYWHEEL_I = 0;
    public static double FLYWHEEL_D = 0.0;
    public static double FLYWHEEL_F = 13.5;

    public static double VELOCITY_STEP = 50.0;
    public static double HOOD_STEP = 0.1;

    // LIMELIGHT APRILTAG RELOCALIZATION PARAMETERS
    public static double LIMELIGHT_MOUNT_ANGLE_DEG = 50.0;  // upward pitch angle from horizontal (deg)
    public static double LIMELIGHT_MOUNT_HEIGHT_IN = 12.9;  // camera lens height above floor (in)
    public static double LIMELIGHT_X_OFFSET_IN = 0.0;       // FILLER: forward (+X) offset from robot center (in)
    public static double LIMELIGHT_Y_OFFSET_IN = 0.0;       // FILLER: left (+Y) offset from robot center (in)
    public static double LIMELIGHT_YAW_OFFSET_DEG = 0.0;    // FILLER: camera yaw offset from robot front (deg)
    public static double APRILTAG_HEIGHT_IN = 49.5;         // AprilTag center height above floor (in)

    private final DcMotorEx flywheel1, flywheel2;

    public final Servo rightShooterHood, leftShooterHood;

    private final TankDrive drive;
    private final Limelight3A limelight;

    // MANUAL TARGET VELOCITY
    private double targetVelocity = 50;

    // SEPARATE AUTOMATIC TARGET VELOCITIES
    private double rightTargetVelocity = 50;
    private double leftTargetVelocity = 50;

    private double TRACKING_X_0=-6.07;
    private double TRACKING_Y_0=0.1;

    public double trackPosX =0 ;
    public double trackPosY = 0;
    public double trackingL=0;
    private double exterTurn=1;
    private boolean previousDpadUp, previousDpadDown;
    public double RPMOffsetPositiveHF =0;
    public double RPMOffsetNegativeHF =0;
    // AUTOMATIC DISTANCE SHOOTER MODE
    private boolean distanceShooterActive = false;

    // ==========================================
    // HIVE TARGETS
    // ==========================================

    public enum HiveTarget {

        BLUE_HIVE_TOP(20, 13.0, "Blue Hive Top"),
        RED_HIVE_TOP(20, -13.0, "Red Hive Top"),
        RED_HIVE_BOTTOM(-20, -13.0, "Red Hive Bottom"),
        BLUE_HIVE_BOTTOM(-20, 13.0, "Blue Hive Bottom");

        public final double x;
        public final double y;
        public final String name;

        HiveTarget(double x, double y, String name) {
            this.x = x;
            this.y = y;
            this.name = name;
        }
    }

    private HiveTarget selectedHiveTarget = HiveTarget.BLUE_HIVE_TOP;

    private double lastHeadingOffsetDeg = 0.0;
    private double hiveDistance = 0.0;

    private boolean isHiveAlignActive = false;
    private long hiveAlignStartTimeMs = 0;
    private static final long HIVE_ALIGN_TIMEOUT_MS = 5000; // 5 seconds auto-timeout

    // ==========================================
    // CONSTRUCTOR
    // ==========================================

    public Shooter(HardwareMap hardwareMap, Telemetry telemetry, TankDrive drive) {

        this.drive = drive;

        flywheel1 = hardwareMap.get(DcMotorEx.class, "rightShooter");
        flywheel2 = hardwareMap.get(DcMotorEx.class, "leftShooter");

        flywheel2.setDirection(DcMotor.Direction.REVERSE);

        flywheel1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        rightShooterHood = hardwareMap.get(Servo.class, "rightShooterHood");
        leftShooterHood = hardwareMap.get(Servo.class, "leftShooterHood");

        rightShooterHood.setPosition(1.0);
        leftShooterHood.setPosition(0.0);

        limelight = hardwareMap.tryGet(Limelight3A.class, "limelight");
        if (limelight != null) {
            limelight.setPollRateHz(100);
            limelight.start();
        }

        applyPIDF();
    }

    // ==========================================
    // PIDF
    // ==========================================

    public void applyPIDF() {

        PIDFCoefficients pidf = new PIDFCoefficients(
                FLYWHEEL_P,
                FLYWHEEL_I,
                FLYWHEEL_D,
                FLYWHEEL_F
        );

        flywheel1.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                pidf
        );

        flywheel2.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                pidf
        );
    }

    // ==========================================
    // ORIGINAL UPDATE METHODS
    // ==========================================

    public void update() {

        if (drive != null) {

            drive.updatePoseEstimate();

            Pose2d currentPose = drive.localizer.getPose();

            double rx = currentPose.position.x;
            double ry = currentPose.position.y;
            double rHeading = currentPose.heading.toDouble();

            double dx = selectedHiveTarget.x - rx;
            double dy = selectedHiveTarget.y - ry;

            hiveDistance = Math.hypot(dx, dy);

            double angleToHiveRad = Math.atan2(dy, dx);

            // SHOOTER FACES BACKWARD
            double targetShooterHeadingRad = angleToHiveRad + Math.PI;

            double offsetRad = targetShooterHeadingRad - rHeading;

            while (offsetRad > Math.PI) {
                offsetRad -= 2.0 * Math.PI;
            }

            while (offsetRad < -Math.PI) {
                offsetRad += 2.0 * Math.PI;
            }

            lastHeadingOffsetDeg = Math.toDegrees(offsetRad);
        }

        applyPIDF();
    }

    // ORIGINAL OVERLOADED UPDATE METHOD
    public void update(boolean dpadUp, boolean dpadDown) {

        adjustTargetVelocity(dpadUp, dpadDown);

        update();
    }

    // ==========================================
    // MANUAL TARGET VELOCITY
    // ==========================================

    public void adjustTargetVelocity(boolean dpadUp, boolean dpadDown) {

        if (dpadUp && !previousDpadUp) {

            targetVelocity += VELOCITY_STEP;

            // MANUAL SPEED OVERRIDES DISTANCE TARGETS
            distanceShooterActive = false;
        }

        if (dpadDown && !previousDpadDown) {

            targetVelocity = Math.max(0, targetVelocity - VELOCITY_STEP);

            // MANUAL SPEED OVERRIDES DISTANCE TARGETS
            distanceShooterActive = false;
        }

        previousDpadUp = dpadUp;
        previousDpadDown = dpadDown;
    }

    // ==========================================
    // SHOOTER CONTROL
    // ==========================================

    public void spin() {

        // USE AUTOMATIC TARGETS IF DISTANCE MODE IS ACTIVE
        if (distanceShooterActive) {

            flywheel1.setVelocity(rightTargetVelocity);
            flywheel2.setVelocity(leftTargetVelocity);

        } else {

            // OTHERWISE USE MANUAL TARGET VELOCITY
            setFlywheelVelocity(targetVelocity);
        }
    }

    private void setFlywheelVelocity(double velocity) {

        flywheel1.setVelocity(velocity);
        flywheel2.setVelocity(velocity);
    }

    public void stop() {

        // STOP MOTORS WITHOUT RESETTING THEIR TARGETS
        setFlywheelVelocity(0);
    }

    public void slowSpeed() {

        targetVelocity = Math.max(0, targetVelocity - VELOCITY_STEP);

        distanceShooterActive = false;

        setFlywheelVelocity(targetVelocity);
    }

    // AUTOMATIC DISTANCE MODE CONTROL
    public void disableDistanceShooterMode() {
        distanceShooterActive = false;
    }

    public boolean isDistanceShooterActive() {
        return distanceShooterActive;
    }

    // ==========================================
    // SHOOTER TELEMETRY
    // ==========================================

    public double getTargetVelocity() {
        return targetVelocity;
    }

    public double getRightTargetVelocity() {
        return distanceShooterActive ? rightTargetVelocity : targetVelocity;
    }

    public double getLeftTargetVelocity() {
        return distanceShooterActive ? leftTargetVelocity : targetVelocity;
    }

    public double getFlywheel1Velocity() {
        return flywheel1.getVelocity();
    }

    public double getFlywheel2Velocity() {
        return flywheel2.getVelocity();
    }

    public double getCurrentVelocity() {

        return (
                getFlywheel1Velocity() +
                        getFlywheel2Velocity()
        ) / 2.0;
    }

    // ==========================================
    // HOOD CONTROL
    // ==========================================

    public void adjustRightHood(boolean increase, boolean decrease) {

        rightShooterHood.setPosition(
                adjustPosition(
                        rightShooterHood.getPosition(),
                        increase,
                        decrease
                )
        );
    }

    public void adjustLeftHood(boolean increase, boolean decrease) {

        leftShooterHood.setPosition(
                adjustPosition(
                        leftShooterHood.getPosition(),
                        increase,
                        decrease
                )
        );
    }

    private double adjustPosition(
            double position,
            boolean increase,
            boolean decrease
    ) {

        if (increase != decrease) {
            position += increase ? HOOD_STEP : -HOOD_STEP;
        }

        return clamp(position, 0, 1);
    }

    public double getRightHoodPosition() {
        return rightShooterHood.getPosition();
    }

    public double getLeftHoodPosition() {
        return leftShooterHood.getPosition();
    }

    // ==========================================
    // HIVE HEADING CALCULATION
    // ==========================================

    public double calculateHiveHeadingOffsetRad(HiveTarget target) {

        if (drive == null || target == null) {
            return 0;
        }

        drive.updatePoseEstimate();

        Pose2d currentPose = drive.localizer.getPose();

        double rx = currentPose.position.x;
        double ry = currentPose.position.y;

        double rHeading = currentPose.heading.toDouble();

        double dx = target.x - rx;
        double dy = target.y - ry;

        hiveDistance = Math.hypot(dx, dy);

        double angleToHiveRad = Math.atan2(dy, dx);

        // SHOOTER FACES BACKWARD
        double targetShooterHeadingRad = angleToHiveRad + Math.PI;

        double offsetRad = targetShooterHeadingRad - rHeading;

        while (offsetRad > Math.PI) {
            offsetRad -= 2.0 * Math.PI;
        }

        while (offsetRad < -Math.PI) {
            offsetRad += 2.0 * Math.PI;
        }

        lastHeadingOffsetDeg = Math.toDegrees(offsetRad);

        return offsetRad;
    }

    public double calculateHiveHeadingOffsetRad() {

        return calculateHiveHeadingOffsetRad(selectedHiveTarget);
    }

    // ==========================================
    // HIVE AUTO ALIGN
    // ==========================================

    public void startHiveAutoAlign() {
        isHiveAlignActive = true;
    }

    public void stopHiveAutoAlign() {

        isHiveAlignActive = false;

        if (drive != null) {

            drive.setDrivePowers(
                    new PoseVelocity2d(
                            new Vector2d(0, 0),
                            0
                    )
            );
        }
    }

    /**
     * PROPORTIONAL HIVE AUTO ALIGN WITH 5-SECOND TIMEOUT & TOGGLE OFF.
     * When toggled ON (Button B pressed):
     * 1. Auto-sets shooter flywheel speeds and hood positions from distance.
     * 2. Auto-aligns shooter (back) to target Hive using proportional turning.
     * 3. Automatically disables auto-align after 5 seconds timeout OR when toggled off manually.
     */
    public boolean updateHiveAutoAlign(boolean togglePressed, HiveTarget target) {
        trackingL=Math.sqrt(TRACKING_Y_0*TRACKING_Y_0+TRACKING_X_0*TRACKING_X_0);
        if (togglePressed) {

            isHiveAlignActive = !isHiveAlignActive;

            if (isHiveAlignActive) {
                // 1. Immediately auto-set shooter speeds & hoods from distance
                autoSetShooterFromDistance();
                // 2. Start timer for 5-second timeout
                hiveAlignStartTimeMs = System.currentTimeMillis();
            } else if (drive != null) {

                drive.setDrivePowers(
                        new PoseVelocity2d(
                                new Vector2d(0, 0),
                                0
                        )
                );

                return false;
            }
        }

        if (!isHiveAlignActive || drive == null || target == null) {
            return false;
        }

        // 3. Automatically disable auto align after 5 seconds timeout
        if (System.currentTimeMillis() - hiveAlignStartTimeMs > HIVE_ALIGN_TIMEOUT_MS) {

            drive.setDrivePowers(
                    new PoseVelocity2d(
                            new Vector2d(0, 0),
                            0
                    )
            );

            isHiveAlignActive = false;

            return false;
        }

        drive.updatePoseEstimate();

        Pose2d currentPose = drive.localizer.getPose();

        double rx = currentPose.position.x;
        double ry = currentPose.position.y;

        double rHeading = currentPose.heading.toDouble();
        double angleBeta2 = Math.PI+Math.atan(TRACKING_Y_0/TRACKING_X_0)+rHeading;  //added by FX for pointing correction

        trackPosX=rx+trackingL*Math.cos(angleBeta2); //added by FX for pointing correction
        trackPosY=ry+trackingL*Math.sin(angleBeta2); //added by FX for pointing correction

        double dx = target.x - trackPosX; //added by FX for pointing correction
        double dy = target.y - trackPosY; //added by FX for pointing correction

        hiveDistance = Math.hypot(dx, dy);

        double angleToHiveRad = Math.atan2(dy, dx);

        // SHOOTER FACES BACKWARD
        double targetShooterHeadingRad = angleToHiveRad + Math.PI;

        double headingErrorRad = targetShooterHeadingRad - rHeading;

        while (headingErrorRad > Math.PI) {
            headingErrorRad -= 2.0 * Math.PI;
        }

        while (headingErrorRad < -Math.PI) {
            headingErrorRad += 2.0 * Math.PI;
        }

        lastHeadingOffsetDeg = Math.toDegrees(headingErrorRad);

        // STOP WITHIN 2 DEGREE TOLERANCE
        if (Math.abs(lastHeadingOffsetDeg) <= 2.0) {

            drive.setDrivePowers(
                    new PoseVelocity2d(
                            new Vector2d(0, 0),
                            0
                    )
            );

            isHiveAlignActive = false;

            return false;
        } else {
            // PROPORTIONAL TURNING (Turn in place to align to Hive)
            double turnPower = lastHeadingOffsetDeg * 0.02;

            double magnitude = Math.max(0.20, Math.abs(turnPower));

            turnPower = Math.copySign(magnitude, turnPower);

            turnPower = clamp(turnPower, -0.8, 0.8);

            drive.setDrivePowers(
                    new PoseVelocity2d(
                            new Vector2d(0, 0),
                            turnPower
                    )
            );

            return true;
        }
    }

    // ORIGINAL OVERLOADED METHOD
    public boolean updateHiveAutoAlign(boolean togglePressed) {

        return updateHiveAutoAlign(
                togglePressed,
                selectedHiveTarget
        );
    }

    public boolean hiveAutoAlign() {
        trackingL=Math.sqrt(TRACKING_Y_0*TRACKING_Y_0+TRACKING_X_0*TRACKING_X_0);
        drive.updatePoseEstimate();

        Pose2d currentPose = drive.localizer.getPose();

        double rx = currentPose.position.x;
        double ry = currentPose.position.y;

        double rHeading = currentPose.heading.toDouble();
        double angleBeta2 = Math.PI+Math.atan(TRACKING_Y_0/TRACKING_X_0)+rHeading;  //added by FX for pointing correction

        trackPosX=rx+trackingL*Math.cos(angleBeta2); //added by FX for pointing correction
        trackPosY=ry+trackingL*Math.sin(angleBeta2); //added by FX for pointing correction

        double dx = selectedHiveTarget.x - trackPosX; //added by FX for pointing correction
        double dy = selectedHiveTarget.y - trackPosY; //added by FX for pointing correction

        hiveDistance = Math.hypot(dx, dy);

        double angleToHiveRad = Math.atan2(dy, dx);

        // SHOOTER FACES BACKWARD
        double targetShooterHeadingRad = angleToHiveRad + Math.PI;

        double headingErrorRad = targetShooterHeadingRad - rHeading;

        while (headingErrorRad > Math.PI) {
            headingErrorRad -= 2.0 * Math.PI;
        }

        while (headingErrorRad < -Math.PI) {
            headingErrorRad += 2.0 * Math.PI;
        }

        lastHeadingOffsetDeg = Math.toDegrees(headingErrorRad);
        double forwardMove =1;
        double turnAngle = lastHeadingOffsetDeg+Math.copySign(exterTurn,lastHeadingOffsetDeg);
        Actions.runBlocking(
                drive.actionBuilder(currentPose)
                        .splineTo(new Vector2d(currentPose.position.x+forwardMove*Math.cos(currentPose.heading.toDouble()+Math.toRadians(turnAngle))
                                        ,currentPose.position.y+forwardMove*Math.sin(currentPose.heading.toDouble()+Math.toRadians(turnAngle)))
                                ,currentPose.heading.toDouble()+Math.toRadians(turnAngle))
                        .build()
        );
        /*
        Actions.runBlocking(
                drive.actionBuilder(currentPose)
                        .turn(headingErrorRad)
                        .build()
        );

         */

        drive.updatePoseEstimate();

        currentPose = drive.localizer.getPose();

        rx = currentPose.position.x;
        ry = currentPose.position.y;

        rHeading = currentPose.heading.toDouble();
        angleBeta2 = Math.PI+Math.atan(TRACKING_Y_0/TRACKING_X_0)+rHeading;  //added by FX for pointing correction

        trackPosX=rx+trackingL*Math.cos(angleBeta2); //added by FX for pointing correction
        trackPosY=ry+trackingL*Math.sin(angleBeta2); //added by FX for pointing correction

        dx = selectedHiveTarget.x - trackPosX; //added by FX for pointing correction
        dy = selectedHiveTarget.y - trackPosY; //added by FX for pointing correction

        hiveDistance = Math.hypot(dx, dy);

        angleToHiveRad = Math.atan2(dy, dx);

        // SHOOTER FACES BACKWARD
        targetShooterHeadingRad = angleToHiveRad + Math.PI;

        headingErrorRad = targetShooterHeadingRad - rHeading;

        while (headingErrorRad > Math.PI) {
            headingErrorRad -= 2.0 * Math.PI;
        }

        while (headingErrorRad < -Math.PI) {
            headingErrorRad += 2.0 * Math.PI;
        }

        lastHeadingOffsetDeg = Math.toDegrees(headingErrorRad);
        return true;

    }


    public boolean isHiveAlignActive() {
        return isHiveAlignActive;
    }

    public boolean isHiveAligned() {
        return Math.abs(lastHeadingOffsetDeg) <= 2.0;
    }

    // ==========================================
    // HIVE TARGET MANAGEMENT
    // ==========================================

    public void cycleHiveTarget() {

        HiveTarget[] targets = HiveTarget.values();

        int nextOrdinal =
                (selectedHiveTarget.ordinal() + 1)
                        % targets.length;

        selectedHiveTarget = targets[nextOrdinal];
    }

    public void cycleRedHives() {
        selectedHiveTarget = (selectedHiveTarget == HiveTarget.RED_HIVE_TOP) ? HiveTarget.RED_HIVE_BOTTOM : HiveTarget.RED_HIVE_TOP;
    }

    public void cycleBlueHives() {
        selectedHiveTarget = (selectedHiveTarget == HiveTarget.BLUE_HIVE_TOP) ? HiveTarget.BLUE_HIVE_BOTTOM : HiveTarget.BLUE_HIVE_TOP;
    }

    public void setHiveTarget(HiveTarget target) {

        if (target != null) {
            this.selectedHiveTarget = target;
        }
    }

    public HiveTarget getSelectedHiveTarget() {
        return selectedHiveTarget;
    }

    public double getLastHeadingOffsetDeg() {
        return lastHeadingOffsetDeg;
    }

    public double getHiveDistance() {
        return hiveDistance;
    }

    // ==========================================
    // AUTOMATIC SHOOTER SETUP FROM DISTANCE
    // ==========================================

    public void autoSetShooterFromDistance() {
        trackingL=Math.sqrt(TRACKING_Y_0*TRACKING_Y_0+TRACKING_X_0*TRACKING_X_0);
        double offset=0;
        if (drive != null) {

            drive.updatePoseEstimate();

            Pose2d pose = drive.localizer.getPose();
            //adding correction to the point betewen two shooters, based on the road runner tracking point; FX 11/18/26
            double heading= pose.heading.toDouble();
            double angleBeta = Math.PI+Math.atan(TRACKING_Y_0/TRACKING_X_0)+heading;

            double newX=pose.position.x+trackingL*Math.cos(angleBeta);
            double newY=pose.position.y+trackingL*Math.sin(angleBeta);


            hiveDistance = Math.hypot(
                    selectedHiveTarget.x - newX,    // this is changed
                    selectedHiveTarget.y - newY    //this is changed
                    //selectedHiveTarget.x - pose.position.x,
                    //selectedHiveTarget.y - pose.position.y
            );

            if (pose.position.x>0) {
                offset=RPMOffsetPositiveHF;
            } else {
                offset=RPMOffsetNegativeHF;
            }
        }
        // end of editing on adding correction FX 11/18.26

        double x = Math.max(1.0, hiveDistance);

        // CALCULATE FLYWHEEL TARGET SPEEDS

        double leftSpeed = 3.24 * x + 1687+offset;

        double rightSpeed = 2.09 * x + 1800+offset;

        // CALCULATE HOOD POSITIONS

        double leftHoodPos = clamp(
                //1.71 -0.245 * Math.log(x)+0.1, //add 0.1 offset 11/21
                1.75 -0.254 * Math.log(x)+0.1,

                0.0,
                1.0
        );

        double rightHoodPos = clamp(
                -0.612+0.0382*x-3.48E-4*x*x, //add 0.05 offset 11/21; change it to -0 offset 11/29

                0.0,
                1.0
        );


        rightTargetVelocity = rightSpeed;
        leftTargetVelocity = leftSpeed;

        // ENABLE DISTANCE TARGET MODE
        distanceShooterActive = true;

        // MOVE HOODS AUTOMATICALLY

        leftShooterHood.setPosition(leftHoodPos);
        rightShooterHood.setPosition(rightHoodPos);
    }

    public void autoSetRPMFromDistance() {

        autoSetShooterFromDistance();
    }

    public void aprilTagRelocalization() {

        if (drive == null || limelight == null) {
            return;
        }

        LLResult result = limelight.getLatestResult();

        if (result == null || !result.isValid()
                || result.getFiducialResults().isEmpty()) {
            return;
        }

        drive.updatePoseEstimate();

        Pose2d currentPose = drive.localizer.getPose();

        double robotHeading = currentPose.heading.toDouble();

        // Limelight faces backward relative to robot front
        double cameraHeading =
                robotHeading
                        + Math.PI
                        + Math.toRadians(LIMELIGHT_YAW_OFFSET_DEG);

        // Camera mounting offset relative to robot center
        double cameraOffsetFieldX =
                LIMELIGHT_X_OFFSET_IN * Math.cos(robotHeading)
                        - LIMELIGHT_Y_OFFSET_IN * Math.sin(robotHeading);

        double cameraOffsetFieldY =
                LIMELIGHT_X_OFFSET_IN * Math.sin(robotHeading)
                        + LIMELIGHT_Y_OFFSET_IN * Math.cos(robotHeading);

        double heightDifference =
                APRILTAG_HEIGHT_IN - LIMELIGHT_MOUNT_HEIGHT_IN;

        if (heightDifference <= 0) {
            return;
        }

        double sumRobotX = 0;
        double sumRobotY = 0;
        int validTagCount = 0;

        for (LLResultTypes.FiducialResult fid :
                result.getFiducialResults()) {

            double tagX;
            double tagY;

            // BIO BUZZ APRILTAG FIELD COORDINATES
            // X = perpendicular to hives
            // Y = parallel to hives

            switch (fid.getFiducialId()) {

                case 30: tagX = -13; tagY = -6;  break;
                case 31: tagX = -13; tagY = -10; break;
                case 32: tagX = -13; tagY = -16; break;
                case 33: tagX = -13; tagY = -20; break;

                case 34: tagX = 13; tagY = -20; break;
                case 35: tagX = 13; tagY = -16; break;
                case 36: tagX = 13; tagY = -10; break;
                case 37: tagX = 13; tagY = -6;  break;

                case 38: tagX = 13; tagY = 6;  break;
                case 39: tagX = 13; tagY = 10; break;
                case 40: tagX = 13; tagY = 16; break;
                case 41: tagX = 13; tagY = 20; break;

                case 42: tagX = -13; tagY = 20; break;
                case 43: tagX = -13; tagY = 16; break;
                case 44: tagX = -13; tagY = 10; break;
                case 45: tagX = -13; tagY = 6;  break;

                default:
                    continue;
            }

            // =====================================
            // VERTICAL DISTANCE CALCULATION
            // =====================================

            double tyDegrees = fid.getTargetYDegrees();

            double elevationAngle = Math.toRadians(
                    LIMELIGHT_MOUNT_ANGLE_DEG - tyDegrees
            );

            double tanElevation = Math.tan(elevationAngle);

            if (!Double.isFinite(tanElevation)
                    || Math.abs(tanElevation) < 1e-4) {
                continue;
            }

            double distance =
                    heightDifference / tanElevation;

            if (!Double.isFinite(distance) || distance <= 0) {
                continue;
            }

            // =====================================
            // HORIZONTAL ANGLE CALCULATION
            // =====================================

            double txDegrees = fid.getTargetXDegrees();

            double horizontalAngle =
                    cameraHeading - Math.toRadians(txDegrees);

            // =====================================
            // CAMERA FIELD POSITION
            // =====================================

            double cameraX =
                    tagX - distance * Math.cos(horizontalAngle);

            double cameraY =
                    tagY - distance * Math.sin(horizontalAngle);

            // =====================================
            // ROBOT CENTER POSITION
            // =====================================

            double robotX = cameraX - cameraOffsetFieldX;
            double robotY = cameraY - cameraOffsetFieldY;

            if (!Double.isFinite(robotX)
                    || !Double.isFinite(robotY)) {
                continue;
            }

            sumRobotX += robotX;
            sumRobotY += robotY;

            validTagCount++;
        }

        // =====================================
        // UPDATE ROAD RUNNER POSITION
        // =====================================

        if (validTagCount == 0) {
            return;
        }

        double estimatedX = sumRobotX / validTagCount;
        double estimatedY = sumRobotY / validTagCount;

        drive.localizer.setPose(
                new Pose2d(
                        estimatedX,
                        estimatedY,
                        robotHeading
                )
        );
    }

    public void setStaticShooter(double leftVelocity, double rightVelocity, double leftHoodPos, double rightHoodPos) {
        leftTargetVelocity = leftVelocity;
        rightTargetVelocity = rightVelocity;
        distanceShooterActive = true;

        leftShooterHood.setPosition(clamp(leftHoodPos, 0.0, 1.0));
        rightShooterHood.setPosition(clamp(rightHoodPos, 0.0, 1.0));
    }

    // ==========================================
    // UTILITY
    // ==========================================

    private double clamp(double value, double min, double max) {

        return Math.max(min, Math.min(max, value));
    }

    // ==========================================
    // SHUTDOWN
    // ==========================================

    public void shutdown() {

        stop();

        if (drive != null) {

            drive.setDrivePowers(
                    new PoseVelocity2d(
                            new Vector2d(0, 0),
                            0
                    )
            );
        }
    }
}