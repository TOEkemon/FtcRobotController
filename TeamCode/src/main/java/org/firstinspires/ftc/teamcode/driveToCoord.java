package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotorSimple.Direction.REVERSE;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

///TICKS PER INCH = 752 with dcmotor.
///TICKS PER INCH = 178 with dcmotorex

//system for driving to coordinates

//this may go in the main autonomous file due to its amount of interactions with the hardware

// because the control hub is tilted, the heading we use may not be yaw (z-coord) and may be the x or y coords

/*
OTHER IMPORTANT NOTES:

The startingHeading variable is the angle relative to the field, as if North was 90. It
needs to be inputted at the beginning of the round so the robot knows where it's actually facing.

Remember that ccw rotation increases yaw
 */

import static java.lang.Math.abs;
import static java.lang.Math.atan;
import static java.lang.Math.cos;
import static java.lang.Math.sin;
import static java.lang.Math.sqrt;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.IMU;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@Autonomous(name="driveToCoord")
public class driveToCoord extends LinearOpMode {

    //this is filled in from teleOp
    private DcMotorEx BL;
    private DcMotorEx BR;
    private DcMotorEx FL;
    private DcMotorEx FR;

    private DcMotorEx intakemotor;

    //private DcMotor turret;

    private DcMotorEx launcher;

    private IMU imu;

    String telemetryMessage = "Enter Starting Heading:";

    boolean drivenToGoal = false;

    //dimensions are 360*360, actual is 12*12ft on real field
    final int fieldX = 360;
    final int fieldY = 360;

    final double ticksPerInch = 41.79; //trials and calculation

    //not using tickoffse
    int ticksOffset = 0; //set this to the current tick position and subtract it later to get the ticks since the time you most recently changed it

    int tickAverage;

    double startingHeading = 90; //this isn yaw range (180 to -180)
    //there is currently no system for setting this. I don't know if imu can track yaw without being on
    //Starting heading and yaw will both be 0, this should be input by humans for the heading relative to field.
    //startingheading is like an offset, because if the robot starts pointed south then the yaw will be 0 even though
    //relative to field its 270
    //it should be on yaw scale (-180 to 180) instead of practical scale (0 to 360)
    double yaw;

    double goalHeading; //for telemtry

    //relative to field, not robot (that is yaw)
    double currentFieldHeading = yaw + startingHeading;

    int ticksAtStart = 0;

    int tickGoal; //for telemetry




    //the heading (yaw) angle at which the robot is pointed toward's the field's North
    final double trueNorth = 90 - startingHeading;

    YawPitchRollAngles robotOrientation;

    //important locations:
    class importantLocation {


    }










    double[] currentCoordinates = new double[2];

    //using array so that we can return a coordinate pair.
    //normally, this method is in reverse: we give it x and y coords to go to and it calculates the heading and ticks needed to go there
    //since many local variables ahve same names as global scope variables, 'f' means it is part of that method







    //IMU YAW IS 180 TO -180. THIS CURRENTLY POSSIBLY MESSES EVERYTHING UP!! circle is 0-360, yaw is 180 to -180
    //starting yaw is 0. This should mean that any rotation can be achived







//f means specific to this method

    //used to convert the values we are using to the ones the yaw will output and the reverse
    //we use one that goes from 0 to 360 ccw. yaw is 180 to -180 ccw

    public double reverseConvert(double yawAngle){
        double returnDouble = 0;
        if (yawAngle >= -90 && yawAngle <= 180) {
            returnDouble = yawAngle + 90;
        }
        else if (yawAngle < -90 && yawAngle >= -180) {
            returnDouble = yawAngle + 450;
        }
        return returnDouble;
    }
    //reverse. converts yaw values into practical, usable values. ^ the methods are organized weirdly
    public double convertAngle(double yawf) {
        return yawf + 180;
    }
    public double[] findLocation(double currentXf, double currentYf,
                                 double yawf) {
        //starting heading will probably be 90, 180 or 0
        currentFieldHeading = yawf + startingHeading;
        double oldTickAvg = tickAverage; //starting value for getting distance. This should be updated from the last time driveToCoords ran
        tickAverage = (BL.getCurrentPosition() + FL.getCurrentPosition() + FR.getCurrentPosition() + BR.getCurrentPosition());
        double distanceTraveled = getDistance(tickAverage, oldTickAvg);
        //go to mathisfun unit circle if confused
        double newX = currentXf + distanceTraveled * cos(currentFieldHeading);
        double newY = currentYf + distanceTraveled * sin(currentFieldHeading);
        currentCoordinates[0] = newX;
        currentCoordinates[1] = newY;
        return currentCoordinates; //if we need currentcoordinates in a later line we will do currentCoordinates[0] and [1]
    }

    //moves robot to specificed coords
    public void driveToCoords(double currentX, double currentY, double goalX,
                             double goalY) {
        ticksAtStart = (BL.getCurrentPosition() + FL.getCurrentPosition() + FR.getCurrentPosition()+ BR.getCurrentPosition())/4;

        robotOrientation = imu.getRobotYawPitchRollAngles();
        //may need to be a different measure b/c control hub is not deafult oriented, but may be fine b/c initialized with orientation
        yaw = robotOrientation.getYaw(AngleUnit.DEGREES);
        //while loop rotates robot until its pointed north (90 degrees)
        //margin of error may be necessary
        currentFieldHeading = yaw + startingHeading;
        while (reverseConvert(currentFieldHeading) != 90) {
            BL.setPower(.2);
            FL.setPower(.2);
            BR.setPower(-.2);
            FR.setPower(-.2);
            //update yaw and field heading
            robotOrientation = imu.getRobotYawPitchRollAngles();
            yaw = robotOrientation.getYaw(AngleUnit.DEGREES);
            currentFieldHeading = yaw + startingHeading;
            //UPDATE currentFieldHeading AT END OF METHOD
            //error margin

        }
        //set to 0 after while
        FL.setPower(0);
        BR.setPower(0);
        BL.setPower(0);
        BR.setPower(0);
        //differnce between current and goal coords
        //may need to be absolute value so trig functions return positive value
        double distanceX = goalX - currentX;
        double distanceY = goalY - currentY;
        double hypotenuse = sqrt(distanceX * distanceX + distanceY * distanceY);
        ///ouptput of arctan restricted to {90 < x < -90}, so this may need to be modified
        //+180 means that if triangle is in quadrant 2 & 3 the angle should be correct, meaning that is the difference in the angle from
        //90 field heading, which is trueNorth

        ///the following if statements rotate robot to accurate heading, then it will drive a certain sidstance forward
        //based on ticks per inch of wheel encoders (not implemented yet)
        //they may need a conditional in the while loops to set power to 0 when goalHeading is reached

        //quadrant 3 & 2 (negative output for 2, too small ouput for 3)
        if ((distanceX < 0 && distanceY > 0) || (distanceX < 0 && distanceY < 0)) { //left side of || is quadrant 2
            double goalFieldHeading = (atan(distanceY / distanceX)) + 180; //atan returns -value for q2 and ppsiitve for q3
            goalHeading = goalFieldHeading;
            //rotates until achieves goal heading (margin of error maybe necessary
            while (reverseConvert(currentFieldHeading) != goalFieldHeading) {
                BL.setPower(.2);
                FL.setPower(.2);
                BR.setPower(-.2);
                FR.setPower(-.2);
                //update yaw and field heading
                robotOrientation = imu.getRobotYawPitchRollAngles();
                yaw = robotOrientation.getYaw(AngleUnit.DEGREES);
                currentFieldHeading = yaw + startingHeading;
                //UPDATE currentFieldHeading AT END OF METHOD

            }

        }
        //quadrant 4
        else if (distanceX > 0 && distanceY < 0) {
            double goalFieldHeading = (atan(distanceY / distanceX)) + 360;
            goalHeading = goalFieldHeading;
            //rotates until achieves goal heading (margin of error maybe necessary
            while (reverseConvert(currentFieldHeading) != goalFieldHeading) {
                BL.setPower(.2);
                FL.setPower(.2);
                BR.setPower(-.2);
                FR.setPower(-.2);
                //update yaw and field heading
                robotOrientation = imu.getRobotYawPitchRollAngles();
                yaw = robotOrientation.getYaw(AngleUnit.DEGREES);
                currentFieldHeading = yaw + startingHeading;
                //UPDATE currentFieldHeading AT END OF METHOD

            }
        }
        //quadrant 1
        else if (distanceX > 0 && distanceY > 0) {
            double goalFieldHeading = atan(distanceY / distanceX);
            goalHeading = goalFieldHeading;
            while (reverseConvert(currentFieldHeading) != goalFieldHeading) {
                BL.setPower(.2);
                FL.setPower(.2);
                BR.setPower(-.2);
                FR.setPower(-.2);
                //update yaw and field heading
                robotOrientation = imu.getRobotYawPitchRollAngles();
                yaw = robotOrientation.getYaw(AngleUnit.DEGREES);
                currentFieldHeading = yaw + startingHeading;
                //UPDATE currentFieldHeading AT END OF METHOD

            }
        }
        //straight north
        else if (distanceX == 0 && distanceY > 0) {
            double goalFieldHeading = 90; //North, robot should already be pointed there
            //rotate
            goalHeading = goalFieldHeading;
            while (reverseConvert(currentFieldHeading) != goalFieldHeading) {
                BL.setPower(.2);
                FL.setPower(.2);
                BR.setPower(-.2);
                FR.setPower(-.2);
                //update yaw and field heading
                robotOrientation = imu.getRobotYawPitchRollAngles();
                yaw = robotOrientation.getYaw(AngleUnit.DEGREES);
                currentFieldHeading = yaw + startingHeading;
                //UPDATE currentFieldHeading AT END OF METHOD

            }
        }
        //straight east
        else if (distanceY == 0 && distanceX > 0) {
            double goalFieldHeading = 0;
            goalHeading = goalFieldHeading;
            while (reverseConvert(currentFieldHeading) != goalFieldHeading) {
                BL.setPower(.2);
                FL.setPower(.2);
                BR.setPower(-.2);
                FR.setPower(-.2);
                //update yaw and field heading
                robotOrientation = imu.getRobotYawPitchRollAngles();
                yaw = robotOrientation.getYaw(AngleUnit.DEGREES);
                currentFieldHeading = yaw + startingHeading;
                //UPDATE currentFieldHeading AT END OF METHOD

            }
        }
        //straight south
        else if (distanceX == 0 && distanceY < 0) {
            double goalFieldHeading = 270;
            goalHeading = goalFieldHeading;
            while (reverseConvert(currentFieldHeading) != goalFieldHeading) {
                BL.setPower(.2);
                FL.setPower(.2);
                BR.setPower(-.2);
                FR.setPower(-.2);
                //update yaw and field heading
                robotOrientation = imu.getRobotYawPitchRollAngles();
                yaw = robotOrientation.getYaw(AngleUnit.DEGREES);
                currentFieldHeading = yaw + startingHeading;
                //UPDATE currentFieldHeading AT END OF METHOD

            }
        }
        //straight west
        else if (distanceY == 0 && distanceX < 0) {
            double goalFieldHeading = 180;
            goalHeading = goalFieldHeading;
            while (reverseConvert(currentFieldHeading) != goalFieldHeading) {
                BL.setPower(.2);
                FL.setPower(.2);
                BR.setPower(-.2);
                FR.setPower(-.2);
                //update yaw and field heading
                robotOrientation = imu.getRobotYawPitchRollAngles();
                yaw = robotOrientation.getYaw(AngleUnit.DEGREES);
                currentFieldHeading = yaw + startingHeading;
                //UPDATE currentFieldHeading AT END OF METHOD

            }
        }
        //set to 0 after while loop ends
        FL.setPower(0);
        BR.setPower(0);
        BL.setPower(0);
        BR.setPower(0);
        // no movement has no condition, nothing will happen if distance variables are 0



        //calculate average so that it does each motor the right amount.
        //ticks dont scale at the same speed because to go soem diretions, it doesnt go forward, it actually goes backwards.
        tickAverage = (BL.getCurrentPosition() + BR.getCurrentPosition()+ FR.getCurrentPosition()+ FL.getCurrentPosition()) / 4;
        double rawTickDistance = (hypotenuse / 2.5) * ticksPerInch; //2.5 = 360/144, so its inches * ticksPerInch
        double targetTicks = tickAverage + rawTickDistance;
        //checks if goal has been met
        while (targetTicks <= (tickAverage-2) || targetTicks >= (tickAverage+2)) { //idk if getCurrentPosition will update automatically, different way of checking goal may be needed
            BL.setTargetPosition((int) targetTicks);
            FL.setTargetPosition((int) targetTicks);
            BR.setTargetPosition((int) targetTicks);
            FR.setTargetPosition((int) targetTicks);

            BL.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            FL.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            BR.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            FR.setMode(DcMotor.RunMode.RUN_TO_POSITION);

            BL.setPower(.1);
            FL.setPower(.1);
            BR.setPower(.1);
            FR.setPower(.1);
        }
        //set to 0 after loop
        FL.setPower(0);
        BR.setPower(0);
        BL.setPower(0);
        BR.setPower(0);

        currentCoordinates[0] = goalX;
        currentCoordinates[1] = goalY;

        drivenToGoal = true;



    }
    public double getDistance(double currentTicksf, double startingTicksf) {
        double currentDist = (currentTicksf/ticksPerInch * 2.5);
        double startingDist = (startingTicksf/ticksPerInch) * 2.5;
        return currentDist-startingDist;
    }



    @Override
    public void runOpMode() {


        BL = hardwareMap.get(DcMotorEx.class, "drive_back_left");
        BR = hardwareMap.get(DcMotorEx.class, "drive_back_right");
        FL = hardwareMap.get(DcMotorEx.class, "drive_front_left");
        FR = hardwareMap.get(DcMotorEx.class, "drive_front_right");
        intakemotor = hardwareMap.get(DcMotorEx.class, "intake");
        imu = hardwareMap.get(IMU.class, "imu");
        //turret = hardwareMap.get(Servo.class, "turret");
        launcher = hardwareMap.get(DcMotorEx.class, "flywheel");

        IMU.Parameters myIMUparameters = new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.BACKWARD,
                        RevHubOrientationOnRobot.UsbFacingDirection.UP
                )
        );

        imu.initialize(myIMUparameters);

        BL.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        BL.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        BR.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        BR.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        FL.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        FL.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        FR.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        FR.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        BL.setDirection(REVERSE);
        FL.setDirection(REVERSE);



        //while (opModeInInit()) {
            //may need to loop to get starting heading, but this is a good start
            //this probably isnt allowed by rules
            /*
            telemetry.addData("", telemetryMessage); //must have at least 2 strings
            telemetry.update();
            if (gamepad1.a) {
                startingHeading = 90;
            } else if (gamepad1.b) {
                startingHeading = 180;
            } else if (gamepad1.x) {
                startingHeading = 0;
            } else if (gamepad1.y) {
                startingHeading = 270;
            } else if (gamepad1.dpad_up) {
                startingHeading = 45;
            } else if (gamepad1.dpad_down) {
                startingHeading = 225;
            } else if (gamepad1.dpad_left) {
                startingHeading = 135;
            } else if (gamepad1.dpad_right) {
                startingHeading = 315;
            }
            telemetry.addData("Starting heading set to: ", startingHeading);
            telemetry.update();

             */

        //}
        waitForStart();
        if (opModeIsActive()) {
            currentCoordinates[0] = 360; ///where we plan to start. We are in the middle of the right side,
            currentCoordinates[1] = 180; ///https://ftc-resources.firstinspires.org/ftc/game/manual p. 65
            while (opModeIsActive()) {
                //update all variables
                while (!drivenToGoal) {
                    driveToCoords(360, 180, 360, 150);
                    telemetry.addData("xyz: ", robotOrientation);
                    telemetry.addData("usableYaw ", robotOrientation.getYaw());
                    telemetry.addData("averageTickCount: ", tickAverage);
                    telemetry.addData("goalFieldHeading ", goalHeading);
                    telemetry.addData("usable, ", reverseConvert(robotOrientation.getYaw()));
                    telemetry.addData("targetTicks ",  tickGoal);
                    telemetry.addData("tickAverage ", tickAverage);
                    telemetry.addData("ticksAtStart ", ticksAtStart);
                    telemetry.update();
                }
                drivenToGoal = false; //set to false for future instances of metod

                robotOrientation = imu.getRobotYawPitchRollAngles();
                yaw = robotOrientation.getYaw(AngleUnit.DEGREES);
                currentFieldHeading = yaw + startingHeading;

                //we will probably want to go 24 inches (60 coordinates) to the left of where we start to end in the loading zone.

                //april tag & camera method

                //telemetry
                telemetry.addData("xyz: ", robotOrientation);
                telemetry.addData("usableYaw ", robotOrientation.getYaw());
                telemetry.addData("averageTickCount: ", tickAverage);
                telemetry.addData("goalFieldHeading ", goalHeading);
                telemetry.addData("usable, ", reverseConvert(robotOrientation.getYaw()));
                telemetry.addData("targetTicks ",  tickGoal);
                telemetry.addData("tickAverage ", tickAverage);
                telemetry.addData("ticksAtStart ", ticksAtStart);
                telemetry.update();



            }
        }

    }


}