package org.activeTeamProjects.teamcode.compThreeAuto;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.tfod.Recognition;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.tfod.TfodProcessor;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import java.util.List;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AxesOrder;
import org.firstinspires.ftc.robotcore.external.navigation.AxesReference;
import org.firstinspires.ftc.robotcore.external.navigation.Orientation;
import org.firstinspires.ftc.robotcore.external.JavaUtil;



@Autonomous(name = "FarBlueOdomitryAutonomous")
public class FarBlueOdomitryAutonomous extends LinearOpMode {

  private Servo purplePixleServo;
  private Servo yellowPixleServo;
  private DcMotor depositArmMotor;
  private Servo servo1black;
  private Servo servo2white;
  private DcMotor testMotor1;
  private DcMotor testMotor2;
  private DcMotor testMotor3;
  private DcMotor testMotor4;
  private DcMotor colectionMotor;
  private CRServo barContinuousServo;
  private Servo armServo;
  private DcMotor leftHangMotor;
  private DcMotor rightHangMotor;
  private Servo airplaneServo;
  
  public final static double L = 13.4314; //The length between encoders //TannerHere
  public final static double F = 6.7264; //length between the axis of rotation and the parallel encoder //TannerHere
  
  public double robotWorldX = 0;
  public double robotWorldY = 0;
  public double robotWorldHeading = 0;
  
  public double encoderLeftLastPosition = 0;
  public double encoderRightLastPosition = 0;
  public double encoderBackLastPosition = 0;
  
  public int IMUCounter = 1;
  public boolean IMUZerod = true;
  public double previousHeading = 0;
  public double currentHeading;
  public double deltaHeading;
  
  public int movementNum = 1;
  public boolean imuChecker = false; 
  public boolean failedOnce = false;
  public boolean failedTwice = false;
  
  boolean USE_WEBCAM= true;
  TfodProcessor myTfodProcessor;
  int pathToRun = 0;
  
  double servoPosition;

  private void Initialize() {
    testMotor2.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
    testMotor1.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
    testMotor3.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
    testMotor4.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
    
    testMotor2.setDirection(DcMotorSimple.Direction.REVERSE);
    testMotor1.setDirection(DcMotorSimple.Direction.FORWARD);
    testMotor3.setDirection(DcMotorSimple.Direction.REVERSE);
    testMotor4.setDirection(DcMotorSimple.Direction.FORWARD);
    
    depositArmMotor.setDirection(DcMotorSimple.Direction.REVERSE);
    testMotor2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    testMotor1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    testMotor3.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    testMotor4.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    depositArmMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    testMotor3.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    testMotor4.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    testMotor2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    testMotor1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    depositArmMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    
    purplePixleServo.setPosition(0.75);
    yellowPixleServo.setPosition(0.7);

    //initializes the camera
    initTfod();
  }

  /**
   * This function is executed when this OpMode is selected from the Driver Station.
   */
  @Override
  public void runOpMode() {
    
    purplePixleServo = hardwareMap.get(Servo.class, "purplePixleServo");
    yellowPixleServo = hardwareMap.get(Servo.class, "yellowPixleServo");
    
    testMotor2 = hardwareMap.get(DcMotor.class, "testMotor2");
    testMotor1 = hardwareMap.get(DcMotor.class, "testMotor1");
    testMotor3 = hardwareMap.get(DcMotor.class, "testMotor3");
    testMotor4 = hardwareMap.get(DcMotor.class, "testMotor4");
    depositArmMotor = hardwareMap.get(DcMotor.class, "depositArmMotor");
    
    
    //autoDeliveryServo = hardwareMap.get(Servo.class, "autoDeliveryServo");
    //launchServo = hardwareMap.get(Servo.class, "launchServo");
    //greenWheel = hardwareMap.get(Servo.class, "greenWheel");
    //boxServo = hardwareMap.get(Servo.class, "boxServo");
    

    Initialize();
        //***************************************************************//

    
    
    waitForStart();
    
    if (opModeIsActive()) {
      
      resetRuntime();
      
      while (opModeIsActive()) {
        
        calculateDeltaPosition();
        
        telemetry.addData("X", robotWorldX);
        telemetry.addData("Y", robotWorldY);
        telemetry.addData("H", robotWorldHeading);
        telemetry.update();
        
        /*
        yellowPixleServo.setPosition(0.1);
        sleep(750);
        testMotor2.setPower(-0.65);
        testMotor3.setPower(-0.65);
        testMotor1.setPower(-0.65);
        testMotor4.setPower(-0.65);
        sleep(180);
        testMotor2.setPower(0);
        testMotor3.setPower(0);
        testMotor1.setPower(0);
        testMotor4.setPower(0);
        sleep(30000);
        */
        
        //sleep(30000);
        
        
        
        
        //moveToPosition(targetX, targetY, targetH, disabler (1 for x, 2 for -x, 3 for y, 4 for -y) , limitsX (typically .5), limitsY (typically .5) );
          
        calculateDeltaPosition(); 
        
        telemetryTfod();
        
        if (pathToRun == 1) {
          //myVisionPortal.stopStreaming();
          movementOne();
          sleep(30000);
        } else if (pathToRun == 2) {
          //myVisionPortal.stopStreaming();
          movementTwo();
          sleep(30000);
        } else if (pathToRun == 3) {
          //myVisionPortal.stopStreaming();
          movementThree();
          sleep(30000);
        }
        
          /*
          boolean breakCondition = true;
          
          while ( breakCondition && opModeIsActive() ) {
            switch(movementNum) {
              case 0:
              moveToPosition(0,  0, 0, 0, .25, .25);
              sleep(10000);
            break;
            
            case 1:
              moveToPosition( 22, 0, 0, 0, .25, 1);
            break;
            
            case 2:
              moveToPosition( 22, 0, Math.PI/2, 0, .25, 1);
            break;
            
            case 3:
              moveToPosition( 22, 50, Math.PI/2, 4, .5, .5);
            break;
            
            case 4:
              moveToPosition( 35, 72, Math.PI/2, 0, .5, .5);
            break;
            
            case 5:
              moveToPosition(60,  72, Math.PI/2, 0, 1, 1);
            break;
            
            case 6:
              moveToPosition(60,  72, -Math.PI/2, 0, 1, 1);
            break;
            
            case 7:
              moveToPosition(60,  -24, -Math.PI/2, 0, 1, 1);
            break;
            
            case 8:
              moveToPosition( 6, 0, 0);
            break;
            
            default:
              breakCondition = false;
              break;
            }
            
            if(failedTwice) {
              break;
            }
          }
          */
          
      }
    }
  }
  
  public void movementThree() {
    
    boolean breakCondition = true;
          
          while ( breakCondition && opModeIsActive() ) {
            switch(movementNum) {
              //case 0:
              //moveToPosition(0,  0, 0, 0, .25, .25);
              //sleep(10000);
            //break;
            //right
            case 1:
              moveToPosition(0, -27, 0);
            break;
            
            case 2:
              moveToPosition(0, -27, Math.PI/-2);
            break;
            
            case 3:
              moveToPosition(-6, -27, Math.PI/-2);
            break;
            
            case 4:
              moveToPosition(-4, -31, Math.PI/-2);
              purplePixleServo.setPosition(0);
              sleep(500);
              //moveToPosition(0, -28, Math.PI/-2);
            break;
            
            case 5:
              moveToPosition(32, -27, Math.PI/-2);
              //sleep(30000);
              purplePixleServo.setPosition(0.75);
            break;
            
            case 6:
              moveToPosition(32, -36, Math.PI/-2);
            break;
            //start of c&p m1
            case 7:
              if (getRuntime()  < 15){
              moveToPosition(33, -36, Math.PI/-2);
              testMotor2.setPower(-0.65);
              testMotor3.setPower(0.65);
              testMotor1.setPower(0.65);
              testMotor4.setPower(-0.65);
              sleep(270);
              testMotor2.setPower(0);
              testMotor3.setPower(0);
              testMotor1.setPower(0);
              testMotor4.setPower(0);
              yellowPixleServo.setPosition(0.15);
              sleep(300);
              } else {
                movementNum = 10;
              }
              
            break;
            
            case 8:
              moveToPosition(30, -40, Math.PI/-2);
              //sleep(1000);
              yellowPixleServo.setPosition(0.7);
              //sleep(20000);
            break;
            
            case 9:
              moveToPosition(30, -50, Math.PI/-2);
              sleep(200);
            break;
            
            case 10:
              moveToPosition(30, -50, 3);
            break;
            
            case 11:
              moveToPosition(30, -53, 3);
            break;
            
            case 12:
              moveToPosition(40, -53, 3);
            break;
            //end of c&p m1
            
            default:
              breakCondition = false;
              break;
            }
            
            if(failedTwice) {
              break;
            }
          }
    
  }
  
  
  //only working
  public void movementTwo() {
    
    boolean breakCondition = true;
          
          while ( breakCondition && opModeIsActive() ) {
            switch(movementNum) {
              //case 0:
              //moveToPosition(0,  0, 0, 0, .25, .25);
              //sleep(10000);
            //break;
            //center
            case 1:
              moveToPosition( -6, -34, 0);
            break;
            
            case 2:
              moveToPosition( -2, -29, 0);
              //movementNum++;
            break;
            
            case 3:
              purplePixleServo.setPosition(0);
              sleep(500);
              moveToPosition( -2, -2, 0);
            break;
            //, 0, 0.75, 0.75
            case 4:
              moveToPosition( -2, -2, 0);
              testMotor2.setPower(-0.65);
              testMotor3.setPower(0.65);
              testMotor1.setPower(0.65);
              testMotor4.setPower(-0.65);
              sleep(300);
              testMotor2.setPower(0);
              testMotor3.setPower(0);
              testMotor1.setPower(0);
              testMotor4.setPower(0);
              purplePixleServo.setPosition(0.75);
              sleep(1000);
              testMotor2.setPower(0.65);
              testMotor3.setPower(-0.65);
              testMotor1.setPower(-0.65);
              testMotor4.setPower(0.65);
              sleep(200);
              testMotor2.setPower(0);
              testMotor3.setPower(0);
              testMotor1.setPower(0);
              testMotor4.setPower(0);
            break;
            
            case 5:
              moveToPosition(30, -3, 0);
              while(getRuntime() < 15 && opModeIsActive()) {
                
              }
            break;
            
            case 6:
              moveToPosition(65, -3, 0);
            break;
            
            case 7:
              moveToPosition(70, -31, Math.PI/-2);
            break;
            
            case 8:
               
              moveToPosition(85, -31, Math.PI/-2);
              testMotor2.setPower(-0.65);
              testMotor3.setPower(0.65);
              testMotor1.setPower(0.65);
              testMotor4.setPower(-0.65);
              sleep(200);
              testMotor2.setPower(0);
              testMotor3.setPower(0);
              testMotor1.setPower(0);
              testMotor4.setPower(0);
              yellowPixleServo.setPosition(0.1);
              sleep(500);
              moveToPosition(85, -27, Math.PI/-2);
              movementNum--;
            break;
            
            case 9:
              moveToPosition(75, -27, Math.PI/-2);
              //sleep(1000);
              yellowPixleServo.setPosition(0.7);
              //sleep(20000);
            break;
            
            //case 10:
              //moveToPosition(80, -24, Math.PI/-2);
            //break;
            
            default:
              breakCondition = false;
              break;
            }
            
            if(failedTwice) {
              break;
            }
          }
    
  }
  
  
  public void movementOne() {
    
    boolean breakCondition = true;
          
          while ( breakCondition && opModeIsActive() ) {
            switch(movementNum) {
              //case 0:
              //moveToPosition(0,  0, 0, 0, .25, .25);
              //sleep(10000);
            //break;
            //left
            case 1:
              moveToPosition(0, -12, 0, 0, 2, 2);
            break;
            
            case 2:
              moveToPosition(11, -28, 0);
            break;
            
            case 3:
              moveToPosition(11, -22, 0);
            break;
            
            case 4:
              moveToPosition(11, -22, 0);
              purplePixleServo.setPosition(0);
              sleep(500);
            break;
            
            case 5:
              moveToPosition(11, -10, 0);
            break;
            
            //case 6:
              //moveToPosition(0, 0, 0);
              //sleep(20000);
            //break;
            //start of c&p m2
            case 6:
              moveToPosition(33, -23, 0);
              purplePixleServo.setPosition(0.75);
            break;
            
            case 7:
              moveToPosition(33, -23, Math.PI/-2);
            break;
            
            case 8:
              if (getRuntime()  < 15){
              moveToPosition(35, -23, Math.PI/-2);
              testMotor2.setPower(-0.65);
              testMotor3.setPower(0.65);
              testMotor1.setPower(0.65);
              testMotor4.setPower(-0.65);
              sleep(200);
              testMotor2.setPower(0);
              testMotor3.setPower(0);
              testMotor1.setPower(0);
              testMotor4.setPower(0);
              yellowPixleServo.setPosition(0.15);
              sleep(500);
              } else {
                movementNum = 11;
              }
              
            break;
            
            case 9:
              moveToPosition(32, -23, Math.PI/-2);
              //sleep(1000);
              yellowPixleServo.setPosition(0.7);
              //sleep(20000);
            break;
            
            case 10:
              moveToPosition(32, -23, Math.PI/-2);
              sleep(200);
            break;
            
            case 11:
              moveToPosition(32, -49, 3);
            break;
            
            case 12:
              moveToPosition(32, -50, 3);
            break;
            //end of c&p m2
            case 13:
              moveToPosition(40, -50, 3);
            break;
            
            default:
              breakCondition = false;
              break;
            }
            
            if(failedTwice) {
              break;
            }
          }
    
  }
  
  
  
  
  
  
  
  
  
  
  
  
  
  
  
  
  
  
  
  
  //********************************************************************************************************************************************************
  // BEWARE BELLOW THIS LINE IS NOTHING BUT A WHOLE BUNCH OF NERD MATH AND STUFF. UNLESS YOU KNOW WHAT YOURE DOING, YOU SHOULD ONLY NEED TO EDIT ABOVE THIS
  //********************************************************************************************************************************************************
  
  public void calculateDeltaPosition() {
    
    //Calculate how much the encoders have changed
    //Converts encoder ticks to inches automatically. Simplify formula later
    
    int leftCurrentPosition = -testMotor2.getCurrentPosition();
    double deltaXLeft = -(leftCurrentPosition - encoderLeftLastPosition)  *  ((35*Math.PI)/ (8192 * 25.4)) ;
    encoderLeftLastPosition = leftCurrentPosition; //Left Encoder Value Called
    
    int rightCurrentPosition = -testMotor3.getCurrentPosition();
    double deltaXRight = (rightCurrentPosition -encoderRightLastPosition)*  ((35*Math.PI)/ (8192 * 25.4)) ; 
    encoderRightLastPosition = rightCurrentPosition; //Right Encoder Value Called
    
    int backCurrentPosition = testMotor1.getCurrentPosition();
    double deltaY = -(backCurrentPosition - encoderBackLastPosition)       * ((35*Math.PI)/ (8192 * 25.4)) ;
    encoderBackLastPosition =  backCurrentPosition; //Back Encoder Value Called
    
    //Calculate how much the robot has changed in its personal grid
    double headingChange = (deltaXLeft - deltaXRight)/L;
    double deltaRobotForward = (deltaXLeft + deltaXRight)/2;
    double deltaRobotSideways = deltaY - (F * headingChange);
    
    //translates personal grid to world grid
    robotWorldX -= (deltaRobotForward*Math.cos(robotWorldHeading) - deltaRobotSideways*Math.sin(robotWorldHeading));
    robotWorldY -= (deltaRobotSideways*Math.cos(robotWorldHeading) + deltaRobotForward*Math.sin(robotWorldHeading));
    robotWorldHeading += headingChange;
    
    
    /*
    if(IMUZerod && IMUCounter >= 50 ) {
      
      IMUCounter = 0;
      
      currentHeading = imu.getRobotOrientation(AxesReference.INTRINSIC, AxesOrder.ZXY, AngleUnit.RADIANS).firstAngle;
      
      if (currentHeading == 0.0) {
        IMUZerod = false;
      } else {
      
        deltaHeading = currentHeading - (robotWorldHeading%(2*Math.PI));
      
        if (deltaHeading < -Math.PI) {
          deltaHeading += (Math.PI*2);
        } else if (deltaHeading >= Math.PI) {
            deltaHeading -= (Math.PI*2);
        }
        
        if(deltaHeading > Math.PI) {
          
        } else {
          robotWorldHeading += deltaHeading;
        }
      }
    } else {
      IMUCounter++;
    } // */
  } 


//========================================================================
//Use for showing off and testing the ability to hold position
//========================================================================
/*
private void travelToAndHoldPosition(double targetX, double targetY, double targetH) {
    
    double forwardDrivingPower;
    double sideDrivingPower;
    double turningDrivingPower;
 
    double diffX;
    double diffY;
    double diffHeading;
    
    double lastDiffX = 0;
    double lastDiffY = 0;
    double lastDiffH = 0;
    
    double worldForwardPower = 0;
    double worldStrafePower= 0;
    double worldHeadingPower;
    
    double intgX = 0; 
    double intgY = 0;
    double intgH = 0;
    
    //double derX = 0;
    //double derY = 0;
    //double derH = 0;
    
    //long dt = System.currentTimeMillis();
    
    while (opModeIsActive()) {
    
    calculateDeltaPosition();
    
    diffX = targetX - robotWorldX;
    diffY = targetY - robotWorldY;
    diffHeading = targetH - robotWorldHeading;
    
    
    //This function acts so the robot takes the fastest path to the target, rather than the allowing it to rotate multiple times
    if (diffHeading >= Math.PI) {
      diffHeading = diffHeading - (Math.PI*2);
    } else if (diffHeading < -Math.PI) {
      diffHeading = diffHeading + (Math.PI*2);
    }
    
    
    if (Math.abs(diffX) < 2) intgX = intgX + diffX;
    else intgX = 0;
    if (Math.abs(diffY) < 2) intgY = intgY + diffY;
    else intgY = 0;
    
    if (Math.abs(diffHeading) < .5) {
      intgH = intgH + diffHeading ;
    }else {
      intgH = 0;
    }
    
    
    //if (Math.pow(Math.pow(diffY,  2) + Math.pow(diffX,  2), .5) < 2 && Math.abs(diffHeading) < .25) imuChecker = true;
    //else imuChecker = false
    
    //intgX = intgX + diffX; //* dt;
    //intgY = intgY + diffY; //* dt;
    
    
    /* uncomment this when we decide to fix D
    dt = ( System.currentTimeMillis() - dt); 
    
    derX = -(diffX - lastDiffX)/dt;
    derY = -(diffY - lastDiffY)/dt;
    derH = -(diffHeading - lastDiffH)/dt;
    
    lastDiffX = diffX;
    lastDiffY = diffY;
    lastDiffH = diffHeading;
    
    
    //This is the step where PID is evaluated
    worldForwardPower = (diffX/12) +(intgX/500);// + (derX*10000);
    worldStrafePower = (diffY/12) + (intgY/500);// + (derY*10000);
    worldHeadingPower = (diffHeading/1.8) +  (intgH/300);//+ (derH*800); 
    
    if(worldForwardPower > 1 ) worldForwardPower = 1;
    if(worldForwardPower < -1 ) worldForwardPower = -1;
    
    if(worldStrafePower > 1 ) worldStrafePower = 1;
    if(worldStrafePower < -1 ) worldStrafePower = -1;

    if(worldHeadingPower > 1) worldHeadingPower = 1;
    if(worldHeadingPower < -1) worldHeadingPower = -1;
    
    forwardDrivingPower = (worldForwardPower*Math.cos(robotWorldHeading) + worldStrafePower*Math.sin(robotWorldHeading));
    sideDrivingPower = (worldStrafePower*Math.cos(robotWorldHeading) - worldForwardPower*Math.sin(robotWorldHeading));
    turningDrivingPower = worldHeadingPower; 
    
    
    testMotor2.setPower(  ( (forwardDrivingPower - sideDrivingPower  ) - turningDrivingPower)   * .7);
    testMotor1.setPower( ( (forwardDrivingPower + sideDrivingPower ) + turningDrivingPower)    * .7);
    testMotor3.setPower(   ( (forwardDrivingPower + sideDrivingPower   ) - turningDrivingPower)  * .7);
    testMotor4.setPower(  ( (forwardDrivingPower - sideDrivingPower  ) + turningDrivingPower)   * .7);
    
    
    
    }
    
    testMotor2.setPower(0);
    testMotor1.setPower(0);
    testMotor3.setPower(0);
    testMotor4.setPower(0);
  } // */
  
  
  //Runs to position, holds for a second, and breaks
  private void moveToPosition(double targetX, double targetY, double targetH, int disabler, double limitsX, double limitsY) {
    
    double forwardDrivingPower;
    double sideDrivingPower;
    double turningDrivingPower;
 
    double diffX = targetX - robotWorldX;
    double diffY = targetY - robotWorldY;
    double diffHeading = targetH - robotWorldHeading;
    
    double lastDiffX = 0;
    double lastDiffY = 0;
    double lastDiffH = 0;
    
    double worldForwardPower = 0;
    double worldStrafePower= 0;
    double worldHeadingPower;
    
    double intgX = 0;
    double intgY = 0;
    double intgH = 0;
    
    double lastX = diffX;
    double lastY = diffY;
    int breakCounter = 0;
    
    //double derX = 0;
    //double derY = 0;
    //double derH = 0;
    
    //long dt = System.currentTimeMillis();
    
    long StartTime = System.currentTimeMillis();
    
    /*
    if the difference in x is less than .5 and greater than -.5, do
    
    but if the disabler = 1, disregard x > .5
    
    */
    
    
    while ( ( ( ( (diffX > limitsX) && (disabler != 1) ) || (diffX < -limitsX && (disabler != 2) ) ) ||  ( ( (diffY > limitsY) && (disabler != 3) ) || (diffY < -limitsY && (disabler != 4) ) ) || (Math.abs(diffHeading) > .15)  ) && opModeIsActive()) {
    
    
    calculateDeltaPosition();
    
    diffX = targetX - robotWorldX;
    diffY = targetY - robotWorldY;
    diffHeading = targetH - robotWorldHeading;
    
    /*
    if( (breakCounter >= 10)) {
      breakCounter = 0;
      if (StartTime+3000 < System.currentTimeMillis() ) {
        if (failedOnce) {
          movementNum--;
          failedTwice = true;
          break;
        } else {
          movementNum--;
          failedOnce = true;
          break;
        }
      }
    } else {
      breakCounter++;
    } */
    
    
    //This function acts so the robot takes the fastest path to the target, rather than the allowing it to rotate multiple times
    if (diffHeading >= Math.PI) {
      diffHeading = diffHeading - (Math.PI*2);
    } else if (diffHeading < -Math.PI) {
      diffHeading = diffHeading + (Math.PI*2);
    }
    
    
    if (Math.abs(diffX) < 3) intgX = intgX + diffX;
    else intgX = 0;
    if (Math.abs(diffY) < 3) intgY = intgY + diffY;
    else intgY = 0;
    
    if (Math.abs(diffHeading) < .5) {
      intgH = intgH + diffHeading ;
    }else {
      intgH = 0;
    }
    
    
    //if (Math.pow(Math.pow(diffY,  2) + Math.pow(diffX,  2), .5) < 2 && Math.abs(diffHeading) < .25) imuChecker = true;
    //else imuChecker = false
    
    //intgX = intgX + diffX; //* dt;
    //intgY = intgY + diffY; //* dt;
    
    
    /* uncomment this when we decide to fix D
    dt = ( System.currentTimeMillis() - dt); 
    
    derX = -(diffX - lastDiffX)/dt;
    derY = -(diffY - lastDiffY)/dt;
    derH = -(diffHeading - lastDiffH)/dt;
    
    lastDiffX = diffX;
    lastDiffY = diffY;
    lastDiffH = diffHeading;
    */
    
    //This is the step where PID is evaluated
    worldForwardPower = (diffX/12) +(intgX/170);// + (derX*10000);
    worldStrafePower = (diffY/12) + (intgY/170);// + (derY*10000);
    worldHeadingPower = (diffHeading/1.8) +  (intgH/30);//+ (derH*800);
    
    if(worldForwardPower > 1 ) worldForwardPower = 1;
    if(worldForwardPower < -1 ) worldForwardPower = -1;
    
    if(worldStrafePower > 1 ) worldStrafePower = 1;
    if(worldStrafePower < -1 ) worldStrafePower = -1;

    if(worldHeadingPower > 1) worldHeadingPower = 1;
    if(worldHeadingPower < -1) worldHeadingPower = -1;
    
    forwardDrivingPower = (worldForwardPower*Math.cos(robotWorldHeading) + worldStrafePower*Math.sin(robotWorldHeading));
    sideDrivingPower = (worldStrafePower*Math.cos(robotWorldHeading) - worldForwardPower*Math.sin(robotWorldHeading));
    turningDrivingPower = worldHeadingPower; 
    
    
    testMotor2.setPower(  ( (forwardDrivingPower - sideDrivingPower  ) - turningDrivingPower)   * .85);
    testMotor1.setPower( ( (forwardDrivingPower + sideDrivingPower ) + turningDrivingPower)    * .85);
    testMotor3.setPower(   ( (forwardDrivingPower + sideDrivingPower   ) - turningDrivingPower)  * .85);
    testMotor4.setPower(  ( (forwardDrivingPower - sideDrivingPower  ) + turningDrivingPower)   * .85);
    
    
    }
    
    movementNum++;
    testMotor2.setPower(0);
    testMotor1.setPower(0);
    testMotor3.setPower(0);
    testMotor4.setPower(0);
  }
  
  private void moveToPosition(double targetX, double targetY, double targetH) {
    moveToPosition(targetX, targetY, targetH, 0, 1, 1);
  }
  
  private void initTfod() {
    TfodProcessor.Builder myTfodProcessorBuilder;
    VisionPortal.Builder myVisionPortalBuilder;
    VisionPortal myVisionPortal;

    // First, create a TfodProcessor.Builder.
    myTfodProcessorBuilder = new TfodProcessor.Builder();
    // Set the name of the file where the model can be found.
    myTfodProcessorBuilder.setModelFileName("model_20240119_124858.tflite");
    // Set the full ordered list of labels the model is trained to recognize.
    myTfodProcessorBuilder.setModelLabels(JavaUtil.createListWith("Barrel"));
    // Set the aspect ratio for the images used when the model was created.
    myTfodProcessorBuilder.setModelAspectRatio(18 / 9);
    // Create a TfodProcessor by calling build.
    myTfodProcessor = myTfodProcessorBuilder.build();
    // Next, create a VisionPortal.Builder and set attributes related to the camera.
    myVisionPortalBuilder = new VisionPortal.Builder();
    if (USE_WEBCAM) {
      // Use a webcam.
      myVisionPortalBuilder.setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"));
    } else {
      // Use the device's back camera.
      myVisionPortalBuilder.setCamera(BuiltinCameraDirection.BACK);
    }
    // Add myTfodProcessor to the VisionPortal.Builder.
    myVisionPortalBuilder.addProcessor(myTfodProcessor);
    // Create a VisionPortal by calling build.
    myVisionPortal = myVisionPortalBuilder.build();
  }
  
  private void telemetryTfod() {
    List<Recognition> myTfodRecognitions;
    Recognition myTfodRecognition;
    float x;

    // Get a list of recognitions from TFOD.
    myTfodRecognitions = myTfodProcessor.getRecognitions();
    telemetry.addData("# Objects Detected", JavaUtil.listLength(myTfodRecognitions));
    telemetry.addData(">", getRuntime());
    telemetry.update();
    // Iterate through list and call a function to
    // display info for each recognized object.
    for (Recognition myTfodRecognition_item : myTfodRecognitions) {
      myTfodRecognition = myTfodRecognition_item;
      if (myTfodRecognition.getLabel().equals("Barrel")) { //TannerHere
        x = (myTfodRecognition.getLeft() + myTfodRecognition.getRight()) / 2;
        if (x > 400) {
          pathToRun = 3;
        } else if (x > 200 && x < 399) {
          pathToRun = 2;
        } else {
          pathToRun = 1;
        }
      }
    }
    if (getRuntime() > 2) {
      pathToRun = 2;
    }
  }
  
}
