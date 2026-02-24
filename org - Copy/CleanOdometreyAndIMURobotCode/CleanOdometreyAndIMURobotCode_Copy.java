package org.CleanOdometreyAndIMURobotCode;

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



@Autonomous(name = "CleanOdometreyAndIMURobotCode")
public class CleanOdometreyAndIMURobotCode_Copy extends LinearOpMode {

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
  
  public final static double L = 13.4; //The length between encoders //TannerHere //[change]
  public final static double F = 6.7; //length between the axis of rotation and the parallel encoder //TannerHere //[change]
  
  public double robotWorldX = 0;
  public double robotWorldY = 0;
  public double robotWorldHeading = 0;
  
  public double encoderLeftLastPosition = 0;
  public double encoderRightLastPosition = 0;
  public double encoderBackLastPosition = 0;
  
  public int IMUCounter = 1;//was 1 *working on this
  public boolean IMUZerod = true;
  public double previousHeading = 0;
  public double IMUHeading;
  public double deltaHeading; //delta == the diffrence of
  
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
    testMotor3.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    testMotor4.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    testMotor2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    testMotor1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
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
    

    Initialize();
    //************************************************************************* */
    //ALMOST EVERYTHING ABOVE HERE IS ROBOT CASE DEPENDING ^^^^^^^^^^^^^^^^^^^^^^
    //************************************************************************* */
    waitForStart();
    
    if (opModeIsActive()) {
      
      resetRuntime();
      
      while (opModeIsActive()) {
        
        calculateDeltaPosition();
        
        telemetry.addData("X", robotWorldX);
        telemetry.addData("Y", robotWorldY);
        telemetry.addData("H", robotWorldHeading);
        telemetry.update();

        
        //moveToPosition(targetX, targetY, targetH, disabler (1 for x, 2 for -x, 3 for y, 4 for -y) , limitsX (typically .5), limitsY (typically .5) );
          
        calculateDeltaPosition(); 
        
        telemetryTfod();
        //**************************************** */
        //main stating work feild for bot
        //**************************************** */
        if (pathToRun == 1) {
          movementOne();
          sleep(30000);
        } else if (pathToRun == 2) {
          movementTwo();
          sleep(30000);
        } else if (pathToRun == 3) {
          movementThree();
          sleep(30000);
        }
      }
    }
  }

  //left line red close
  public void movementOne() {
    
    boolean breakCondition = true;
          
          while ( breakCondition && opModeIsActive() ) {
            switch(movementNum) {
            case 1:
              moveToPosition(0, -25, 0);
            break;
            
            case 2:
              moveToPosition(0, -25, Math.PI/2);
            break;
            
            case 3:
              moveToPosition(10, -25, Math.PI/2);
            break;
            
            case 4:
              moveToPosition(-1, -25, Math.PI/2, 0, 1.5, 1.5);
              purplePixleServo.setPosition(0);
              sleep(500);
            break;
            
            case 5:
              moveToPosition(-35, -31.5, Math.PI/2);
              purplePixleServo.setPosition(0.75);
            break;
            
            case 6:
              moveToPosition(-40, -31.5, Math.PI/2);
              
            break;

            case 7:
              if (getRuntime()  < 13){
              moveToPosition(-40, -31.5, Math.PI/2);
              testMotor2.setPower(-0.65);
              testMotor3.setPower(0.65);
              testMotor1.setPower(0.65);
              testMotor4.setPower(-0.65);
              sleep(250);
              testMotor2.setPower(0);
              testMotor3.setPower(0);
              testMotor1.setPower(0);
              testMotor4.setPower(0);
              yellowPixleServo.setPosition(0.15);
              sleep(500);
              } else {
                movementNum = 10;
              }
            break;
            
            case 8:
              moveToPosition(-38, -31.5, Math.PI/2, 0, 1.7, 1.7);
              yellowPixleServo.setPosition(0.7);
            break;
            
            case 9:
              moveToPosition(-38, -33, Math.PI/2, 0, 1.7, 1.7);
            break;
            
            case 10:
              moveToPosition(-38, -52, 0);
            break;
            
            case 11:
              moveToPosition(-38, -52, 0.2);
            break;
            
            case 12:
              moveToPosition(-45, -56, 0.2);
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
  
  
  //center line red close
  public void movementTwo() {
    
    boolean breakCondition = true;
          
          while ( breakCondition && opModeIsActive() ) {
            switch(movementNum) {
            case 1:
              moveToPosition( -2, -35, 0);
            break;
            
            case 2:
              moveToPosition( -2, -28, 0);
            break;
            
            case 3:
              purplePixleServo.setPosition(0);
              sleep(500);
              moveToPosition( -2, -20, 0, 0, 1.7, 1.7);
            break;

            case 4:
              moveToPosition( -2, -20, 0);
              purplePixleServo.setPosition(0.75);
            break;
            
            case 5:
              moveToPosition( -2, -20, 0, 0, 1.7, 1.7);
              //moveToPosition(-28, -20, 0);
            break;
            
            case 8
              
              //moveToPosition(-31, -22, Math.PI/2);
            break;
            
            case 7:
              if (getRuntime() < 13){
              moveToPosition(-38, -22, Math.PI/2);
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
                movementNum = 9;
              }
              
            break;
            
            case 8:
              moveToPosition(-39, -22, Math.PI/2);
              yellowPixleServo.setPosition(0.7);
            break;
            
            case 9:
              moveToPosition(-37, -48, 0);
            break;
            
            case 10:
              moveToPosition(-37, -50, 0.2);
            break;
            
            case 11:
              moveToPosition(-45, -50, 0.2);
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
  
  //right line red close
  public void movementThree() {
    
    boolean breakCondition = true;
          
          while ( breakCondition && opModeIsActive() ) {
            switch(movementNum) {
            case 1:
              moveToPosition(0, -10, 0);
            break;
            
            case 2:
              moveToPosition(-9.5, -26, 0);
            break;
            
            case 3:
              moveToPosition(-9.5, -26, 0);
            break;
            
            case 4:
              moveToPosition(-9.5, -20, 0, 0, 0.75, 0.75);
              purplePixleServo.setPosition(0);
              sleep(500);
            break;
            
            case 5:
              moveToPosition(-9.5, -10, 0);
            break;
            
            case 6:
              moveToPosition(-30, -18, Math.PI/2);
              purplePixleServo.setPosition(0.75);
            break;
            
            case 7:
              moveToPosition(-30, -18, Math.PI/2);
            break;
            
            case 8:
              if (getRuntime() < 13){
              moveToPosition(-35, -18, Math.PI/2);
              testMotor2.setPower(-0.65);
              testMotor3.setPower(0.65);
              testMotor1.setPower(0.65);
              testMotor4.setPower(-0.65);
              sleep(280);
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
              moveToPosition(-30, -18, Math.PI/2);
              yellowPixleServo.setPosition(0.7);
            break;
            
            case 10:
              moveToPosition(-30, -18, Math.PI/2);
              sleep(200);
            break;
            
            case 11:
              moveToPosition(-30, -44, 0);
            break;
            
            case 12:
              moveToPosition(-30, -45, 0.2);
            break;
            
            case 13:
              moveToPosition(-43, -46, 0.2);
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
    
    //*************************************************** */
    //IMU, needs work lamo
    //*************************************************** */
    /*
    if(IMUZerod && IMUCounter >= 50 ) {
      
      IMUCounter = 0;
      
      IMUHeading = imu.getRobotOrientation(AxesReference.INTRINSIC, AxesOrder.ZXY, AngleUnit.RADIANS).firstAngle;
      
      // nawr --> deltaHeading = IMUHeading - (robotWorldHeading % 180);  

      if (IMUHeading == 0.0) {
        IMUZerod = false;
      } else {
      
        //deltaHeading = IMUHeading - (robotWorldHeading%(2*Math.PI));
        deltaHeading = IMUHeading - (robotWorldHeading % (2*Math.PI));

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
    }
    */
  } 


//CHUNKY SMART FUNCTION
  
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
    
    
    while ( ( ( ( (diffX > limitsX) && (disabler != 1) ) || (diffX < -limitsX && (disabler != 2) ) ) ||  ( ( (diffY > limitsY) && (disabler != 3) ) 
    || (diffY < -limitsY && (disabler != 4) ) ) || (Math.abs(diffHeading) > .15 /*<--posibly subject to change however should stay close or exactlly this*/ )
      ) && opModeIsActive()) {
    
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
    
    
    if (Math.abs(diffX) < 3.5 /*<--num*/ ) intgX = intgX + diffX; //num is minumum power value useable by the bot
    else intgX = 0;
    if (Math.abs(diffY) < 3.5 /*<--num*/ ) intgY = intgY + diffY; //num is minumum power value useable by the bot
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
    //intigrul (determinds size of target pos) bigger the number the smaller the target pos [change]
    worldForwardPower = (diffX/12) +(intgX/150/*<--this number for X*/);      // + (derX*10000);
    worldStrafePower = (diffY/12) + (intgY/150/*<--this number for Y*/);      // + (derY*10000);
    worldHeadingPower = (diffHeading/1.8) +  (intgH/30/*<--this number for Heading (H)*/);     //+ (derH*800);
    
    if(worldForwardPower > 1 ) worldForwardPower = 1;
    if(worldForwardPower < -1 ) worldForwardPower = -1;
    
    if(worldStrafePower > 1 ) worldStrafePower = 1;
    if(worldStrafePower < -1 ) worldStrafePower = -1;

    if(worldHeadingPower > 1) worldHeadingPower = 1;
    if(worldHeadingPower < -1) worldHeadingPower = -1;
    
    forwardDrivingPower = (worldForwardPower*Math.cos(robotWorldHeading) + worldStrafePower*Math.sin(robotWorldHeading));
    sideDrivingPower = (worldStrafePower*Math.cos(robotWorldHeading) - worldForwardPower*Math.sin(robotWorldHeading));
    turningDrivingPower = worldHeadingPower; 
    
    
    testMotor2.setPower(  ( (forwardDrivingPower - sideDrivingPower) - turningDrivingPower )  * .72  ); //power max value [change]
    testMotor1.setPower(  ( (forwardDrivingPower + sideDrivingPower) + turningDrivingPower )  * .72  ); //power max value [change]
    testMotor3.setPower(  ( (forwardDrivingPower + sideDrivingPower) - turningDrivingPower )  * .72  ); //power max value [change]
    testMotor4.setPower(  ( (forwardDrivingPower - sideDrivingPower) + turningDrivingPower )  * .72  ); //power max value [change]
    
    
    }
    
    movementNum++;
    testMotor2.setPower(0);
    testMotor1.setPower(0);
    testMotor3.setPower(0);
    testMotor4.setPower(0);
  }
//END OF SMART CHUNKY GUY


//CONVENEICE GUYS

  private void moveToPosition(double targetX, double targetY, double targetH) {
    moveToPosition(targetX, targetY, targetH, 0, 1, 1); //The 1's are subject to change and they control the autofill size of the target zone
  }

  private void tokyoDrift(double targetX, double targetY, double targetH) {
    moveToPosition(targetX, targetY, targetH = (Math.PI/1.5), 0, 3, 3);
  }

//***************************************************************************************
//CAMERA STUFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFF
//***************************************************************************************


  private void initTfod() {
    TfodProcessor.Builder myTfodProcessorBuilder;
    VisionPortal.Builder myVisionPortalBuilder;
    VisionPortal myVisionPortal;

    // First, create a TfodProcessor.Builder.
    myTfodProcessorBuilder = new TfodProcessor.Builder();
    // Set the name of the file where the model can be found.

    //change to just one file bc it only usess last one//*************************************** *//actual change not just a coment
    myTfodProcessorBuilder.setModelFileName("model_20231206_081204.tflite"); //[change]
    myTfodProcessorBuilder.setModelFileName("model_20231206_081223.tflite"); //[change]
    myTfodProcessorBuilder.setModelFileName("model_20231206_081308.tflite"); //[change]
    // Set the full ordered list of labels the model is trained to recognize.
    myTfodProcessorBuilder.setModelLabels(JavaUtil.createListWith("", "", "Red Barel")); //[change]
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

      //this if, else if, else and seperate if are subject to change depending on what number of places we need to detect and where they are (camera X value from left to right is 0-600)

      if (myTfodRecognition.getLabel().equals("Red Barel")) { //TannerHere //[change]
        x = (myTfodRecognition.getLeft() + myTfodRecognition.getRight()) / 2;
        if (x > 400) {
          //right line red close
          pathToRun = 3;
        } else if (x > 200 && x < 399) {
          //center line red close
          pathToRun = 2;
        } else {
          //left line red close
          pathToRun = 1;
        }
      }
    }
    if (getRuntime() > 2) {
      pathToRun = 1;
    }
  }
  
}














//*********************************************************************************************************************************************
//EVERYTHING BEOND THIS LINE IS EXTRA TEST CODE, SO NO TOUCHY TOUCH
//*********************************************************************************************************************************************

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
  
