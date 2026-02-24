package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "DonkeyKogProgram (Blocks to Java)")
public class DonkeyKogProgram extends LinearOpMode {

  private Servo purplePixleServo;
  private Servo yellowPixleServo;
  private DcMotor depositArmMotor;
  private Servo servo1black;
  private Servo servo2white;
  private Servo airplaneServo;
  private Servo airPlaneClampServo;
  private DcMotor testMotor2;
  private DcMotor testMotor3;
  private DcMotor testMotor1;
  private DcMotor testMotor4;
  private DcMotor colectionMotor;
  private CRServo barContinuousServo;
  private Servo armServo;
  private DcMotor leftHangMotor;
  private DcMotor rightHangMotor;

  /**
   * This function is executed when this OpMode is selected from the Driver Station.
   */
  @Override
  public void runOpMode() {
    purplePixleServo = hardwareMap.get(Servo.class, "purplePixleServo");
    yellowPixleServo = hardwareMap.get(Servo.class, "yellowPixleServo");
    depositArmMotor = hardwareMap.get(DcMotor.class, "depositArmMotor");
    servo1black = hardwareMap.get(Servo.class, "servo1(black)");
    servo2white = hardwareMap.get(Servo.class, "servo2(white)");
    airplaneServo = hardwareMap.get(Servo.class, "airplaneServo");
    airPlaneClampServo = hardwareMap.get(Servo.class, "airPlaneClampServo");
    testMotor2 = hardwareMap.get(DcMotor.class, "testMotor2");
    testMotor3 = hardwareMap.get(DcMotor.class, "testMotor3");
    testMotor1 = hardwareMap.get(DcMotor.class, "testMotor1");
    testMotor4 = hardwareMap.get(DcMotor.class, "testMotor4");
    colectionMotor = hardwareMap.get(DcMotor.class, "colectionMotor");
    barContinuousServo = hardwareMap.get(CRServo.class, "barContinuousServo");
    armServo = hardwareMap.get(Servo.class, "armServo");
    leftHangMotor = hardwareMap.get(DcMotor.class, "leftHangMotor");
    rightHangMotor = hardwareMap.get(DcMotor.class, "rightHangMotor");

    // Put initialization blocks here.
    purplePixleServo.setPosition(0.85);
    yellowPixleServo.setPosition(0.65);
    depositArmMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    servo1black.setPosition(0.35);
    servo2white.setPosition(0.335);
    airplaneServo.setPosition(0.45);
    airPlaneClampServo.setPosition(0.04);
    waitForStart();
    if (opModeIsActive()) {
      // Put run blocks here.
      while (opModeIsActive()) {
        // Put loop blocks here.
        // forward and backwards drive v
        testMotor2.setPower(0);
        testMotor3.setPower(0);
        testMotor1.setPower(0);
        testMotor4.setPower(0);
        if (gamepad1.left_stick_y >= 0.3) {
          testMotor2.setPower(0.6);
          testMotor3.setPower(0.6);
          if (gamepad1.right_stick_y >= 0.3) {
            testMotor1.setPower(-0.6);
            testMotor4.setPower(-0.6);
          } else if (gamepad1.right_stick_y <= -0.3) {
            testMotor1.setPower(0.6);
            testMotor4.setPower(0.6);
          }
        } else if (gamepad1.left_stick_y <= -0.3) {
          testMotor2.setPower(-0.6);
          testMotor3.setPower(-0.6);
          if (gamepad1.right_stick_y >= 0.3) {
            testMotor1.setPower(-0.6);
            testMotor4.setPower(-0.6);
          } else if (gamepad1.right_stick_y <= -0.3) {
            testMotor1.setPower(0.6);
            testMotor4.setPower(0.6);
          }
        } else if (gamepad1.right_stick_y >= 0.3) {
          testMotor1.setPower(-0.6);
          testMotor4.setPower(-0.6);
          if (gamepad1.left_stick_y >= 0.3) {
            testMotor2.setPower(0.6);
            testMotor3.setPower(0.6);
          } else if (gamepad1.left_stick_y <= -0.3) {
            testMotor2.setPower(-0.6);
            testMotor3.setPower(-0.6);
          }
        } else if (gamepad1.right_stick_y <= -0.3) {
          testMotor1.setPower(0.6);
          testMotor4.setPower(0.6);
          if (gamepad1.left_stick_y >= 0.3) {
            testMotor2.setPower(0.6);
            testMotor3.setPower(0.6);
          } else if (gamepad1.left_stick_y <= -0.3) {
            testMotor2.setPower(-0.6);
            testMotor3.setPower(-0.6);
          }
        }
        // forward and backwards drive ^
        // left and right strafe v
        if (gamepad1.left_trigger == 1) {
          testMotor2.setPower(1);
          testMotor3.setPower(-1);
          testMotor1.setPower(1);
          testMotor4.setPower(-1);
        } else if (gamepad1.right_trigger == 1) {
          testMotor2.setPower(-1);
          testMotor3.setPower(1);
          testMotor1.setPower(-1);
          testMotor4.setPower(1);
        }
        // left and right strafe ^
        // GP 1 ^
        // GP 2 v
        // colection v
        if (gamepad2.right_trigger == 1) {
          colectionMotor.setPower(-0.5);
          barContinuousServo.setPower(-0.9);
        } else if (gamepad2.left_trigger == 1) {
          colectionMotor.setPower(0.5);
          barContinuousServo.setPower(0.9);
        } else {
          colectionMotor.setPower(0);
          barContinuousServo.setPower(0);
        }
        // colection ^
        // pink is continuous, Servo white is servo1, black is servo 2
        // deposit arm up down v
        if (gamepad2.left_stick_y <= -1) {
          depositArmMotor.setPower(-0.55);
        } else if (gamepad2.left_stick_y < 0.3 && gamepad2.left_stick_y > -0.3) {
          depositArmMotor.setPower(-0.1);
        } else if (gamepad2.left_stick_y >= 1) {
          depositArmMotor.setPower(0.6);
        }
        // deposit arm up down ^
        // servo control v
        if (gamepad2.dpad_left) {
          armServo.setPosition(0.66);
        }
        if (gamepad2.dpad_down) {
          armServo.setPosition(0.68);
        }
        if (gamepad2.dpad_up) {
          armServo.setPosition(0.85);
        }
        // servo control ^
        // pinch servos v
        // black is servo 1 and white is 2
        if (gamepad2.cross) {
          servo2white.setPosition(0.5);
          servo1black.setPosition(0.2);
        }
        if (gamepad2.square) {
          servo2white.setPosition(0.335);
          servo1black.setPosition(0.35);
        }
        if (gamepad2.circle) {
          servo2white.setPosition(0.55);
          servo1black.setPosition(0.15);
        }
        if (gamepad2.triangle) {
          servo2white.setPosition(0);
          servo1black.setPosition(0.7);
        }
        // pinch servos ^
        // END GAME v
        // hanging arm v
        if (gamepad2.right_stick_y >= 1) {
          leftHangMotor.setPower(-1);
          rightHangMotor.setPower(-1);
        }
        if (gamepad2.right_stick_y == 0) {
          leftHangMotor.setPower(0);
          rightHangMotor.setPower(0);
        }
        if (gamepad2.right_stick_y <= -1) {
          leftHangMotor.setPower(1);
          rightHangMotor.setPower(1);
        }
        if (gamepad2.right_stick_y == 0) {
          leftHangMotor.setPower(0);
          rightHangMotor.setPower(0);
        }
        // hanging arm ^
        // airplane v
        if (gamepad2.touchpad) {
          airPlaneClampServo.setPosition(0.2);
          sleep(200);
          airplaneServo.setPosition(0.65);
        }
        // airplane ^
        // INCASE STUFF HITS FAN FAST AND HARD v
        if (gamepad1.circle) {
          purplePixleServo.setPosition(0);
          yellowPixleServo.setPosition(0);
        }
        if (gamepad1.cross) {
          purplePixleServo.setPosition(0.85);
          yellowPixleServo.setPosition(0.65);
        }
        if (gamepad1.guide || gamepad2.guide) {
          break;
        }
        // INCASE STUFF HITS FAN FAST AND HARD ^
      }
    }
  }
}
