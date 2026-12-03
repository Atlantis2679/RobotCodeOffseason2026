package frc.robot;

public final class RobotMap {
  public static final class ModuleFL {
    public final static int DRIVE_MOTOR_ID = 0;
    public final static int TURN_MOTOR_ID = 1;
    public final static int CAN_CODER_ID = 10;
  }

  public static final class ModuleFR {
    public final static int DRIVE_MOTOR_ID = 2;
    public final static int TURN_MOTOR_ID = 3;
    public final static int CAN_CODER_ID = 11;
  }

  public static final class ModuleBL {
    public final static int DRIVE_MOTOR_ID = 4;
    public final static int TURN_MOTOR_ID = 5;
    public final static int CAN_CODER_ID = 12;
  }

  public static final class ModuleBR {
    public final static int DRIVE_MOTOR_ID = 6;
    public final static int TURN_MOTOR_ID = 7;
    public final static int CAN_CODER_ID = 13;
  }

  public static final class Controllers {
    public static final int DRIVER_PORT = 0;
    public static final int OPERATOR_PORT = 1;
  }

  public static final class CANBUS {
    public static final int ROLLER_ID = 41;

    public static final int SLAPTAKE_ID = 40;

    public static final int FLYWHEEL1_ID = 20;  // Leader
    public static final int FLYWHEEL2_ID = 21;  // Followers:
    public static final int FLYWHEEL3_ID = 22;
    public static final int FLYWHEEL4_ID = 23;

    public static final int HOOD_ID = 24;

    public static final int HOPPER_ID = 30;
    public static final int FEEDER_ID = 31;

    public static final int CANANDGYRO_ID = 14;
  }

  public static final class DIO {
    public static final int SLAPTAKE_ENCODER_ID = 0;
    public static final int HOOD_RELATIVE_A_ENCODER_ID = 9;
    public static final int HOOD_RELATIVE_B_ENCODER_ID = 9;
    public static final int HOOD_ABSOLUTE_ENCODER_ID = 9;
  }
}