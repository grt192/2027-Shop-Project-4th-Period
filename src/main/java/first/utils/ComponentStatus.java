package first.utils;

public class ComponentStatus {
    public enum MotorControlMode {
        Disabled,
        Follower,
        DutyCycle,
        Voltage,
        TorqueCurrent,
        Position,
        Velocity;
    }

    public enum EncoderHealth {
        Good,
        Marginal,
        Bad,
        Unknown
    }

    public enum BrakeMode {
        Coast,
        Brake,
        Unknown
    }
}
