package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/** 手动摆位的 Axon Mini MK2 云台。只在 START 时发送一次位置指令。 */
@Configurable
public final class Turret extends SubsystemBase {
    public static boolean REVERSED = false;
    public static String FEEDBACK_NAME = "turretFeedback";
    // 在当前舵机方向下实测两端电压。未填写时保持释放。
    public static double VOLTS_AT_POSITION_005 = -1.0;
    public static double VOLTS_AT_POSITION_095 = -1.0;
    private static final double MIN_POSITION = 0.05;
    private static final double MAX_POSITION = 0.95;
    private final ServoImplEx turret;
    private final AnalogInput feedback;
    private double heldPosition = Double.NaN;

    public Turret(HardwareMap hardwareMap) {
        turret = hardwareMap.get(ServoImplEx.class, "turret");
        release();
        turret.setPwmRange(new PwmControl.PwmRange(500, 2500));
        turret.setDirection(REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        feedback = hardwareMap.tryGet(AnalogInput.class, FEEDBACK_NAME);
    }

    public void release() {
        turret.setPwmDisable();
    }

    private double feedbackVolts() {
        return feedback == null ? Double.NaN : feedback.getVoltage();
    }

    // 只在实测的连续电压区间内插值，支持电压随角度增大或减小。
    private double positionFromVolts(double volts) {
        double start = VOLTS_AT_POSITION_005;
        double end = VOLTS_AT_POSITION_095;
        if (feedback == null || !Double.isFinite(volts) || !Double.isFinite(start)
                || !Double.isFinite(end) || start == end || Math.min(start, end) < 0
                || Math.max(start, end) > feedback.getMaxVoltage()
                || volts < Math.min(start, end) || volts > Math.max(start, end)) {
            return Double.NaN;
        }
        double fraction = (volts - start) / (end - start);
        return MIN_POSITION + fraction * (MAX_POSITION - MIN_POSITION);
    }

    public void showPlacement(Telemetry telemetry) {
        double volts = feedbackVolts();
        telemetry.addData("Turret feedback (V)", volts);
        telemetry.addData("Turret", Double.isFinite(positionFromVolts(volts))
                ? "Place by hand; START holds this position" : "Released - check analog input and calibration");
    }

    public void holdCurrentPosition() {
        hold(positionFromVolts(feedbackVolts()));
    }

    public void hold(double position) {
        if (Double.isFinite(position) && position >= 0 && position <= 1) {
            turret.setPosition(position);
            turret.setPwmEnable();
            heldPosition = position;
        }
    }

    public double getHeldPosition() {
        return heldPosition;
    }

    public String getHoldStatus() {
        return Double.isFinite(heldPosition) ? "holding " + heldPosition : "released - no valid position";
    }
}
