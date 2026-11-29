package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.jetbrains.annotations.NotNull;

/**
 * Gate servo.
 *
 * <p>{@link Servo#getPosition()} returns the position the servo was last commanded to, not a
 * measurement, so it cannot reveal a gate that stalled on pollen. It is used as a command echo
 * when no feedback is wired. Real verification needs the Axon MINI MK2's fourth wire on an analog
 * input ({@code gateFeedback}): that voltage is the only measured gate position.
 */
@Configurable
public final class Gate extends SubsystemBase {
    // Placeholder positions in [0, 1]; tune for the mechanism in Panels.
    public static double OPEN_POSITION = 0.1;
    public static double CLOSED_POSITION = 0.4;

    // Analog input wired to the servo's fourth wire. Set the voltage measured with the gate held
    // at the closed stop; a negative value means "not calibrated", and only getPosition() is used.
    public static String FEEDBACK_NAME = "gateFeedback";
    public static double CLOSED_FEEDBACK_VOLTS = -1.0;
    public static double CLOSED_TOLERANCE_VOLTS = 0.15;
    // How far the last commanded position may sit from CLOSED_POSITION and still count as closed.
    public static double COMMANDED_TOLERANCE = 0.01;

    private final ServoImplEx gate;
    private final AnalogInput feedback;
    private boolean fedSinceCheck;
    private String closeCheckStatus;

    public Gate(@NotNull final HardwareMap hMap) {
        gate = hMap.get(ServoImplEx.class, "gate");
        // The Axon MINI MK2 documents a 500 us to 2500 us range; keep the full travel.
        gate.setPwmRange(new PwmControl.PwmRange(500, 2500));
        gate.setDirection(Servo.Direction.FORWARD);
        feedback = hMap.tryGet(AnalogInput.class, FEEDBACK_NAME);
        closeCheckStatus = hasFeedback() ? "awaiting shot" : "awaiting shot (no feedback, commanded only)";
        close();
    }

    public void open() {
        setPosition(OPEN_POSITION);
    }

    public void openForFeed() {
        open();
        fedSinceCheck = true;
    }

    /** True when a feed happened and the merged check still has to run. */
    public boolean needsCloseCheck() {
        return fedSinceCheck;
    }

    public void beginCloseCheck() {
        fedSinceCheck = false;
        closeCheckStatus = hasFeedback() ? "checking measured position" : "checking commanded position";
    }

    /**
     * Judges the closed stop once. The analog feedback is a measurement; without it this only
     * reports whether the closed position was the last thing commanded.
     */
    public boolean verifyClosed() {
        if (hasFeedback()) {
            double volts = feedback.getVoltage();
            boolean closed = Math.abs(volts - CLOSED_FEEDBACK_VOLTS) <= Math.abs(CLOSED_TOLERANCE_VOLTS);
            closeCheckStatus = (closed ? "closed" : "not closed") + " (" + formattedVolts(volts) + ")";
            return closed;
        }
        double commanded = getPosition();
        boolean closed = Double.isFinite(commanded) && Double.isFinite(COMMANDED_TOLERANCE)
                && Math.abs(commanded - CLOSED_POSITION) <= Math.abs(COMMANDED_TOLERANCE);
        closeCheckStatus = (closed ? "closed" : "not closed")
                + " (commanded " + formattedPosition(commanded) + ", no feedback)";
        return closed;
    }

    /** True when a real measurement is available, so the verdict needs the servo to travel first. */
    public boolean hasFeedback() {
        return feedback != null
                && Double.isFinite(CLOSED_FEEDBACK_VOLTS) && CLOSED_FEEDBACK_VOLTS >= 0.0
                && CLOSED_FEEDBACK_VOLTS <= feedback.getMaxVoltage()
                && Double.isFinite(CLOSED_TOLERANCE_VOLTS) && CLOSED_TOLERANCE_VOLTS > 0.0;
    }

    /** A measured verdict must wait for travel; a commanded one is already known. */
    public boolean awaitsTravel() {
        return hasFeedback();
    }

    public String getCloseCheckStatus() {
        return closeCheckStatus;
    }

    public void close() {
        setPosition(CLOSED_POSITION);
    }

    public void setPosition(double position) {
        gate.setPosition(Math.max(0.0, Math.min(1.0, position)));
    }

    /** Last commanded position, not a measurement of the servo angle. */
    public double getPosition() {
        return gate.getPosition();
    }

    private static String formattedVolts(double value) {
        return Double.isFinite(value) ? Math.round(value * 100.0) / 100.0 + " V" : "unreadable";
    }

    private static String formattedPosition(double value) {
        return Double.isFinite(value) ? String.valueOf(Math.round(value * 1000.0) / 1000.0) : "unreadable";
    }
}
