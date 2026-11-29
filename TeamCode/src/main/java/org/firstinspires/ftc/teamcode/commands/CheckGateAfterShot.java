package org.firstinspires.ftc.teamcode.commands;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.Gate;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

/**
 * Checks that the gate came back to its closed stop after a shot and makes one clearing attempt
 * when it did not.
 *
 * <p>Sequence: close the gate, wait for the servo to travel, then judge the closed stop. If the
 * gate is not closed, open it, reverse the intake and preshooter so the stuck pollen is pushed
 * back out, close the gate again and judge once more. Either way the command ends with the intake
 * and preshooter stopped and the gate commanded closed.
 *
 * <p>Without the Axon feedback wire the verdict is only the last commanded position, which a
 * stalled gate still reports as closed; {@link #CLEAR_WITHOUT_FEEDBACK} then clears after every
 * shot instead of pretending to detect a fault.
 */
@Configurable
public final class CheckGateAfterShot extends CommandBase {
    /** Time for the gate servo to travel from one stop to the other. */
    public static int GATE_TRAVEL_MS = 300;
    /** Time to run the intake and preshooter in reverse while the gate is open. */
    public static int CLEAR_REVERSE_MS = 250;
    /** With no gate feedback, clear after every shot; a clean shot also expels a ball. */
    public static boolean CLEAR_WITHOUT_FEEDBACK = false;

    private enum Phase { SETTLING, OPENING, REVERSING, RECHECKING, DONE }

    private final Gate gate;
    private final Intake intake;
    private final Shooter shooter;
    private final ElapsedTime timer = new ElapsedTime();
    private Phase phase;
    private String status;

    public CheckGateAfterShot(Gate gate, Intake intake, Shooter shooter) {
        this.gate = gate;
        this.intake = intake;
        this.shooter = shooter;
        addRequirements(gate, intake, shooter);
        phase = Phase.DONE;
        status = "idle";
    }

    @Override
    public void initialize() {
        intake.stop();
        shooter.stopPreshooter();
        gate.close();
        timer.reset();
        if (gate.needsCloseCheck()) {
            gate.beginCloseCheck();
            phase = Phase.SETTLING;
            status = "checking closed position";
        } else {
            phase = Phase.DONE;
            status = "no check needed";
        }
    }

    @Override
    public void execute() {
        switch (phase) {
            case SETTLING:
                if (verdictReady()) {
                    boolean closed = gate.verifyClosed();
                    if (closed && !clearAnyway()) {
                        finish("closed");
                    } else {
                        // Open first so whatever blocks the gate can leave through it.
                        gate.open();
                        phase = Phase.OPENING;
                        status = clearAnyway() ? "no feedback - clearing anyway"
                                : "not closed - opening to clear";
                        timer.reset();
                    }
                }
                break;
            case OPENING:
                if (travelElapsed()) {
                    intake.runOuttake();
                    shooter.preshooterForOuttake();
                    phase = Phase.REVERSING;
                    status = "reversing intake and preshooter";
                    timer.reset();
                }
                break;
            case REVERSING:
                if (timer.milliseconds() >= Math.max(0, CLEAR_REVERSE_MS)) {
                    intake.stop();
                    shooter.stopPreshooter();
                    gate.close();
                    phase = Phase.RECHECKING;
                    status = "closing again";
                    timer.reset();
                }
                break;
            case RECHECKING:
                if (verdictReady()) {
                    finish(gate.verifyClosed() ? "cleared, closed again" : "still not closed - inspect");
                }
                break;
            case DONE:
                break;
        }
    }

    @Override
    public boolean isFinished() {
        return phase == Phase.DONE;
    }

    @Override
    public void end(boolean interrupted) {
        // Also runs on interrupt or a thrown execute(), so the mechanism never keeps reversing.
        intake.stop();
        shooter.stopPreshooter();
        gate.close();
    }

    /** Human-readable phase or outcome for the driver station telemetry. */
    public String getStatus() {
        return status;
    }

    // A commanded verdict is already known; a measured one needs the servo to arrive first.
    private boolean verdictReady() {
        return !gate.awaitsTravel() || travelElapsed();
    }

    private boolean travelElapsed() {
        return timer.milliseconds() >= Math.max(0, GATE_TRAVEL_MS);
    }

    private boolean clearAnyway() {
        return CLEAR_WITHOUT_FEEDBACK && !gate.hasFeedback();
    }

    private void finish(String result) {
        intake.stop();
        shooter.stopPreshooter();
        gate.close();
        phase = Phase.DONE;
        status = result;
    }
}
