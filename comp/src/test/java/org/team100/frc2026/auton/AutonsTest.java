package org.team100.frc2026.auton;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.team100.frc2026.robot.Machinery;
import org.team100.lib.config.AnnotatedCommand;
import org.team100.lib.logging.LoggerFactory;
import org.team100.lib.logging.TestLoggerFactory;
import org.team100.lib.logging.TotalCurrentLog;
import org.team100.lib.logging.primitive.TestPrimitiveLogger;
import org.wpilib.tunable.MockTunableBackend;
import org.wpilib.tunable.TunableRegistry;

public class AutonsTest {
    private static final LoggerFactory log = new TestLoggerFactory(new TestPrimitiveLogger());
    private static final TotalCurrentLog currentLog = new TotalCurrentLog(log);

    @BeforeAll
    static void tunable() {
        // Stop the TunableRegistry complaining about a missing backend.
        TunableRegistry.registerBackend("", new MockTunableBackend());
    }

    @Test
    void testAll() {
        try (
                Machinery machinery = new Machinery(log, log, currentLog);
                Autons autons = new Autons(log, machinery)) {
            AnnotatedCommand cmd = autons.getAnnotated();
            assertEquals("NONE", cmd.name());
        }
    }

}
