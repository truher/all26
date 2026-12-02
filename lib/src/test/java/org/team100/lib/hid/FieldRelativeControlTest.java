package org.team100.lib.hid;

import java.util.Optional;

import org.junit.jupiter.api.Test;
import org.team100.lib.geometry.se2.VelocitySE2;
import org.team100.lib.testing.TestUtil;
import org.wpilib.driverstation.Alliance;

public class FieldRelativeControlTest {
    @Test
    void test0() {
        VelocitySE2 x = new VelocitySE2(0, 0, 0);
        Alliance a = Alliance.BLUE;
        VelocitySE2 y = FieldRelativeControl.forAlliance(x, () -> Optional.of(a));
        TestUtil.verify(new VelocitySE2(0, 0, 0), y);
    }

    @Test
    void test1() {
        VelocitySE2 x = new VelocitySE2(0, 0, 0);
        Alliance a = Alliance.RED;
        VelocitySE2 y = FieldRelativeControl.forAlliance(x, () -> Optional.of(a));
        TestUtil.verify(new VelocitySE2(0, 0, 0), y);
    }

    @Test
    void test2() {
        VelocitySE2 x = new VelocitySE2(1, 1, 1);
        Alliance a = Alliance.BLUE;
        VelocitySE2 y = FieldRelativeControl.forAlliance(x, () -> Optional.of(a));
        TestUtil.verify(new VelocitySE2(1, 1, 1), y);
    }

    @Test
    void test3() {
        VelocitySE2 x = new VelocitySE2(1, 1, 1);
        Alliance a = Alliance.RED;
        VelocitySE2 y = FieldRelativeControl.forAlliance(x, () -> Optional.of(a));
        TestUtil.verify(new VelocitySE2(-1, -1, 1), y);
    }
}
