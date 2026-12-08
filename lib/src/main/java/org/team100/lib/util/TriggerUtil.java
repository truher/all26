package org.team100.lib.util;

import java.util.function.BooleanSupplier;

import org.wpilib.command2.Command;
import org.wpilib.command2.button.Trigger;

public class TriggerUtil {
    /** Start command on false->true, cancel on true->false. */
    public static Trigger whileTrue(BooleanSupplier condition, Command command) {
        return new Trigger(condition).whileTrue(command);
    }

    /** Start command on false->true. */
    public static Trigger onTrue(BooleanSupplier condition, Command command) {
        return new Trigger(condition).onTrue(command);
    }

    /** Start command on either false->true or true->false. */
    public static Trigger onChange(BooleanSupplier condition, Command command) {
        return new Trigger(condition).onChange(command);
    }
}
