package org.team100.lib.camera;

import java.util.HashMap;
import java.util.Map;

/**
 * Represents all the cameras. Offsets that used to be here are
 * now in Offsets.java.
 */
public enum Camera {
    // Front of bot
    CAMERA_2A("42ed4186e14abbaf"),
    // Side of bot
    COLOR_DETECT_1("8132c256f63bbb4e"),

    //
    // For unit tests.
    //
    TEST4("test4"),
    TEST5("test5"),

    //
    // For simulation: four directions, a bit off the floor.
    //
    SIM0("sim0"),
    SIM1("sim1"),
    SIM2("sim2"),
    SIM3("sim3"),
    // camera pointing along robot x axis.
    AT_X("atx"),
    //
    // Maybe used in tests?
    //
    UNKNOWN(null);

    private static Map<String, Camera> cameras = new HashMap<>();
    static {
        for (Camera i : Camera.values()) {
            cameras.put(i.m_serialNumber, i);
        }
    }
    private String m_serialNumber;

    private Camera(String serialNumber) {
        m_serialNumber = serialNumber;
    }

    public static Camera get(String serialNumber) {
        if (cameras.containsKey(serialNumber))
            return cameras.get(serialNumber);
        // throw new IllegalArgumentException(
        // String.format("unknown camera serial number: \s", serialNumber));
        System.out.println("#############################################");
        System.out.println("###");
        System.out.printf("### Unknown camera serial number: %s\n", serialNumber);
        System.out.println("###");
        System.out.println("#############################################");
        return UNKNOWN;
    }

    public String getSerial() {
        return m_serialNumber;
    }
}
