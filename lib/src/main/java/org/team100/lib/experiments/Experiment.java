package org.team100.lib.experiments;

/**
 * An experiment is something that can be selectively enabled.
 */
public enum Experiment {
    /**
     * Make chassis speeds feasible.
     * 
     * Advanced drivers prefer this to be off, which allows wheel slip.
     */
    UseSwerveLimiter("Make chassis speeds feasible"),
    /**
     * Flush network tables as often as possible.
     * 
     * Do not enable this experiment in competition!
     * You'll overwhelm the network and the RIO.
     */
    FlushOften("Flush network tables as often as possible"),
    /**
     * Ignore camera input.
     * 
     * Useful for testing and calibration.
     */
    IgnoreVision("Ignore camera input"),
    /** use a very soft noise model for vision input */
    HighVisionNoise("High vision noise"),
    /**
     * Skip velocity feedforward in steering.
     * 
     * This may reduce noise.
     */
    SteerWithoutVelocity("Skip velocity feedforward in steering"),
    /**
     * Use longitudinal dynamics, i.e. motor torque.
     */
    SwerveDynamicsLongitudinal("Use longitudinal dynamics, i.e. motor torque"),
    /**
     * Use lateral dynamics, i.e. slip angle.
     */
    SwerveDynamicsLateral("Use lateral dynamics, i.e. slip angle"),
    /**
     * Use only the gyro for rotation.
     * 
     * This is useful when there's no vision input to fix the gyro drift and/or
     * odometry noise, e.g. for practice without tags.
     */
    PerfectGyro("Use only the gyro for rotation"),
    /**
     * Use simulated camera in real robot.
     * 
     * Useful for testing real-robot localization without a physical camera
     * attached. The simulated camera is used by default in simulation.
     */
    SimulateCameras("Use simulated camera in real robot"),
    /**
     * Ignore Odometry.
     * 
     * Useful for testing vision.
     */
    IgnoreOdometry("Ignore odometry input"),
    /**
     * Use motor feedforward alone.
     * 
     * We almost always use outboard closed-loop control of position or
     * velocity. This experiment turns off the closed-loop controller,
     * much like turning the PID values to zero would do, and supplies
     * the motor with only the feedforward voltage. This mode is useful
     * for tuning feedforwards.
     */
    FeedForwardOnly("Use motor feedforward alone"),
    /**
     * Include friction feedforward.
     * 
     * Turn the others off to test friction alone.
     * This should be on by default.
     */
    IncludeFrictionFeedForward("Include friction feedforward"),
    /**
     * Include velocity feedforward.
     * 
     * Useful to see the effect of kE.
     * This should be on by default.
     */
    IncludeVelocityFeedForward("Include velocity feedforward"),
    /**
     * Include torque feedforward.
     * 
     * Useful to see the effect of dynamics.
     * This should be on by default.
     */
    IncludeTorqueFeedForward("Include torque feedforward"),
    /**
     * Impute velocity.
     * 
     * Use consecutive poses in the history to impute a velocity estimate,
     * instead of using the historical velocity directly. This is to
     * explore the use of imputed velocity with GTSAM.
     */
    ImputeVelocity("Impute velocity"),
    /**
     * Quiet.
     * 
     * Don't play music.
     */
    Quiet("Quiet"),
    /**
     * Publish simulated calibration targets orbiting the robot pose.
     */
    OrbitCalibration("Orbit Calibration"),
    /**
     * Publish *only* a single simulated tag, with an arbtrary pose.
     */
    SimulateHandheldTag("Simulate Handheld Tag");

    /** Show this at startup */
    public final String description;

    private Experiment(String description) {
        this.description = description;
    }
}
