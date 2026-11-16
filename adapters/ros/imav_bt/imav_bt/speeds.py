"""Speed and acceleration knobs traj_gen exposes on the launch line."""

SPEEDS = {
    "v_gate": ("0.0", "Gate crossing speed [m/s]; 0 keeps the survey value."),
    "v_max": ("0.4", "Link cruise speed [m/s]."),
    "a_max": ("0.5", "Link acceleration limit [m/s^2]."),
    "v_descent": ("0.3", "Vertical speed for descents [m/s]."),
    "a_descent": ("0.5", "Vertical acceleration for descents [m/s^2]."),
    "yaw_rate": ("0.5", "Heading slew rate [rad/s]."),
}
