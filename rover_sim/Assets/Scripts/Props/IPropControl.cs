using System;

/// <summary>
/// A lander control with a state worth reporting (locks, buttons, switches, knobs, the valve): sim-only ground truth for scoring
/// and rewards (<see cref="LanderRos"/>), tests and the HUD. <see cref="ControlPosition"/> is the joint coordinate (rad for turning
/// parts, m for sliding ones); <see cref="ControlState"/> a short word ("on", "open", "turned", ...).
/// </summary>
public interface IPropControl
{
    string ControlName { get; }
    float ControlPosition { get; }
    string ControlState { get; }
    /// <summary>(control, new state) on every change of <see cref="ControlState"/>.</summary>
    event Action<IPropControl, string> StateChanged;
}
