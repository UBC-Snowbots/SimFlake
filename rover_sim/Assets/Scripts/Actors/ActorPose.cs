using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// A pose the astronaut holds with its own arms (pose wheel, hold T; SimMenuActors). Like an item it only says where
/// the hands go (<see cref="ActorItem.HandTarget"/>, in the body's frame); the body's arms do it by IK, so the rover's
/// cameras see it exactly as the player does. Legs keep walking, so a pose can be held on the move.
/// Add a pose: subclass, add it to <see cref="All"/> (the wheel has 8 places; taunts can go here too).
/// </summary>
public abstract class ActorPose
{
    public abstract string Name { get; }
    public abstract void Targets(AstronautController body, ref ActorItem.HandTarget right, ref ActorItem.HandTarget left);

    public static readonly List<ActorPose> All = new List<ActorPose> { new RoverArmPose() };

    /// <summary>A point / direction in the body's frame (x right, y up from the feet, z forward) to world.</summary>
    protected static Vector3 P(AstronautController b, float x, float y, float z) => b.transform.TransformPoint(new Vector3(x, y - b.Crouch * b.crouchHipDrop, z));
    protected static Vector3 D(AstronautController b, float x, float y, float z) => b.transform.TransformDirection(new Vector3(x, y, z)).normalized;
}

/// <summary>
/// The UBC Rover team pose: the right forearm stands up in front of the chest with the fist bent down like the arm's
/// gripper, the left forearm lies flat across the body under the right elbow like the chassis.
/// </summary>
public class RoverArmPose : ActorPose
{
    public override string Name => "ROVER ARM";

    public override void Targets(AstronautController b, ref ActorItem.HandTarget right, ref ActorItem.HandTarget left)
    {
        // right: wrist up at shoulder height in front, elbow straight below it, fist hanging forward-down
        right = new ActorItem.HandTarget
        {
            active = true, ik = true, grip = 1f,
            position = P(b, 0.15f, 1.53f, 0.24f),
            fingers = D(b, 0f, -1f, 0.5f), thumb = D(b, -1f, 0f, 0f),
            hasPole = true, pole = P(b, 0.2f, 0.9f, 0.4f),
        };
        // left: forearm across the belly, flat hand under the right elbow, palm down, fingers to the right
        left = new ActorItem.HandTarget
        {
            active = true, ik = true, grip = 0.1f,
            position = P(b, 0.05f, 1.2f, 0.25f),
            fingers = D(b, 1f, 0f, 0.1f), thumb = D(b, 0f, 0f, -1f),
            hasPole = true, pole = P(b, -0.45f, 1.0f, 0.1f),
        };
    }
}
