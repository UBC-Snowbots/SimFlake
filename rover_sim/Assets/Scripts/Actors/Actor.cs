using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// Something a person can take control of besides the rover: the astronaut now, later e.g. a judge or a team member
/// setting up the course. Tab (SimMenu) cycles rover -> each actor -> rover. While an actor is controlled it owns the
/// view camera and the WASD / mouse input; the rover keeps running (arrow keys and ROS still drive it).
/// </summary>
public abstract class Actor : MonoBehaviour
{
    public string displayName = "Actor";

    public static readonly List<Actor> All = new List<Actor>();
    /// <summary>The actor being controlled, or null (rover / free camera mode).</summary>
    public static Actor Current { get; private set; }

    /// <summary>The camera this actor is driving while controlled.</summary>
    protected Camera View { get; private set; }
    public bool IsControlled => Current == this;

    protected virtual void OnEnable() { if (!All.Contains(this)) All.Add(this); }
    protected virtual void OnDisable()
    {
        All.Remove(this);
        if (Current == this) Release();
    }

    /// <summary>Take control: the actor drives <paramref name="cam"/> until <see cref="Release"/>.</summary>
    public static void Control(Actor a, Camera cam)
    {
        if (Current == a) return;
        if (a != null && !a.CanControl) return;            // the dead stay dead
        if (Current != null) Current.Release();
        if (a == null || cam == null) return;
        Current = a;
        a.View = cam;
        a.OnControlled(cam);
    }

    public void Release()
    {
        if (Current != this) return;
        Current = null;
        OnReleased();
        View = null;
        Cursor.lockState = CursorLockMode.None;
        Cursor.visible = true;
    }

    /// <summary>The actor now owns <paramref name="cam"/> (other camera scripts are already disabled).</summary>
    protected abstract void OnControlled(Camera cam);
    protected abstract void OnReleased();

    /// <summary>Can someone take control of this actor (false once it is dead)?</summary>
    public virtual bool CanControl => true;

    /// <summary>Where a follow / overview camera should look.</summary>
    public virtual Vector3 Focus => transform.position + Vector3.up;

    /// <summary>Input is for this actor (controlled and the menu is closed).</summary>
    protected bool HasInput => IsControlled && !SimMenu.IsOpen;
}
