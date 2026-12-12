using System.Collections.Generic;
using System.Linq;
using SimFlake.Ros;
using UnityEngine;

/// <summary>
/// Sim-only ground truth for the mock lander's controls (nothing on the real course publishes this), for scoring and rewards
/// while developing the Equipment Servicing tasks (URC 2027 1.d.ii). Put it on the lander's root; it reports every
/// <see cref="IPropControl"/> under it (locks, buttons, switches, knobs, the valve) and the lock key:
///   <c>/sim/&lt;name&gt;/joint_states</c> sensor_msgs/JointState at <see cref="rateHz"/>: one entry per control, position in rad
///                     (turning parts, from their start / home) or m (button travel);
///   <c>/sim/&lt;name&gt;/events</c>       std_msgs/String "&lt;control&gt; &lt;state&gt;" on every change (e.g. "lock_2 turned",
///                     "valve open", "button_green pressed");
///   <c>/sim/&lt;name&gt;/key_pose</c>     geometry_msgs/PoseStamped of the key at <see cref="rateHz"/>, frame <c>sim_world</c> (ENU,
///                     scene origin): position = the barrel's tip, orientation x = the insertion axis, y = the nib side.
///   <c>/sim/&lt;name&gt;/tube_pose</c>, <c>cache_pose</c>, <c>coupler_pose</c> the same for the sample tube (its bottom), the cache (its
///                     base) and the hose's coupler (its mouth), if <see cref="also"/> holds them. Orientation: x = the object's
///                     own forward (the coupler: out of its mouth; the cache: away from its lock), z = its up.
/// </summary>
public class LanderRos : MonoBehaviour
{
    public string topicName = "lander";
    public float rateHz = 10f;
    [Tooltip("Course objects that aren't part of the lander (the cache, the hose): their controls are reported too.")]
    public Transform[] also = new Transform[0];
    public const string Frame = "sim_world";

    IPropControl[] controls = new IPropControl[0];
    RosPublisher<sensor_msgs.msg.JointState> jointPub;
    RosPublisher<std_msgs.msg.String> eventPub;
    RosPublisher<geometry_msgs.msg.PoseStamped> keyPub;
    readonly List<(Transform t, RosPublisher<geometry_msgs.msg.PoseStamped> pub)> poses = new List<(Transform, RosPublisher<geometry_msgs.msg.PoseStamped>)>();
    float next;

    void Start()
    {
        controls = GetComponentsInChildren<MonoBehaviour>().Concat(also.Where(t => t != null).SelectMany(t => t.GetComponentsInChildren<MonoBehaviour>())).OfType<IPropControl>().ToArray();
        string root = "/sim/" + topicName.Trim('/');
        jointPub = Ros.Advertise<sensor_msgs.msg.JointState>(root + "/joint_states");
        eventPub = Ros.Advertise<std_msgs.msg.String>(root + "/events");
        keyPub = Ros.Advertise<geometry_msgs.msg.PoseStamped>(root + "/key_pose");
        // the course's loose objects: the sample tube, the cache and the hose's coupler
        foreach (var t in also.Where(t => t != null))
        {
            foreach (var x in t.GetComponentsInChildren<SampleTube>()) poses.Add((x.transform, Ros.Advertise<geometry_msgs.msg.PoseStamped>(root + "/tube_pose")));
            foreach (var x in t.GetComponentsInChildren<CacheContainer>()) poses.Add((x.transform, Ros.Advertise<geometry_msgs.msg.PoseStamped>(root + "/cache_pose")));
            foreach (var x in t.GetComponentsInChildren<FuelHose>()) poses.Add((x.Coupler.transform, Ros.Advertise<geometry_msgs.msg.PoseStamped>(root + "/coupler_pose")));
        }
        foreach (var c in controls)
            c.StateChanged += (ctl, s) => eventPub.Publish(new std_msgs.msg.String { data = ctl.ControlName + " " + s });
    }

    void FixedUpdate()
    {
        if (Time.time < next) return;
        next = Time.time + 1f / Mathf.Max(rateHz, 0.1f);
        jointPub.Publish(new sensor_msgs.msg.JointState
        {
            header = RosTime.Header(Frame),
            name = controls.Select(c => c.ControlName).ToArray(),
            position = controls.Select(c => (double)c.ControlPosition).ToArray(),
            velocity = new double[0],
            effort = new double[0],
        });
        foreach (var (t, pub) in poses)
        {
            if (t == null) continue;
            var at = RosFrames.UnityToEnu(t.position);
            pub.Publish(new geometry_msgs.msg.PoseStamped
            {
                header = RosTime.Header(Frame),
                pose = new geometry_msgs.msg.Pose { position = new geometry_msgs.msg.Point(at.x, at.y, at.z), orientation = RosFrames.UnityRotationToEnu(t.rotation) },
            });
        }
        var key = TubularKey.All.FirstOrDefault(k => k != null && k.Body != null);
        if (key != null)
        {
            var p = RosFrames.UnityToEnu(key.Tip);
            // ROS body x = the key's insertion axis (+z local), y = the nib side (+y local)
            // (UnityRotationToEnu: Unity body z -> ROS x, body y -> ROS z, body -x -> ROS y; so body x = the key's -y)
            var q = key.transform.rotation * Quaternion.LookRotation(Vector3.forward, Vector3.right);
            keyPub.Publish(new geometry_msgs.msg.PoseStamped
            {
                header = RosTime.Header(Frame),
                pose = new geometry_msgs.msg.Pose { position = new geometry_msgs.msg.Point(p.x, p.y, p.z), orientation = RosFrames.UnityRotationToEnu(q) },
            });
        }
    }
}
