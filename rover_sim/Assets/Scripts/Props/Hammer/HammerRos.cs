using SimFlake.Ros;
using UnityEngine;

/// <summary>
/// Sim-only ground truth for a <see cref="RockPickHammer"/> (nothing on the real course publishes this), for scoring and rewards
/// while developing Fetch (1.e.viii: lift it off the ground) and Give (1.e.x: put it down or drop it):
///   <c>/sim/&lt;name&gt;/pose</c>   geometry_msgs/PoseStamped at <see cref="rateHz"/>, frame <c>sim_world</c> (ENU, the scene's
///                                origin, 1 unit = 1 m). Position = the centre of mass; orientation: x along the handle toward the
///                                head, y toward the pick, z out of the side;
///   <c>/sim/&lt;name&gt;/lifted</c> std_msgs/Bool, true while the rover holds it off the ground (<see cref="RockPickHammer.Lifted"/>);
///                                on every change and once a second.
/// Add it to the hammer to use it.
/// </summary>
[RequireComponent(typeof(RockPickHammer))]
public class HammerRos : MonoBehaviour
{
    public string topicName = "hammer";
    public float rateHz = 10f;
    public const string Frame = "sim_world";

    RockPickHammer hammer;
    RosPublisher<geometry_msgs.msg.PoseStamped> posePub;
    RosPublisher<std_msgs.msg.Bool> liftedPub;
    float nextPose, nextLifted;

    void Start()
    {
        hammer = GetComponent<RockPickHammer>();
        string root = "/sim/" + topicName.Trim('/');
        posePub = Ros.Advertise<geometry_msgs.msg.PoseStamped>(root + "/pose");
        liftedPub = Ros.Advertise<std_msgs.msg.Bool>(root + "/lifted");
        hammer.LiftedChanged += (_, l) => { liftedPub.Publish(new std_msgs.msg.Bool { data = l }); nextLifted = Time.time + 1f; };
    }

    void FixedUpdate()
    {
        if (hammer == null || hammer.Body == null) return;
        if (Time.time >= nextPose)
        {
            nextPose = Time.time + 1f / Mathf.Max(rateHz, 0.1f);
            var p = RosFrames.UnityToEnu(hammer.Body.worldCenterOfMass);
            // body x = handle toward the head (+y local), z = the side (+z local): LookRotation(y, z) gives y = toward the pick
            var q = hammer.Body.rotation * Quaternion.LookRotation(Vector3.up, Vector3.forward);
            posePub.Publish(new geometry_msgs.msg.PoseStamped
            {
                header = RosTime.Header(Frame),
                pose = new geometry_msgs.msg.Pose { position = new geometry_msgs.msg.Point(p.x, p.y, p.z), orientation = RosFrames.UnityRotationToEnu(q) },
            });
        }
        if (Time.time >= nextLifted)
        {
            nextLifted = Time.time + 1f;
            liftedPub.Publish(new std_msgs.msg.Bool { data = hammer.Lifted });
        }
    }
}
