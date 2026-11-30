using SimFlake.Ros;
using UnityEngine;

/// <summary>
/// Sim-only ground truth for a <see cref="KeyboardProp"/> (the real keyboard talks to the judges' computer, not to ROS):
///   <c>/sim/&lt;name&gt;/key</c>   std_msgs/String "&lt;key id&gt; down" / "&lt;key id&gt; up" for every contact change;
///   <c>/sim/&lt;name&gt;/typed</c> std_msgs/String, the text typed so far (after each character / backspace);
///   <c>/sim/&lt;name&gt;/clear</c> (sub) std_msgs/String, anything = empty the typed text (like the judges resetting the display).
/// For scoring and rewards while developing the typing autonomy (visual servoing, RL). Add it to the keyboard to use it.
/// </summary>
[RequireComponent(typeof(KeyboardProp))]
public class KeyboardRos : MonoBehaviour
{
    public string topicName = "keyboard";
    RosPublisher<std_msgs.msg.String> keyPub, typedPub;

    void Start()
    {
        var kb = GetComponent<KeyboardProp>();
        string root = "/sim/" + topicName.Trim('/');
        keyPub = Ros.Advertise<std_msgs.msg.String>(root + "/key");
        typedPub = Ros.Advertise<std_msgs.msg.String>(root + "/typed");
        Ros.Subscribe<std_msgs.msg.String>(root + "/clear", _ => kb.ClearTyped());
        kb.KeyEvent += (_, k, down) => keyPub.Publish(new std_msgs.msg.String { data = k.id + (down ? " down" : " up") });
        kb.TypedChanged += (_, s) => typedPub.Publish(new std_msgs.msg.String { data = s });
    }
}
