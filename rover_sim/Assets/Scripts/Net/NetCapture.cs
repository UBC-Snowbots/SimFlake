using UnityEngine;

namespace SimFlake.Net
{
    /// <summary>Runs after every other LateUpdate (animation, IK, items) so the host sends the poses that get drawn.</summary>
    [DefaultExecutionOrder(32000)]
    public class NetCapture : MonoBehaviour
    {
        void LateUpdate() { if (NetSession.Instance != null) NetSession.Instance.LateCapture(); }
    }
}
