using UnityEngine;

namespace SimFlake.Net
{
    /// <summary>
    /// Marks an object a network client shows on the host's behalf (the rover, other people's astronauts). Its scripts are
    /// off and its transforms come from the host's snapshots: <see cref="Freeze"/>.
    /// </summary>
    public class NetPuppetTag : MonoBehaviour
    {
        /// <summary>Turn <paramref name="root"/> into a puppet: every script and sound under it off (cameras and lights stay,
        /// so the rover's cameras can still be looked through). Physics is frozen client-wide (see NetSession), so the
        /// articulation bodies only hold the poses written into them. Safe to call again (scripts added since are caught).
        /// Sound emitters must go too: each one loops a constant clip that only its (now disabled) filter shapes.</summary>
        public static int Freeze(GameObject root)
        {
            if (root == null) return 0;
            if (!root.TryGetComponent(out NetPuppetTag _)) root.AddComponent<NetPuppetTag>();
            int n = 0;
            foreach (var mb in root.GetComponentsInChildren<MonoBehaviour>(true))
                if (!(mb is NetPuppetTag) && mb.enabled) { mb.enabled = false; n++; }
            foreach (var a in root.GetComponentsInChildren<AudioSource>(true))
                if (a.enabled) { a.enabled = false; n++; }
            return n;
        }
    }
}
