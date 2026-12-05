using UnityEngine;
using UnityEngine.SceneManagement;

namespace SimFlake.Net
{
    /// <summary>
    /// Names for things in a world that are the same on every machine running the same build: the path of names from the
    /// scene root (a repeated name gets "#k", its rank among siblings of that name, as in <see cref="NetRover.PathOf"/>).
    /// Worlds are built by the same builders, so props, keys and knobs have the same paths everywhere.
    /// </summary>
    public static class NetPaths
    {
        public static string Of(Transform t)
        {
            if (t == null) return "";
            var root = t.root;
            int rank = 0;
            var scene = t.gameObject.scene;
            if (scene.IsValid())
                foreach (var r in scene.GetRootGameObjects())
                {
                    if (r.transform == root) break;
                    if (r.name == root.name) rank++;
                }
            string head = rank > 0 ? NetRover.Part(root.name) + "#" + rank : NetRover.Part(root.name);
            string rest = NetRover.PathOf(t, root);
            return rest.Length > 0 ? head + "/" + rest : head;
        }

        /// <summary>The transform at <paramref name="path"/> in the active scene, or null.</summary>
        public static Transform Find(string path)
        {
            if (string.IsNullOrEmpty(path)) return null;
            int slash = path.IndexOf('/');
            string head = slash < 0 ? path : path.Substring(0, slash), rest = slash < 0 ? "" : path.Substring(slash + 1);
            string name = head; int rank = 0;
            int hash = head.LastIndexOf('#');
            if (hash > 0 && int.TryParse(head.Substring(hash + 1), out rank)) name = head.Substring(0, hash);
            int seen = 0;
            foreach (var r in SceneManager.GetActiveScene().GetRootGameObjects())
            {
                if (NetRover.Part(r.name) != name) continue;
                if (seen++ != rank) continue;
                return NetRover.Find(r.transform, rest);
            }
            return null;
        }

        /// <summary>32-bit FNV-1a of a path: the id snapshots use instead of the path.</summary>
        public static uint Hash(string s)
        {
            uint h = 2166136261;
            foreach (char c in s) { h ^= c; h *= 16777619; }
            return h;
        }
    }
}
