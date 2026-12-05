using System;
using System.Collections.Generic;
using UnityEngine;

namespace SimFlake.Ros
{
    /// <summary>
    /// "Does any ROS node subscribe to this topic?" via rosapi's /rosapi/subscribers (rosapi_node is started next to
    /// rosbridge by <see cref="RosBridgeLauncher"/>). Sensor cameras use it to skip rendering when nobody listens.
    /// Each topic that is asked about is polled every <see cref="PollInterval"/> s while connected (polling is driven by
    /// the HasSubscribers calls themselves, so main thread only). When the answer is unknown (no answer yet, rosapi
    /// missing or erroring, last answer too old) it says TRUE, so nothing breaks without rosapi.
    /// </summary>
    public static class RosTopicWatch
    {
        /// <summary>When true, cameras render whether or not anything subscribes.</summary>
        public static bool RenderWithoutSubscribers = false;

        public const float PollInterval = 2f;
        const float StaleAfter = 5f;      // an answer older than this (or a request unanswered this long) = unknown
        const float FailBackoff = 10f;    // after a service error, wait this long before asking again
        const string Service = "/rosapi/subscribers";

        [Serializable] class SubscribersValues { public string[] subscribers; }

        sealed class State
        {
            public bool hasSubs = true;
            public float answeredAt = -999f; // realtimeSinceStartup of the last good answer
            public float askedAt = -999f;
            public bool waiting;
        }

        static readonly Dictionary<string, State> topics = new Dictionary<string, State>();
        static float failedAt = -999f;
        static bool loggedFailure;

        /// <summary>True when some node (other than rosbridge/rosapi) subscribes to <paramref name="topic"/>, or when that
        /// isn't known. Call from the main thread.</summary>
        public static bool HasSubscribers(string topic)
        {
            if (RosConnection.Offline) return false;          // a network client: nothing is sent, nothing to render for
            if (string.IsNullOrEmpty(topic)) return true;
            if (!topics.TryGetValue(topic, out var st)) topics[topic] = st = new State();
            float now = Time.realtimeSinceStartup;

            if (Ros.Connected)
            {
                if (st.waiting && now - st.askedAt > StaleAfter) st.waiting = false; // lost (disconnect etc.): ask again
                if (!st.waiting && now - st.askedAt >= PollInterval && now - failedAt >= FailBackoff)
                {
                    st.askedAt = now;
                    st.waiting = Ros.CallService(Service, "{\"topic\":" + RosJson.Quote(topic) + "}",
                                                 (values, ok) => OnAnswer(topic, st, values, ok));
                }
            }

            if (now - st.answeredAt > StaleAfter) return true; // unknown
            return st.hasSubs;
        }

        static void OnAnswer(string topic, State st, string values, bool ok)
        {
            st.waiting = false;
            string[] subs = null;
            if (ok && values != null)
            {
                try { subs = JsonUtility.FromJson<SubscribersValues>(values)?.subscribers; }
                catch (Exception) { subs = null; }
            }
            if (subs == null)
            {
                failedAt = Time.realtimeSinceStartup;
                if (!loggedFailure)
                {
                    loggedFailure = true;
                    Debug.Log($"[ROS] {Service} not answering (is rosapi_node running?); cameras render even without subscribers.");
                }
                return;
            }
            bool any = false;
            foreach (var node in subs)
                if (!IsOurs(node)) { any = true; break; }
            if (any != st.hasSubs || st.answeredAt < 0)
                Debug.Log($"[ROS] {topic}: {(any ? "has subscribers, rendering" : "no subscribers, not rendering")}");
            st.hasSubs = any;
            st.answeredAt = Time.realtimeSinceStartup;
            loggedFailure = false;
        }

        // rosbridge (rosbridge_websocket / rosbridge_streams / any rosbridge_*) and rosapi are plumbing, not consumers.
        static bool IsOurs(string node)
        {
            if (string.IsNullOrEmpty(node)) return true;
            int slash = node.LastIndexOf('/');
            string bare = slash >= 0 ? node.Substring(slash + 1) : node;
            return bare.StartsWith("rosbridge", StringComparison.Ordinal) || bare.StartsWith("rosapi", StringComparison.Ordinal);
        }
    }
}
