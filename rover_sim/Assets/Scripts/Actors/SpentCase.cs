using UnityEngine;

/// <summary>A spent shotgun case lying about (<see cref="ShotgunItem"/>): ticks when it lands and bounces
/// (<see cref="GunSounds.CaseLand"/>, a few times, louder when faster). On a network client <see cref="ShellFall"/> moves it and
/// makes the same sound at its bounces.</summary>
public class SpentCase : MonoBehaviour
{
    int hits;
    float last = -1f;

    void OnCollisionEnter(Collision c)
    {
        if (hits >= 4 || Time.time - last < 0.06f) return;
        hits++; last = Time.time;
        GunSounds.CaseLand(transform.position, c.relativeVelocity.magnitude);
    }
}
