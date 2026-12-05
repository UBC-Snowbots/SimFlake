/// <summary>
/// A multiplayer client's copy of one of the host's sound sources (rover wheels, structure, arm steppers, keyboard, hammer):
/// a synth with the same voices whose targets come from the host (<see cref="SimFlake.Net.NetSoundClient"/>). No logic of
/// its own: the physics that drives the real one runs on the host.
/// </summary>
public class NetSoundEmitter : SoundEmitter
{
}
