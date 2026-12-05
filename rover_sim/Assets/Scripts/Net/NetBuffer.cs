using System;
using System.Text;
using UnityEngine;

namespace SimFlake.Net
{
    /// <summary>Little-endian message writer that reuses one growing buffer. Quantised helpers for poses:
    /// rotations as 4 x int16 (about 3e-5 of each component), small offsets as int16 millimetres (±32 m).</summary>
    public sealed class NetWriter
    {
        public byte[] Data = new byte[256];
        public int Length;

        public NetWriter Reset() { Length = 0; return this; }

        void Room(int n)
        {
            if (Length + n <= Data.Length) return;
            Array.Resize(ref Data, Math.Max(Data.Length * 2, Length + n));
        }

        public void U8(byte v) { Room(1); Data[Length++] = v; }
        public void Bool(bool v) => U8(v ? (byte)1 : (byte)0);
        public void U16(int v) { Room(2); Data[Length++] = (byte)v; Data[Length++] = (byte)(v >> 8); }
        public void I16(int v) => U16((ushort)(short)v);
        public void I32(int v) { Room(4); for (int i = 0; i < 4; i++) Data[Length++] = (byte)(v >> (8 * i)); }
        public void U32(uint v) => I32((int)v);
        public void F32(float v) => I32(BitConverter.SingleToInt32Bits(v));
        public void F64(double v) { long b = BitConverter.DoubleToInt64Bits(v); I32((int)b); I32((int)(b >> 32)); }

        public void Str(string s)
        {
            var b = Encoding.UTF8.GetBytes(s ?? "");
            U16(b.Length);
            Room(b.Length);
            Buffer.BlockCopy(b, 0, Data, Length, b.Length);
            Length += b.Length;
        }

        public void Vec3(Vector3 v) { F32(v.x); F32(v.y); F32(v.z); }

        public void Rot(Quaternion q)
        {
            if (q.w < 0) { q.x = -q.x; q.y = -q.y; q.z = -q.z; q.w = -q.w; }   // same rotation, keeps w >= 0
            float n = Mathf.Sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
            if (n < 1e-6f) { q = Quaternion.identity; n = 1; }
            I16(Mathf.RoundToInt(q.x / n * 32767)); I16(Mathf.RoundToInt(q.y / n * 32767));
            I16(Mathf.RoundToInt(q.z / n * 32767)); I16(Mathf.RoundToInt(q.w / n * 32767));
        }

        /// <summary>Offset within ±32 m to the millimetre (bone positions relative to their parent).</summary>
        public void SmallVec3(Vector3 v)
        {
            I16(Mathf.Clamp(Mathf.RoundToInt(v.x * 1000), -32767, 32767));
            I16(Mathf.Clamp(Mathf.RoundToInt(v.y * 1000), -32767, 32767));
            I16(Mathf.Clamp(Mathf.RoundToInt(v.z * 1000), -32767, 32767));
        }

        public byte[] ToArray() { var a = new byte[Length]; Buffer.BlockCopy(Data, 0, a, 0, Length); return a; }
    }

    /// <summary>Reads what <see cref="NetWriter"/> wrote. Reading past the end throws (a malformed or truncated message).</summary>
    public sealed class NetReader
    {
        byte[] data; int pos, end;

        public NetReader(byte[] d, int length) { Set(d, length); }
        public void Set(byte[] d, int length) { data = d; pos = 0; end = length; }
        public int Remaining => end - pos;

        void Need(int n) { if (pos + n > end) throw new FormatException("net message too short"); }

        public byte U8() { Need(1); return data[pos++]; }
        public bool Bool() => U8() != 0;
        public int U16() { Need(2); int v = data[pos] | data[pos + 1] << 8; pos += 2; return v; }
        public int I16() => (short)U16();
        public int I32() { Need(4); int v = data[pos] | data[pos + 1] << 8 | data[pos + 2] << 16 | data[pos + 3] << 24; pos += 4; return v; }
        public uint U32() => (uint)I32();
        public float F32() => BitConverter.Int32BitsToSingle(I32());
        public double F64() { long lo = (uint)I32(); long hi = I32(); return BitConverter.Int64BitsToDouble(lo | hi << 32); }

        public string Str()
        {
            int n = U16();
            Need(n);
            var s = Encoding.UTF8.GetString(data, pos, n);
            pos += n;
            return s;
        }

        public Vector3 Vec3() => new Vector3(F32(), F32(), F32());

        public Quaternion Rot()
        {
            var q = new Quaternion(I16() / 32767f, I16() / 32767f, I16() / 32767f, I16() / 32767f);
            float n = Mathf.Sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
            return n > 1e-6f ? new Quaternion(q.x / n, q.y / n, q.z / n, q.w / n) : Quaternion.identity;
        }

        public Vector3 SmallVec3() => new Vector3(I16() / 1000f, I16() / 1000f, I16() / 1000f);

        /// <summary>The bytes not read yet (copied).</summary>
        public byte[] Rest()
        {
            var a = new byte[end - pos];
            Buffer.BlockCopy(data, pos, a, 0, a.Length);
            pos = end;
            return a;
        }

        /// <summary><paramref name="n"/> bytes (copied).</summary>
        public byte[] Bytes(int n)
        {
            Need(n);
            var a = new byte[n];
            Buffer.BlockCopy(data, pos, a, 0, n);
            pos += n;
            return a;
        }
    }
}
