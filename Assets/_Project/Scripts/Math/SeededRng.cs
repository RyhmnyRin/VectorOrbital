namespace VectorOrbital.Math
{
    /// <summary>
    /// PRNG deterministik XorShift64* dengan seed tetap (default NIM: 251524026)
    /// untuk mengendalikan keacakan pada eksperimen Bab 4.7.
    /// </summary>
    public sealed class SeededRng
    {
        public const ulong DefaultSeed = 251524026UL;
        private ulong _state;

        public SeededRng(ulong seed = DefaultSeed)
        {
            _state = seed == 0UL ? DefaultSeed : seed;
        }

        public ulong NextUInt64()
        {
            ulong x = _state;
            x ^= x >> 12;
            x ^= x << 25;
            x ^= x >> 27;
            _state = x;
            return x * 2685821657736338717UL;
        }

        /// <summary>
        /// Mengembalikan bilangan acak seragam di interval [0, 1).
        /// </summary>
        public double NextDouble()
        {
            return (NextUInt64() >> 11) * (1.0 / (1UL << 53));
        }

        public double Range(double min, double max)
        {
            return min + (max - min) * NextDouble();
        }

        public Vec2D NextUnitVec2D()
        {
            double angle = Range(0.0, 2.0 * System.Math.PI);
            return new Vec2D(System.Math.Cos(angle), System.Math.Sin(angle));
        }
    }
}
