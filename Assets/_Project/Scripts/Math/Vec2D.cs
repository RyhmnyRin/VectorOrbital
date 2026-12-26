using System;
using System.Globalization;

namespace VectorOrbital.Math
{
    /// <summary>
    /// Vektor Euclidean 2D (Topik T07: Vektor dan Operasi Dasarnya).
    /// Menggunakan tipe double agar presisi memenuhi toleransi numerik epsilon = 1e-6.
    /// </summary>
    public readonly struct Vec2D : IEquatable<Vec2D>
    {
        public readonly double X;
        public readonly double Y;

        public static readonly Vec2D Zero = new Vec2D(0.0, 0.0);
        public static readonly Vec2D UnitX = new Vec2D(1.0, 0.0);
        public static readonly Vec2D UnitY = new Vec2D(0.0, 1.0);

        public Vec2D(double x, double y)
        {
            X = x;
            Y = y;
        }

        public Vec2D Add(Vec2D other) => new Vec2D(X + other.X, Y + other.Y);

        public Vec2D Sub(Vec2D other) => new Vec2D(X - other.X, Y - other.Y);

        public Vec2D Scale(double scalar) => new Vec2D(X * scalar, Y * scalar);

        public double Dot(Vec2D other) => X * other.X + Y * other.Y;

        public double NormSq() => X * X + Y * Y;

        public double Norm() => System.Math.Sqrt(NormSq());

        /// <summary>
        /// Mengembalikan vektor satuan v / ||v||, atau (0, 0) jika ||v|| &lt; Epsilon (mencegah NaN).
        /// </summary>
        public Vec2D Normalize()
        {
            double n = Norm();
            if (n < MathConstants.Epsilon)
            {
                return Zero;
            }
            return new Vec2D(X / n, Y / n);
        }

        /// <summary>
        /// Membatasi panjang vektor agar tidak melebihi maxMagnitude (Relativistic Speed Cap).
        /// </summary>
        public Vec2D ClampMagnitude(double maxMagnitude)
        {
            if (maxMagnitude <= 0.0)
            {
                return Zero;
            }
            double n = Norm();
            if (n <= maxMagnitude || n < MathConstants.Epsilon)
            {
                return this;
            }
            return new Vec2D(X / n * maxMagnitude, Y / n * maxMagnitude);
        }

        /// <summary>
        /// Proyeksi ortogonal vektor ini pada vektor basis: ((u . a) / (a . a)) * a.
        /// Mengembalikan (0, 0) jika a . a &lt; EpsilonSq.
        /// </summary>
        public Vec2D ProjectOnto(Vec2D basis)
        {
            double denom = basis.NormSq();
            if (denom < MathConstants.EpsilonSq)
            {
                return Zero;
            }
            double coeff = Dot(basis) / denom;
            return basis.Scale(coeff);
        }

        /// <summary>
        /// Komponen vektor yang tegak lurus terhadap sumbu: v - proj_axis(v).
        /// Dipakai untuk mengecek komponen melenceng v_rel_perp saat docking.
        /// </summary>
        public Vec2D PerpendicularComponent(Vec2D axis)
        {
            return Sub(ProjectOnto(axis));
        }

        /// <summary>
        /// Menghitung kecepatan luncur di sepanjang dinding stasiun: v - proj_normal(v).
        /// </summary>
        public Vec2D SlideAlongWall(Vec2D wallNormal)
        {
            return Sub(ProjectOnto(wallNormal));
        }

        /// <summary>
        /// Memantulkan vektor terhadap normal permukaan: v' = v - 2 * proj_n(v) (Holtzman Shield bounce).
        /// Jika normal permukaan bernilai nol, mengembalikan vektor asal tanpa perubahan.
        /// </summary>
        public Vec2D Reflect(Vec2D surfaceNormal)
        {
            if (surfaceNormal.NormSq() < MathConstants.EpsilonSq)
            {
                return this;
            }
            return Sub(ProjectOnto(surfaceNormal).Scale(2.0));
        }

        public double DistanceTo(Vec2D other) => Sub(other).Norm();

        public bool ApproxEquals(Vec2D other, double eps = MathConstants.Epsilon)
        {
            return System.Math.Abs(X - other.X) <= eps && System.Math.Abs(Y - other.Y) <= eps;
        }

        public static Vec2D operator +(Vec2D a, Vec2D b) => a.Add(b);
        public static Vec2D operator -(Vec2D a, Vec2D b) => a.Sub(b);
        public static Vec2D operator -(Vec2D v) => new Vec2D(-v.X, -v.Y);
        public static Vec2D operator *(Vec2D v, double s) => v.Scale(s);
        public static Vec2D operator *(double s, Vec2D v) => v.Scale(s);

        public bool Equals(Vec2D other) => X.Equals(other.X) && Y.Equals(other.Y);

        public override bool Equals(object obj) => obj is Vec2D other && Equals(other);

        public override int GetHashCode()
        {
            unchecked
            {
                return (X.GetHashCode() * 397) ^ Y.GetHashCode();
            }
        }

        public override string ToString()
        {
            return string.Format(
                CultureInfo.InvariantCulture,
                "({0:F6}, {1:F6})",
                X,
                Y
            );
        }
    }
}
