using System;
using System.Globalization;

namespace VectorOrbital.Math
{
    /// <summary>
    /// Vektor 3D (Topik T07: Hasil Kali Silang di R^3 untuk perhitungan torsi rotasi tau = r x F).
    /// </summary>
    public readonly struct Vec3D : IEquatable<Vec3D>
    {
        public readonly double X;
        public readonly double Y;
        public readonly double Z;

        public static readonly Vec3D Zero = new Vec3D(0.0, 0.0, 0.0);
        public static readonly Vec3D UnitZ = new Vec3D(0.0, 0.0, 1.0);

        public Vec3D(double x, double y, double z)
        {
            X = x;
            Y = y;
            Z = z;
        }

        public static Vec3D FromVec2D(Vec2D v, double z = 0.0) => new Vec3D(v.X, v.Y, z);

        public Vec3D Add(Vec3D other) => new Vec3D(X + other.X, Y + other.Y, Z + other.Z);

        public Vec3D Sub(Vec3D other) => new Vec3D(X - other.X, Y - other.Y, Z - other.Z);

        public Vec3D Scale(double scalar) => new Vec3D(X * scalar, Y * scalar, Z * scalar);

        public double Dot(Vec3D other) => X * other.X + Y * other.Y + Z * other.Z;

        public double NormSq() => X * X + Y * Y + Z * Z;

        public double Norm() => System.Math.Sqrt(NormSq());

        /// <summary>
        /// Hasil kali silang u x v di R^3.
        /// </summary>
        public Vec3D Cross(Vec3D other)
        {
            return new Vec3D(
                Y * other.Z - Z * other.Y,
                Z * other.X - X * other.Z,
                X * other.Y - Y * other.X
            );
        }

        /// <summary>
        /// Komponen z dari hasil kali silang (r_x, r_y, 0) x (F_x, F_y, 0).
        /// Pada koordinat Unity 2D (+y ke atas), nilai positif menghasilkan rotasi CCW.
        /// </summary>
        public static double CrossZ2D(Vec2D r, Vec2D f)
        {
            return FromVec2D(r).Cross(FromVec2D(f)).Z;
        }

        public bool ApproxEquals(Vec3D other, double eps = MathConstants.Epsilon)
        {
            return System.Math.Abs(X - other.X) <= eps
                && System.Math.Abs(Y - other.Y) <= eps
                && System.Math.Abs(Z - other.Z) <= eps;
        }

        public bool Equals(Vec3D other) => X.Equals(other.X) && Y.Equals(other.Y) && Z.Equals(other.Z);

        public override bool Equals(object obj) => obj is Vec3D other && Equals(other);

        public override int GetHashCode()
        {
            unchecked
            {
                int hash = X.GetHashCode();
                hash = (hash * 397) ^ Y.GetHashCode();
                hash = (hash * 397) ^ Z.GetHashCode();
                return hash;
            }
        }

        public override string ToString()
        {
            return string.Format(
                CultureInfo.InvariantCulture,
                "({0:F6}, {1:F6}, {2:F6})",
                X,
                Y,
                Z
            );
        }
    }
}
