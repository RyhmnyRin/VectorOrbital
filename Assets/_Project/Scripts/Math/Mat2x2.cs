using System;
using System.Globalization;

namespace VectorOrbital.Math
{
    /// <summary>
    /// Hasil verifikasi dua aksioma transformasi linear (aditivitas dan homogenitas).
    /// </summary>
    public readonly struct LinearityCheckResult
    {
        public readonly Vec2D T_uPlusV;
        public readonly Vec2D Tu_Plus_Tv;
        public readonly double AdditivityResidual;
        public readonly Vec2D T_cv;
        public readonly Vec2D c_Tv;
        public readonly double HomogeneityResidual;
        public readonly bool IsLinear;

        public LinearityCheckResult(
            Vec2D tUPlusV,
            Vec2D tuPlusTv,
            double additivityResidual,
            Vec2D tCv,
            Vec2D cTv,
            double homogeneityResidual,
            bool isLinear)
        {
            T_uPlusV = tUPlusV;
            Tu_Plus_Tv = tuPlusTv;
            AdditivityResidual = additivityResidual;
            T_cv = tCv;
            c_Tv = cTv;
            HomogeneityResidual = homogeneityResidual;
            IsLinear = isLinear;
        }
    }

    /// <summary>
    /// Matriks transformasi linear 2x2 (Topik T13: Transformasi Linear pada Vektor dan Matriks).
    /// Digunakan pada portal Wormhole (v' = A v), rotasi pesawat R(theta), dan rotasi sumbu dok stasiun.
    /// </summary>
    public readonly struct Mat2x2 : IEquatable<Mat2x2>
    {
        public readonly double A11;
        public readonly double A12;
        public readonly double A21;
        public readonly double A22;

        public static readonly Mat2x2 Identity = new Mat2x2(1.0, 0.0, 0.0, 1.0);
        public static readonly Mat2x2 Zero = new Mat2x2(0.0, 0.0, 0.0, 0.0);

        public Mat2x2(double a11, double a12, double a21, double a22)
        {
            A11 = a11;
            A12 = a12;
            A21 = a21;
            A22 = a22;
        }

        public static Mat2x2 Rotation(double radians)
        {
            double c = System.Math.Cos(radians);
            double s = System.Math.Sin(radians);
            return new Mat2x2(c, -s, s, c);
        }

        public static Mat2x2 RotationDegrees(double degrees)
        {
            return Rotation(degrees * MathConstants.Deg2Rad);
        }

        public static Mat2x2 Scaling(double k) => new Mat2x2(k, 0.0, 0.0, k);

        public static Mat2x2 Scaling(double kx, double ky) => new Mat2x2(kx, 0.0, 0.0, ky);

        public static Mat2x2 ReflectX() => new Mat2x2(1.0, 0.0, 0.0, -1.0);

        public static Mat2x2 ReflectY() => new Mat2x2(-1.0, 0.0, 0.0, 1.0);

        public static Mat2x2 ShearX(double s) => new Mat2x2(1.0, s, 0.0, 1.0);

        public static Mat2x2 ShearY(double s) => new Mat2x2(1.0, 0.0, s, 1.0);

        /// <summary>
        /// Matriks singular proyeksi ke sumbu-x (det = 0) untuk pengujian kasus batas T13.
        /// </summary>
        public static Mat2x2 ProjectionOntoX() => new Mat2x2(1.0, 0.0, 0.0, 0.0);

        /// <summary>
        /// Menerapkan transformasi linear T(v) = A v.
        /// </summary>
        public Vec2D Apply(Vec2D v)
        {
            return new Vec2D(
                A11 * v.X + A12 * v.Y,
                A21 * v.X + A22 * v.Y
            );
        }

        public Mat2x2 Multiply(Mat2x2 other)
        {
            return new Mat2x2(
                A11 * other.A11 + A12 * other.A21,
                A11 * other.A12 + A12 * other.A22,
                A21 * other.A11 + A22 * other.A21,
                A21 * other.A12 + A22 * other.A22
            );
        }

        public double Determinant() => A11 * A22 - A12 * A21;

        /// <summary>
        /// Memverifikasi sifat linearitas T(u + v) = T(u) + T(v) dan T(c*v) = c*T(v).
        /// </summary>
        public LinearityCheckResult VerifyLinearity(
            Vec2D u,
            Vec2D v,
            double c,
            double eps = MathConstants.Epsilon)
        {
            Vec2D tUPlusV = Apply(u + v);
            Vec2D tuPlusTv = Apply(u) + Apply(v);
            double addResidual = (tUPlusV - tuPlusTv).Norm();

            Vec2D tCv = Apply(v * c);
            Vec2D cTv = Apply(v) * c;
            double homResidual = (tCv - cTv).Norm();

            bool isLinear = addResidual <= eps && homResidual <= eps;
            return new LinearityCheckResult(
                tUPlusV,
                tuPlusTv,
                addResidual,
                tCv,
                cTv,
                homResidual,
                isLinear
            );
        }

        public bool ApproxEquals(Mat2x2 other, double eps = MathConstants.Epsilon)
        {
            return System.Math.Abs(A11 - other.A11) <= eps
                && System.Math.Abs(A12 - other.A12) <= eps
                && System.Math.Abs(A21 - other.A21) <= eps
                && System.Math.Abs(A22 - other.A22) <= eps;
        }

        public static Vec2D operator *(Mat2x2 m, Vec2D v) => m.Apply(v);
        public static Mat2x2 operator *(Mat2x2 a, Mat2x2 b) => a.Multiply(b);

        public bool Equals(Mat2x2 other)
        {
            return A11.Equals(other.A11)
                && A12.Equals(other.A12)
                && A21.Equals(other.A21)
                && A22.Equals(other.A22);
        }

        public override bool Equals(object obj) => obj is Mat2x2 other && Equals(other);

        public override int GetHashCode()
        {
            unchecked
            {
                int hash = A11.GetHashCode();
                hash = (hash * 397) ^ A12.GetHashCode();
                hash = (hash * 397) ^ A21.GetHashCode();
                hash = (hash * 397) ^ A22.GetHashCode();
                return hash;
            }
        }

        public override string ToString()
        {
            return string.Format(
                CultureInfo.InvariantCulture,
                "[[{0:F6}, {1:F6}], [{2:F6}, {3:F6}]]",
                A11,
                A12,
                A21,
                A22
            );
        }
    }
}
