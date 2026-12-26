using NUnit.Framework;
using VectorOrbital.Math;

namespace VectorOrbital.Tests.EditMode
{
    [TestFixture]
    public class LinearTransformTests
    {
        private const double Eps = MathConstants.Epsilon;

        [Test]
        public void WormholeMatrices_ApplyToVelocity_ProducesExactTransform()
        {
            var v = new Vec2D(4.0, 2.0);

            // 1. Rotasi +90 derajat (CCW): (4, 2) -> (-2, 4)
            var rot90 = Mat2x2.RotationDegrees(90.0);
            Assert.IsTrue(rot90.Apply(v).ApproxEquals(new Vec2D(-2.0, 4.0), Eps));

            // 2. Refleksi sumbu-x: (4, 2) -> (4, -2)
            var reflX = Mat2x2.ReflectX();
            Assert.IsTrue(reflX.Apply(v).ApproxEquals(new Vec2D(4.0, -2.0), Eps));

            // 3. Scaling boost (k = 1.5) & damp (k = 0.5)
            Assert.IsTrue(Mat2x2.Scaling(1.5).Apply(v).ApproxEquals(new Vec2D(6.0, 3.0), Eps));
            Assert.IsTrue(Mat2x2.Scaling(0.5).Apply(v).ApproxEquals(new Vec2D(2.0, 1.0), Eps));

            // 4. Shear horizontal (s = 0.6): (4 + 0.6*2, 2) = (5.2, 2)
            var shearX = Mat2x2.ShearX(0.6);
            Assert.IsTrue(shearX.Apply(v).ApproxEquals(new Vec2D(5.2, 2.0), Eps));
        }

        [Test]
        public void MatrixComposition_AndRotatingDockAxis_PreserveExpectations()
        {
            var r90 = Mat2x2.RotationDegrees(90.0);
            var composed = r90 * r90; // 180 derajat
            Assert.IsTrue(composed.Apply(new Vec2D(3.0, -1.0)).ApproxEquals(new Vec2D(-3.0, 1.0), Eps));

            // Sumbu dok berputar R(omega * t) d_0 mempertahankan norma satuan
            var d0 = Vec2D.UnitX;
            var dRot = Mat2x2.RotationDegrees(37.5).Apply(d0);
            Assert.AreEqual(1.0, dRot.Norm(), Eps);
        }

        [Test]
        public void VerifyLinearity_AllWormholeMatrices_SatisfyBothAxioms()
        {
            var u = new Vec2D(2.5, -1.25);
            var v = new Vec2D(-3.0, 4.75);
            double c = -2.5;

            Mat2x2[] matrices =
            {
                Mat2x2.RotationDegrees(90.0),
                Mat2x2.ReflectX(),
                Mat2x2.Scaling(1.4),
                Mat2x2.ShearX(0.6)
            };

            foreach (var m in matrices)
            {
                var check = m.VerifyLinearity(u, v, c, Eps);
                Assert.IsTrue(check.IsLinear, $"Linearity failed for {m}");
                Assert.LessOrEqual(check.AdditivityResidual, Eps);
                Assert.LessOrEqual(check.HomogeneityResidual, Eps);
            }
        }

        [Test]
        public void EdgeCases_ZeroVectorAndSingularMatrix_SatisfyLinearTransformLaws()
        {
            // T(0) = 0 untuk semua matriks transformasi linear
            Mat2x2[] matrices =
            {
                Mat2x2.RotationDegrees(90.0),
                Mat2x2.ReflectX(),
                Mat2x2.Scaling(1.5),
                Mat2x2.ShearX(0.6)
            };

            foreach (var m in matrices)
            {
                Assert.IsTrue(m.Apply(Vec2D.Zero).ApproxEquals(Vec2D.Zero, Eps));
            }

            // Matriks singular proyeksi ke sumbu-x (det = 0)
            var singular = Mat2x2.ProjectionOntoX();
            Assert.AreEqual(0.0, singular.Determinant(), Eps);
            Assert.IsTrue(singular.Apply(new Vec2D(3.0, 7.0)).ApproxEquals(new Vec2D(3.0, 0.0), Eps));

            var check = singular.VerifyLinearity(new Vec2D(1.0, 4.0), new Vec2D(-2.0, 9.0), 3.0, Eps);
            Assert.IsTrue(check.IsLinear);
        }
    }
}
