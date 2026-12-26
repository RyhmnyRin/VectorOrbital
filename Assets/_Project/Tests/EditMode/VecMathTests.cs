using NUnit.Framework;
using VectorOrbital.Math;

namespace VectorOrbital.Tests.EditMode
{
    [TestFixture]
    public class VecMathTests
    {
        private const double Eps = MathConstants.Epsilon;

        [Test]
        public void BasicOperations_AddSubScale_ReturnExpectedVectors()
        {
            var u = new Vec2D(3.0, 4.0);
            var v = new Vec2D(-1.0, 2.5);

            Assert.IsTrue((u + v).ApproxEquals(new Vec2D(2.0, 6.5), Eps));
            Assert.IsTrue((u - v).ApproxEquals(new Vec2D(4.0, 1.5), Eps));
            Assert.IsTrue((u * 2.0).ApproxEquals(new Vec2D(6.0, 8.0), Eps));
        }

        [Test]
        public void DotAndNorm_NormalAndOrthogonal_ReturnExpectedValues()
        {
            var u = new Vec2D(3.0, 4.0);
            var v = new Vec2D(-4.0, 3.0);

            Assert.AreEqual(5.0, u.Norm(), Eps);
            Assert.AreEqual(0.0, u.Dot(v), Eps);
        }

        [Test]
        public void Normalize_DiagonalInput_HasUnitLength()
        {
            var diag = new Vec2D(1.0, 1.0);
            var unit = diag.Normalize();
            double expected = 1.0 / System.Math.Sqrt(2.0);

            Assert.AreEqual(1.0, unit.Norm(), Eps);
            Assert.IsTrue(unit.ApproxEquals(new Vec2D(expected, expected), Eps));
        }

        [Test]
        public void ClampMagnitude_RelativisticSpeedCap_LimitsToMax()
        {
            var fast = new Vec2D(12.0, 16.0); // norm = 20.0
            var capped = fast.ClampMagnitude(10.0);

            Assert.AreEqual(10.0, capped.Norm(), Eps);
            Assert.IsTrue(capped.ApproxEquals(new Vec2D(6.0, 8.0), Eps));

            var slow = new Vec2D(3.0, 4.0);
            Assert.IsTrue(slow.ClampMagnitude(10.0).ApproxEquals(slow, Eps));
        }

        [Test]
        public void ProjectAndSlide_WallNormal_DecomposesCorrectly()
        {
            var vel = new Vec2D(2.0, 3.0);
            var wallNormal = new Vec2D(1.0, 0.0);

            var proj = vel.ProjectOnto(wallNormal);
            Assert.IsTrue(proj.ApproxEquals(new Vec2D(2.0, 0.0), Eps));

            var slide = vel.SlideAlongWall(wallNormal);
            Assert.IsTrue(slide.ApproxEquals(new Vec2D(0.0, 3.0), Eps));
        }

        [Test]
        public void Reflect_HoltzmanShieldBounce_InvertsNormalComponent()
        {
            var vel = new Vec2D(4.0, -3.0);
            var normal = new Vec2D(0.0, 1.0);

            var bounced = vel.Reflect(normal);
            Assert.IsTrue(bounced.ApproxEquals(new Vec2D(4.0, 3.0), Eps));
        }

        [Test]
        public void InterstellarDocking_RelativeVelocityAndAlignment_MatchesCriteria()
        {
            var shipVel = new Vec2D(2.2, 0.5);
            var stationVel = new Vec2D(1.5, 0.0);
            var vRel = shipVel - stationVel; // (0.7, 0.5)

            var dockAxis = new Vec2D(1.0, 0.0);
            var shipHeading = Mat2x2.RotationDegrees(15.0).Apply(Vec2D.UnitX);

            double alignmentDot = shipHeading.Dot(dockAxis);
            double minCos25 = System.Math.Cos(25.0 * MathConstants.Deg2Rad);
            var vRelPerp = vRel.PerpendicularComponent(dockAxis);

            Assert.GreaterOrEqual(alignmentDot, minCos25);
            Assert.LessOrEqual(vRelPerp.Norm(), 1.125);
            Assert.LessOrEqual(vRel.Norm(), 1.5625);
        }

        [Test]
        public void CrossProduct3D_TorqueCCWAndCW_FollowsRightHandRule()
        {
            // Pada Unity 2D (+y ke atas), r=(1,0), F=(0,5) -> tau_z = +5 (CCW)
            double tauCCW = Vec3D.CrossZ2D(new Vec2D(1.0, 0.0), new Vec2D(0.0, 5.0));
            Assert.AreEqual(5.0, tauCCW, Eps);

            // r=(1,0), F=(0,-5) -> tau_z = -5 (CW)
            double tauCW = Vec3D.CrossZ2D(new Vec2D(1.0, 0.0), new Vec2D(0.0, -5.0));
            Assert.AreEqual(-5.0, tauCW, Eps);

            var a = new Vec3D(1.0, 2.0, 3.0);
            var b = new Vec3D(4.0, 5.0, 6.0);
            Assert.IsTrue(a.Cross(b).ApproxEquals(new Vec3D(-3.0, 6.0, -3.0), Eps));
        }

        [Test]
        public void EdgeCases_ZeroVectorsAndOrthogonalBasis_HandledWithoutNaN()
        {
            // Normalisasi vektor nol -> (0, 0), bukan NaN
            var normZero = Vec2D.Zero.Normalize();
            Assert.IsFalse(double.IsNaN(normZero.X) || double.IsNaN(normZero.Y));
            Assert.AreEqual(Vec2D.Zero, normZero);

            // Proyeksi pada vektor basis nol -> (0, 0)
            var vel = new Vec2D(5.0, -3.0);
            Assert.AreEqual(Vec2D.Zero, vel.ProjectOnto(Vec2D.Zero));

            // Proyeksi dua vektor ortogonal -> (0, 0)
            Assert.IsTrue(new Vec2D(0.0, 5.0).ProjectOnto(Vec2D.UnitX).ApproxEquals(Vec2D.Zero, Eps));

            // Pantulan dengan normal nol mengembalikan vektor asal
            Assert.IsTrue(vel.Reflect(Vec2D.Zero).ApproxEquals(vel, Eps));

            // Clamp dengan max <= 0 -> (0, 0)
            Assert.AreEqual(Vec2D.Zero, vel.ClampMagnitude(0.0));
        }
    }
}
