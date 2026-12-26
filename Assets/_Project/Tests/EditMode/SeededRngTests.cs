using NUnit.Framework;
using VectorOrbital.Math;

namespace VectorOrbital.Tests.EditMode
{
    [TestFixture]
    public class SeededRngTests
    {
        [Test]
        public void SameSeed_ProducesDeterministicSequence()
        {
            var rng1 = new SeededRng(SeededRng.DefaultSeed);
            var rng2 = new SeededRng(SeededRng.DefaultSeed);

            for (int i = 0; i < 20; i++)
            {
                Assert.AreEqual(rng1.NextDouble(), rng2.NextDouble());
            }
        }

        [Test]
        public void RangeAndUnitVec_StayWithinExpectedBounds()
        {
            var rng = new SeededRng(SeededRng.DefaultSeed);

            for (int i = 0; i < 50; i++)
            {
                double val = rng.Range(-5.0, 5.0);
                Assert.GreaterOrEqual(val, -5.0);
                Assert.Less(val, 5.0);

                var dir = rng.NextUnitVec2D();
                Assert.AreEqual(1.0, dir.Norm(), MathConstants.Epsilon);
            }
        }
    }
}
