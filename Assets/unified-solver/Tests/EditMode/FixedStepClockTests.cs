using System;
using NUnit.Framework;

namespace UnifiedSolver.Tests
{
    public class FixedStepClockTests
    {
        const double Step = 1.0 / 60.0;

        [Test]
        public void FramesOfOneStep_RunExactlyOneStepEach()
        {
            var clock = new FixedStepClock(Step, maxStepsPerFrame: 4);

            for (int frame = 0; frame < 10_000; frame++)
                Assert.That(clock.Advance((float)Step), Is.EqualTo(1), $"frame {frame}");
        }

        [Test]
        public void FloatRoundOff_DoesNotSkipSteps()
        {
            // 0.7f is slightly smaller than 0.7, so without tolerance the first frame would run no step.
            var clock = new FixedStepClock(0.7, maxStepsPerFrame: 4);

            for (int frame = 0; frame < 1_000; frame++)
                Assert.That(clock.Advance(0.7f), Is.EqualTo(1), $"frame {frame}");
        }

        [Test]
        public void HalfStepFrames_RunAStepEveryOtherFrame()
        {
            var clock = new FixedStepClock(Step, maxStepsPerFrame: 4);

            for (int frame = 0; frame < 100; frame++)
                Assert.That(clock.Advance(Step / 2), Is.EqualTo(frame % 2), $"frame {frame}");
        }

        [Test]
        public void LongFrame_IsClampedAndBacklogIsDropped()
        {
            var clock = new FixedStepClock(Step, maxStepsPerFrame: 2);

            int steps = clock.Advance(10.25 * Step);

            Assert.That(steps, Is.EqualTo(2));
            Assert.That(clock.DroppedSteps, Is.EqualTo(8));
            Assert.That(clock.Accumulator, Is.EqualTo(0.25 * Step).Within(1e-9));
            Assert.That(clock.Advance(0), Is.EqualTo(0), "the dropped backlog must not run in the next frame");
        }

        [Test]
        public void Alpha_IsTheRemainingFractionOfAStep()
        {
            var clock = new FixedStepClock(Step, maxStepsPerFrame: 4);

            clock.Advance(1.25 * Step);

            Assert.That(clock.Alpha, Is.EqualTo(0.25f).Within(1e-4f));
        }

        [TestCase(0.0)]
        [TestCase(-1.0)]
        [TestCase(double.NaN)]
        [TestCase(double.PositiveInfinity)]
        public void InvalidDeltaTime_IsIgnored(double deltaTime)
        {
            var clock = new FixedStepClock(Step, maxStepsPerFrame: 4);

            Assert.That(clock.Advance(deltaTime), Is.EqualTo(0));
            Assert.That(clock.Accumulator, Is.EqualTo(0));
        }

        [Test]
        public void Reset_DiscardsAccumulatedTime()
        {
            var clock = new FixedStepClock(Step, maxStepsPerFrame: 4);
            clock.Advance(0.5 * Step);

            clock.Reset();

            Assert.That(clock.Accumulator, Is.EqualTo(0));
            Assert.That(clock.Advance(0.5 * Step), Is.EqualTo(0));
        }

        [TestCase(0.0)]
        [TestCase(-Step)]
        [TestCase(double.NaN)]
        [TestCase(double.PositiveInfinity)]
        public void InvalidStepSize_Throws(double stepSize)
        {
            Assert.Throws<ArgumentOutOfRangeException>(() => new FixedStepClock(stepSize, 1));
        }

        [Test]
        public void ZeroStepsPerFrame_Throws()
        {
            Assert.Throws<ArgumentOutOfRangeException>(() => new FixedStepClock(Step, 0));
        }
    }
}
