using NUnit.Framework;

namespace UnifiedSolver.Tests
{
    public class SolverSettingsTests
    {
        [Test]
        public void Validate_ClampsOutOfRangeValues()
        {
            var settings = new SolverSettings
            {
                timeStep = 10f,
                substeps = 0,
                iterations = 1000,
                relaxation = 5f,
                maxStepsPerFrame = 0,
            };

            settings.Validate();

            Assert.That(settings.timeStep, Is.EqualTo(SolverSettings.MaxTimeStep));
            Assert.That(settings.substeps, Is.EqualTo(1));
            Assert.That(settings.iterations, Is.EqualTo(SolverSettings.MaxIterations));
            Assert.That(settings.relaxation, Is.EqualTo(SolverSettings.MaxRelaxation));
            Assert.That(settings.maxStepsPerFrame, Is.EqualTo(1));
        }

        [Test]
        public void Validate_ReplacesNaNWithDefaults()
        {
            var settings = new SolverSettings { timeStep = float.NaN, relaxation = float.NaN };

            settings.Validate();

            Assert.That(settings.timeStep, Is.EqualTo(1f / 60f));
            Assert.That(settings.relaxation, Is.EqualTo(1f));
        }

        [Test]
        public void SubstepDeltaTime_SplitsTheStep()
        {
            var settings = new SolverSettings { timeStep = 0.02f, substeps = 4 };

            Assert.That(settings.SubstepDeltaTime, Is.EqualTo(0.005f).Within(1e-7f));
        }
    }
}
