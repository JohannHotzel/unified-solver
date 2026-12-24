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
        public void Validate_ClampsParticleAndCollisionValues()
        {
            var settings = new SolverSettings
            {
                maxParticles = 0,
                particleRadius = 100f,
                maxDepenetrationSpeed = -1f,
                collisionMargin = 5f,
                staticFriction = -1f,
                dynamicFriction = 5f,
                stackMassScale = -1f,
            };

            settings.Validate();

            Assert.That(settings.maxParticles, Is.EqualTo(1));
            Assert.That(settings.particleRadius, Is.EqualTo(SolverSettings.MaxParticleRadius));
            Assert.That(settings.maxDepenetrationSpeed, Is.EqualTo(0f));
            Assert.That(settings.collisionMargin, Is.EqualTo(SolverSettings.MaxCollisionMargin));
            Assert.That(settings.staticFriction, Is.EqualTo(0f));
            Assert.That(settings.dynamicFriction, Is.EqualTo(SolverSettings.MaxFriction));
            Assert.That(settings.stackMassScale, Is.EqualTo(0f));
        }

        [Test]
        public void Validate_ReplacesNaNWithDefaults()
        {
            var settings = new SolverSettings
            {
                timeStep = float.NaN,
                relaxation = float.NaN,
                particleRadius = float.NaN,
                gravity = new UnityEngine.Vector3(0f, float.PositiveInfinity, 0f),
                maxDepenetrationSpeed = float.NaN,
                collisionMargin = float.NaN,
                staticFriction = float.NaN,
                dynamicFriction = float.NaN,
                stackMassScale = float.NaN,
            };

            settings.Validate();

            Assert.That(settings.timeStep, Is.EqualTo(SolverSettings.DefaultTimeStep));
            Assert.That(settings.relaxation, Is.EqualTo(1f));
            Assert.That(settings.particleRadius, Is.EqualTo(0.05f));
            Assert.That(settings.gravity, Is.EqualTo(new UnityEngine.Vector3(0f, -9.81f, 0f)));
            Assert.That(settings.maxDepenetrationSpeed, Is.EqualTo(SolverSettings.DefaultMaxDepenetrationSpeed));
            Assert.That(settings.collisionMargin, Is.EqualTo(0.5f));
            Assert.That(settings.staticFriction, Is.EqualTo(0.5f));
            Assert.That(settings.dynamicFriction, Is.EqualTo(0.4f));
            Assert.That(settings.stackMassScale, Is.EqualTo(0f));
        }

        [Test]
        public void SubstepDeltaTime_SplitsTheStep()
        {
            var settings = new SolverSettings { timeStep = 0.02f, substeps = 4 };

            Assert.That(settings.SubstepDeltaTime, Is.EqualTo(0.005f).Within(1e-7f));
        }
    }
}
