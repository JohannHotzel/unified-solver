using System;

namespace UnifiedSolver
{
    /// <summary>
    /// Accumulates frame time and converts it into a whole number of fixed solver steps.
    /// If more steps are due than <see cref="MaxStepsPerFrame"/>, the backlog is dropped instead of
    /// being carried into the next frame.
    /// </summary>
    public sealed class FixedStepClock
    {
        // Tolerance in steps that absorbs float round-off, e.g. a 0.7f frame against a 0.7 s step.
        const double Epsilon = 1e-4;

        double stepSize;
        int maxStepsPerFrame;
        double accumulator;

        public FixedStepClock(double stepSize, int maxStepsPerFrame)
        {
            StepSize = stepSize;
            MaxStepsPerFrame = maxStepsPerFrame;
        }

        /// <summary>Length of one step in seconds.</summary>
        public double StepSize
        {
            get => stepSize;
            set
            {
                if (!(value > 0) || double.IsInfinity(value))
                    throw new ArgumentOutOfRangeException(nameof(value), value, "Step size must be positive and finite.");
                stepSize = value;
            }
        }

        /// <summary>Maximum number of steps returned by one <see cref="Advance"/> call.</summary>
        public int MaxStepsPerFrame
        {
            get => maxStepsPerFrame;
            set
            {
                if (value < 1)
                    throw new ArgumentOutOfRangeException(nameof(value), value, "At least one step per frame is required.");
                maxStepsPerFrame = value;
            }
        }

        /// <summary>Time in seconds that has been accumulated but not yet simulated.</summary>
        public double Accumulator => accumulator;

        /// <summary>Total number of steps that were due but dropped because of <see cref="MaxStepsPerFrame"/>.</summary>
        public long DroppedSteps { get; private set; }

        /// <summary>Fraction of a step left in the accumulator, in [0, 1). Useful for render interpolation.</summary>
        public float Alpha => (float)Math.Min(accumulator / stepSize, 1.0);

        /// <summary>
        /// Adds <paramref name="deltaTime"/> to the accumulator and returns the number of steps to run now.
        /// Non-positive, NaN and infinite values are ignored.
        /// </summary>
        public int Advance(double deltaTime)
        {
            if (deltaTime > 0 && !double.IsInfinity(deltaTime))
                accumulator += deltaTime;

            double due = Math.Floor(accumulator / stepSize + Epsilon);
            int steps = due >= maxStepsPerFrame ? maxStepsPerFrame : (int)due;
            if (due > steps)
                DroppedSteps += (long)(due - steps);

            // Consume executed and dropped steps alike; only the fraction of a step is kept.
            accumulator -= due * stepSize;
            if (accumulator < 0)
                accumulator = 0;

            return steps;
        }

        /// <summary>Discards any accumulated time.</summary>
        public void Reset() => accumulator = 0;
    }
}
