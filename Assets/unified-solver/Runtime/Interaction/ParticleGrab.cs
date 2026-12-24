using System;
using System.Collections.Generic;
using UnityEngine;
using UnityEngine.Rendering;

namespace UnifiedSolver
{
    /// <summary>The particles held by <see cref="SolverCore.Grab"/> and where they are dragged (Grab.compute).</summary>
    sealed class ParticleGrab : IDisposable
    {
        readonly ComputeShader kernels;
        readonly int solveKernel;
        readonly int applyKernel;
        readonly GraphicsBuffer result;
        readonly HashSet<int> held = new();
        GraphicsBuffer slotBuffer;
        int[] slots = Array.Empty<int>();
        int anchorCount;
        int body;
        float maxForce;
        float damping;
        GrabSettings settings;
        Vector3 start;      // target at the end of the last simulated frame
        Vector3 target;
        bool dirty;

        public ParticleGrab()
        {
            kernels = SolverShaders.LoadCompute(SolverShaders.GrabPath);
            solveKernel = kernels.FindKernel("GrabSolve");
            applyKernel = kernels.FindKernel("GrabApply");
            result = new GraphicsBuffer(GraphicsBuffer.Target.Structured, 3, 16) { name = "UnifiedSolver.GrabResult" };
            result.SetData(new Vector4[3]);
        }

        public bool Active => slots.Length > 0;

        public Vector3 Target
        {
            get => target;
            set => target = value;
        }

        /// <param name="slots">Moved particles, the <paramref name="anchorCount"/> anchors first.</param>
        /// <param name="body">Body id when a rigid body is held as a whole, else -1.</param>
        public void Begin(int[] slots, int anchorCount, int body, Vector3 point, float maxForce, float damping,
            GrabSettings settings)
        {
            this.slots = slots;
            this.anchorCount = anchorCount;
            this.body = body;
            this.maxForce = maxForce;
            this.damping = damping;
            this.settings = settings;
            start = target = point;
            held.Clear();
            held.UnionWith(slots);
            dirty = true;
        }

        public void End()
        {
            slots = Array.Empty<int>();
            held.Clear();
        }

        public bool Holds(int slot) => held.Contains(slot);

        public bool HoldsBody(int id) => Active && body == id;

        public void RecordUpload(CommandBuffer cmd)
        {
            if (!dirty || !Active)
                return;
            dirty = false;
            if (slotBuffer == null || slotBuffer.count < slots.Length)
            {
                slotBuffer?.Release();
                slotBuffer = new GraphicsBuffer(GraphicsBuffer.Target.Structured, Mathf.NextPowerOfTwo(slots.Length),
                    sizeof(int)) { name = "UnifiedSolver.GrabSlots" };
            }
            cmd.SetBufferData(slotBuffer, slots);
        }

        public void Bind(CommandBuffer cmd, GraphicsBuffer positions, GraphicsBuffer prevPositions,
            GraphicsBuffer predicted, GraphicsBuffer velocities, GraphicsBuffer bodyStates)
        {
            foreach (int k in new[] { solveKernel, applyKernel })
            {
                cmd.SetComputeBufferParam(kernels, k, ShaderIds.Positions, positions);
                cmd.SetComputeBufferParam(kernels, k, ShaderIds.PrevPositions, prevPositions);
                cmd.SetComputeBufferParam(kernels, k, ShaderIds.Predicted, predicted);
                cmd.SetComputeBufferParam(kernels, k, ShaderIds.Velocities, velocities);
                cmd.SetComputeBufferParam(kernels, k, ShaderIds.BodyStates, bodyStates);
                cmd.SetComputeBufferParam(kernels, k, ShaderIds.GrabSlots, slotBuffer);
                cmd.SetComputeBufferParam(kernels, k, ShaderIds.GrabResult, result);
            }
        }

        /// <summary>
        /// Records the hand's force for one substep. The target moves evenly over the frame's substeps:
        /// <paramref name="t"/> is the time at the end of this one as a fraction of the simulated frame.
        /// </summary>
        public void RecordSubstep(CommandBuffer cmd, float t, float substepDt)
        {
            cmd.SetComputeIntParam(kernels, ShaderIds.GrabCount, slots.Length);
            cmd.SetComputeIntParam(kernels, ShaderIds.GrabAnchorCount, anchorCount);
            cmd.SetComputeIntParam(kernels, ShaderIds.GrabBody, body);
            cmd.SetComputeVectorParam(kernels, ShaderIds.GrabTarget, Vector3.Lerp(start, target, t));
            cmd.SetComputeFloatParam(kernels, ShaderIds.GrabMaxForce, maxForce);
            cmd.SetComputeFloatParam(kernels, ShaderIds.GrabMaxSpeed, settings.maxSpeed);
            cmd.SetComputeFloatParam(kernels, ShaderIds.GrabMaxAcceleration, settings.maxAcceleration);
            // Within one substep the held point can at most reach the target.
            cmd.SetComputeFloatParam(kernels, ShaderIds.GrabResponseTime, Mathf.Max(settings.responseTime, substepDt));
            cmd.SetComputeFloatParam(kernels, ShaderIds.GrabDampingBlend, 1f - Mathf.Exp(-damping * substepDt));
            cmd.SetComputeFloatParam(kernels, ShaderIds.SubstepDt, substepDt);
            cmd.DispatchCompute(kernels, solveKernel, 1, 1, 1);
            cmd.DispatchCompute(kernels, applyKernel, SolverShaders.GroupCount(slots.Length), 1, 1);
        }

        /// <summary>Call after the steps of a frame were recorded.</summary>
        public void EndFrame() => start = target;

        public void Dispose()
        {
            slotBuffer?.Release();
            result.Release();
        }
    }
}
