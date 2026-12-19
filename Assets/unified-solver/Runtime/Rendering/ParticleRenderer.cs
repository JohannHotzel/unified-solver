using UnityEngine;
using UnityEngine.Rendering;

namespace UnifiedSolver.Rendering
{
    /// <summary>
    /// Draws every active particle of the solver on this GameObject as a lit sphere. One instanced draw call reads
    /// positions straight from the solver buffers, so nothing is read back to the CPU.
    /// </summary>
    [DisallowMultipleComponent]
    [RequireComponent(typeof(Solver))]
    [AddComponentMenu("Unified Solver/Particle Renderer")]
    public sealed class ParticleRenderer : MonoBehaviour
    {
        [SerializeField]
        Color color = Color.white;

        [Tooltip("Colour of particles with inverse mass 0.")]
        [SerializeField]
        Color kinematicColor = new(0.15f, 0.15f, 0.15f);

        [Tooltip("Tint every particle group with its own colour.")]
        [SerializeField]
        bool colorByGroup = true;

        [Tooltip("Segments around a sphere. Higher looks rounder and costs more vertices per particle.")]
        [Range(6, 32)]
        [SerializeField]
        int sphereSegments = 12;

        [SerializeField]
        ShadowCastingMode shadowCasting = ShadowCastingMode.On;

        [SerializeField]
        bool receiveShadows = true;

        [Tooltip("Culling bounds in solver space. The CPU does not know where the particles are, so make this " +
            "cover the whole simulation.")]
        [SerializeField]
        Bounds bounds = new(Vector3.zero, Vector3.one * 200f);

        Solver solver;
        Material material;
        Mesh mesh;
        int meshSegments;
        MaterialPropertyBlock properties;

        void OnEnable()
        {
            solver = GetComponent<Solver>();
            material = new Material(SolverShaders.LoadShader(SolverShaders.ParticleSpheresPath))
            {
                name = "UnifiedSolver.ParticleSpheres",
                hideFlags = HideFlags.HideAndDontSave,
            };
            properties = new MaterialPropertyBlock();
        }

        void OnDisable()
        {
            RenderingUtility.DestroyRuntimeObject(material);
            RenderingUtility.DestroyRuntimeObject(mesh);
            material = null;
            mesh = null;
        }

        void LateUpdate()
        {
            SolverCore core = solver.Core;
            if (core == null || core.ActiveCount == 0)
                return;

            if (mesh == null || meshSegments != sphereSegments)
            {
                RenderingUtility.DestroyRuntimeObject(mesh);
                mesh = SphereMesh.Create(sphereSegments);
                meshSegments = sphereSegments;
            }

            material.SetColor(ShaderIds.BaseColor, color);
            material.SetColor(ShaderIds.KinematicColor, kinematicColor);
            material.SetFloat(ShaderIds.ColorByGroup, colorByGroup ? 1f : 0f);

            properties.SetBuffer(ShaderIds.Positions, core.PositionBuffer);
            properties.SetBuffer(ShaderIds.Phases, core.PhaseBuffer);
            properties.SetBuffer(ShaderIds.ActiveSlots, core.ActiveSlotBuffer);
            properties.SetMatrix(ShaderIds.SolverToWorld, transform.localToWorldMatrix);
            properties.SetFloat(ShaderIds.ParticleRadius, core.Settings.particleRadius);

            var renderParams = new RenderParams(material)
            {
                worldBounds = RenderingUtility.TransformBounds(transform.localToWorldMatrix, bounds),
                matProps = properties,
                shadowCastingMode = shadowCasting,
                receiveShadows = receiveShadows,
                layer = gameObject.layer,
            };
            Graphics.RenderMeshPrimitives(renderParams, mesh, 0, core.ActiveCount);
        }
    }
}
