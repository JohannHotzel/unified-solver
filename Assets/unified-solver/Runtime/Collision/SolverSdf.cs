using System;
using UnityEngine;

namespace UnifiedSolver
{
    /// <summary>
    /// Signed distance field of a mesh on a regular grid, for <see cref="ColliderShapeType.Sdf"/> shapes (PBF §8,
    /// Flex §9). Samples lie at <c>boundsMin + index * cellSize</c>; negative inside. Bake it in the editor with
    /// <b>Assets → Unified Solver → Bake SDF</b> or at runtime with <see cref="SdfBaker"/>.
    /// The samples are stored in binary form: a 64³ field as YAML text would be several megabytes.
    /// </summary>
    [PreferBinarySerialization]
    public sealed class SolverSdf : ScriptableObject
    {
        [SerializeField]
        Vector3 boundsMin;

        [SerializeField]
        float cellSize;

        [SerializeField]
        Vector3Int resolution;

        [SerializeField, HideInInspector]
        float[] values = Array.Empty<float>();

        public Vector3 BoundsMin => boundsMin;
        public float CellSize => cellSize;
        public Vector3Int Resolution => resolution;
        public Vector3 BoundsMax => boundsMin + cellSize * (Vector3)(resolution - Vector3Int.one);
        public ReadOnlySpan<float> Values => values;

        /// <summary>Largest distance of a grid corner from the local origin.</summary>
        public float BoundingRadius
        {
            get
            {
                Vector3 max = BoundsMax;
                var corner = new Vector3(Mathf.Max(Mathf.Abs(boundsMin.x), Mathf.Abs(max.x)),
                    Mathf.Max(Mathf.Abs(boundsMin.y), Mathf.Abs(max.y)),
                    Mathf.Max(Mathf.Abs(boundsMin.z), Mathf.Abs(max.z)));
                return corner.magnitude;
            }
        }

        public static SolverSdf Create(Vector3 boundsMin, float cellSize, Vector3Int resolution, float[] values)
        {
            if (!(cellSize > 0f) || !float.IsFinite(cellSize))
                throw new ArgumentOutOfRangeException(nameof(cellSize));
            if (resolution.x < 2 || resolution.y < 2 || resolution.z < 2)
                throw new ArgumentOutOfRangeException(nameof(resolution), "at least 2 samples per axis");
            if (values == null || values.Length != resolution.x * resolution.y * resolution.z)
                throw new ArgumentException("one value per grid sample is required", nameof(values));

            var sdf = CreateInstance<SolverSdf>();
            sdf.boundsMin = boundsMin;
            sdf.cellSize = cellSize;
            sdf.resolution = resolution;
            sdf.values = values;
            return sdf;
        }

        public float this[int x, int y, int z] => values[(z * resolution.y + y) * resolution.x + x];

        /// <summary>Grid position of a sample.</summary>
        public Vector3 SamplePosition(int x, int y, int z) => boundsMin + cellSize * new Vector3(x, y, z);
    }
}
