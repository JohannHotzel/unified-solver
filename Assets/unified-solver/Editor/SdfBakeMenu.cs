using System.IO;
using UnityEditor;
using UnityEngine;

namespace UnifiedSolver.EditorTools
{
    /// <summary>
    /// Assets → Unified Solver → Bake SDF: bakes a <see cref="SolverSdf"/> asset from the selected mesh, or from the
    /// first mesh of the selected model, and saves it next to the source.
    /// </summary>
    static class SdfBakeMenu
    {
        const string MenuPath = "Assets/Unified Solver/Bake SDF";
        const int DefaultCells = 64;

        [MenuItem(MenuPath, true)]
        static bool CanBake() => SelectedMesh() != null;

        [MenuItem(MenuPath, false, 1000)]
        static void BakeSelection()
        {
            Mesh mesh = SelectedMesh();
            string sourcePath = AssetDatabase.GetAssetPath(mesh);
            string folder = string.IsNullOrEmpty(sourcePath) ? "Assets" : Path.GetDirectoryName(sourcePath);
            string target = AssetDatabase.GenerateUniqueAssetPath($"{folder}/{mesh.name}_Sdf.asset");
            SolverSdf sdf = BakeAndSave(mesh, target, DefaultCells);
            if (sdf != null)
            {
                Selection.activeObject = sdf;
                EditorGUIUtility.PingObject(sdf);
            }
        }

        /// <summary>Bakes <paramref name="mesh"/> and stores the field as an asset at <paramref name="assetPath"/>.</summary>
        internal static SolverSdf BakeAndSave(Mesh mesh, string assetPath, int cellsAlongLongestAxis)
        {
            if (!mesh.isReadable)
            {
                Debug.LogError($"Mesh '{mesh.name}' is not readable. Enable Read/Write in its import settings.", mesh);
                return null;
            }

            SolverSdf sdf = SdfBaker.Bake(mesh, cellsAlongLongestAxis);
            AssetDatabase.CreateAsset(sdf, assetPath);
            AssetDatabase.SaveAssets();
            Vector3Int n = sdf.Resolution;
            Debug.Log($"Baked {assetPath}: {n.x}×{n.y}×{n.z} samples, cell size {sdf.CellSize:G4}.", sdf);
            return sdf;
        }

        static Mesh SelectedMesh()
        {
            switch (Selection.activeObject)
            {
                case Mesh mesh:
                    return mesh;
                case GameObject go:
                    MeshFilter filter = go.GetComponentInChildren<MeshFilter>();
                    return filter != null ? filter.sharedMesh : null;
                default:
                    return null;
            }
        }
    }
}
