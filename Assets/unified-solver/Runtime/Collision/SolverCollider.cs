using System.Collections.Generic;
using UnityEngine;

namespace UnifiedSolver
{
    /// <summary>
    /// Makes a GameObject a kinematic collision shape for every <see cref="Solver"/> in the scene. The shape comes
    /// from a Sphere, Capsule or Box collider on the same GameObject, or is an infinite plane (normal = transform up)
    /// or a baked <see cref="SolverSdf"/>. Move the transform freely: its motion carries particles through friction.
    /// The shape is one-way: particles do not push it back.
    /// </summary>
    [AddComponentMenu("Unified Solver/Solver Collider")]
    [DisallowMultipleComponent]
    public sealed class SolverCollider : MonoBehaviour
    {
        public enum ShapeSource
        {
            /// <summary>Sphere, Capsule or Box collider on this GameObject.</summary>
            UnityCollider,
            Plane,
            Sdf,
        }

        static readonly List<SolverCollider> active = new();

        [SerializeField]
        ShapeSource source = ShapeSource.UnityCollider;

        [Tooltip("Distance field for the Sdf source. Bake one with Assets → Unified Solver → Bake SDF.")]
        [SerializeField]
        SolverSdf sdf;

        [SerializeField, Min(0f)]
        float staticFriction = 0.5f;

        [SerializeField, Min(0f)]
        float dynamicFriction = 0.4f;

        bool warned;

        internal static IReadOnlyList<SolverCollider> Active => active;

        public ShapeSource Source
        {
            get => source;
            set => source = value;
        }

        public SolverSdf Sdf
        {
            get => sdf;
            set => sdf = value;
        }

        public float StaticFriction
        {
            get => staticFriction;
            set => staticFriction = Mathf.Max(0f, value);
        }

        public float DynamicFriction
        {
            get => dynamicFriction;
            set => dynamicFriction = Mathf.Max(0f, value);
        }

        void OnEnable() => active.Add(this);

        void OnDisable() => active.Remove(this);

        /// <summary>
        /// The shape in the space of <paramref name="solverSpace"/>. Scale is applied to the shape size; a
        /// non-uniform scale on a rotated parent is approximated by the scale along the local axes.
        /// </summary>
        internal bool TryGetShape(Transform solverSpace, out SolverColliderShape shape)
        {
            shape = default;
            Transform t = transform;
            Vector3 scale = Abs(t.lossyScale);
            Quaternion rotation = t.rotation;
            Vector3 position;

            switch (source)
            {
                case ShapeSource.Plane:
                    shape.type = ColliderShapeType.Plane;
                    position = t.position;
                    break;

                case ShapeSource.Sdf:
                    if (sdf == null)
                        return Warn("has no SDF asset");
                    shape.type = ColliderShapeType.Sdf;
                    shape.sdf = sdf;
                    shape.size = new Vector3(MaxComponent(scale), 0f, 0f);
                    position = t.position;
                    break;

                default:
                    Collider unityCollider = GetComponent<Collider>();
                    switch (unityCollider)
                    {
                        case SphereCollider sphere:
                            shape.type = ColliderShapeType.Sphere;
                            shape.size = new Vector3(sphere.radius * MaxComponent(scale), 0f, 0f);
                            position = t.TransformPoint(sphere.center);
                            break;

                        case BoxCollider box:
                            shape.type = ColliderShapeType.Box;
                            shape.size = 0.5f * Vector3.Scale(box.size, scale);
                            position = t.TransformPoint(box.center);
                            break;

                        case CapsuleCollider capsule:
                        {
                            // Unity capsules run along x, y or z; solver capsules along local y.
                            int axis = capsule.direction;
                            float axisScale = scale[axis];
                            float radiusScale = Mathf.Max(scale[(axis + 1) % 3], scale[(axis + 2) % 3]);
                            float radius = capsule.radius * radiusScale;
                            float halfLength = Mathf.Max(0.5f * capsule.height * axisScale - radius, 0f);
                            shape.type = ColliderShapeType.Capsule;
                            shape.size = new Vector3(radius, halfLength, 0f);
                            position = t.TransformPoint(capsule.center);
                            if (axis == 0)
                                rotation *= Quaternion.Euler(0f, 0f, 90f);
                            else if (axis == 2)
                                rotation *= Quaternion.Euler(90f, 0f, 0f);
                            break;
                        }

                        default:
                            return Warn("needs a Sphere, Box or Capsule collider (or the Plane or Sdf source)");
                    }
                    break;
            }

            shape.id = GetInstanceID();
            shape.position = solverSpace.InverseTransformPoint(position);
            shape.rotation = Quaternion.Inverse(solverSpace.rotation) * rotation;
            shape.staticFriction = staticFriction;
            shape.dynamicFriction = dynamicFriction;
            return true;
        }

        bool Warn(string message)
        {
            if (!warned)
            {
                Debug.LogWarning($"Solver collider '{name}' {message}; it is ignored.", this);
                warned = true;
            }
            return false;
        }

        static Vector3 Abs(Vector3 v) => new(Mathf.Abs(v.x), Mathf.Abs(v.y), Mathf.Abs(v.z));

        static float MaxComponent(Vector3 v) => Mathf.Max(v.x, Mathf.Max(v.y, v.z));
    }
}
